#include <project.h>
#include <string.h>
#include "app.h"
#include "app_config.h"
#include "board.h"
#include "uart_io.h"
#include "hcsr04.h"
#include "tof.h"
#include "vl53l0x_platform.h"

typedef enum { MODE_RUN = 0, MODE_PAUSE, MODE_EXP } app_mode_t;

typedef struct {
    uint32_t     t_ms;
    uint16_t     us_raw, us_mm;     /* raw - з сенсора; mm - після фільтра */
    us_status_t  us_st;
    uint32_t     echo_us;
    uint16_t     tof_raw, tof_mm;
    tof_status_t tof_st;
    uint8_t      tof_rs;
    int32_t      tof_err;
    uint8_t      both_ok;
    uint16_t     diff_mm;
    uint8_t      alarm;
} sample_t;

typedef struct {
    uint32_t cycles, both_ok, alarms, overruns, max_cycle_ms;
    uint32_t us_ok, us_timeout, us_range, us_stuck;
    uint32_t tof_ok, tof_i2c, tof_status, tof_range, tof_offline;
    uint8_t  last_tof_rs;
    int32_t  last_tof_err;
} diag_t;

typedef struct {               /* накопичувач статистики для однієї величини */
    uint32_t n, sum, min, max;
    uint64_t sumsq;
} acc_u_t;

typedef struct {               /* для знакової різниці US - ToF */
    uint32_t n;
    int32_t  sum, min, max;
    uint64_t sumsq;
} acc_s_t;

typedef struct {               /* кільцевий буфер для медіани */
    uint16_t v[MEDIAN_WINDOW];
    uint8_t  n, idx;
} median_t;

static app_mode_t s_mode       = MODE_RUN;
static app_mode_t s_mode_prev  = MODE_RUN;
static uint32_t   s_period_ms  = PERIOD_DEFAULT_MS;
static uint32_t   s_t_next     = 0u;
static uint16_t   s_thr_mm     = DIFF_ALARM_DEFAULT_MM;
static uint8_t    s_filter     = 0u;
static uint8_t    s_csv        = 0u;
static diag_t     s_diag;
static median_t   s_med_us, s_med_tof;

static uint16_t   s_exp_n, s_exp_attempts;
static acc_u_t    s_acc_us, s_acc_tof, s_acc_abs;
static acc_s_t    s_acc_d;

static char       s_line[32];

static uint32_t isqrt64(uint64_t x)
{
    uint64_t res = 0u, bit = (uint64_t)1u << 62;
    while (bit > x) { bit >>= 2; }
    while (bit != 0u) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)res;
}

/* Розбір цілого числа з рядка; повертає 1 при успіху */
static uint8_t parse_int(const char *s, int32_t *out)
{
    int32_t v = 0;
    uint8_t neg = 0u, digits = 0u;
    while (*s == ' ') { s++; }
    if (*s == '-') { neg = 1u; s++; }
    while ((*s >= '0') && (*s <= '9')) {
        v = v * 10 + (*s - '0');
        s++;
        if (++digits > 9u) { return 0u; }
    }
    while (*s == ' ') { s++; }
    if ((digits == 0u) || (*s != '\0')) { return 0u; }
    *out = neg ? -v : v;
    return 1u;
}

/* Команда з аргументом: "name N" -> 1 і число в *arg */
static uint8_t cmd_arg(const char *line, const char *name, int32_t *arg)
{
    size_t n = strlen(name);
    if ((strncmp(line, name, n) == 0) && (line[n] == ' ')) {
        return parse_int(&line[n + 1u], arg);
    }
    return 0u;
}

static void median_reset(median_t *m) { m->n = 0u; m->idx = 0u; }

static void median_push(median_t *m, uint16_t v)
{
    m->v[m->idx] = v;
    m->idx = (uint8_t)((m->idx + 1u) % MEDIAN_WINDOW);
    if (m->n < MEDIAN_WINDOW) { m->n++; }
}

static uint16_t median_get(const median_t *m)
{
    uint16_t t[MEDIAN_WINDOW];
    uint8_t i, j;
    for (i = 0u; i < m->n; i++) { t[i] = m->v[i]; }
    for (i = 1u; i < m->n; i++) {                /* сортування вставками */
        uint16_t k = t[i];
        j = i;
        while ((j > 0u) && (t[j - 1u] > k)) { t[j] = t[j - 1u]; j--; }
        t[j] = k;
    }
    return t[m->n / 2u];
}

static void acc_u_reset(acc_u_t *a) { (void)memset(a, 0, sizeof(*a)); a->min = 0xFFFFFFFFu; }
static void acc_s_reset(acc_s_t *a) { (void)memset(a, 0, sizeof(*a)); a->min = 0x7FFFFFFF; a->max = (int32_t)0x80000000; }

static void acc_u_add(acc_u_t *a, uint32_t v)
{
    a->n++; a->sum += v; a->sumsq += (uint64_t)v * v;
    if (v < a->min) { a->min = v; }
    if (v > a->max) { a->max = v; }
}

static void acc_s_add(acc_s_t *a, int32_t v)
{
    a->n++; a->sum += v; a->sumsq += (uint64_t)((int64_t)v * v);
    if (v < a->min) { a->min = v; }
    if (v > a->max) { a->max = v; }
}

/* СКВ (вибіркове, n-1) у десятих мм */
static uint32_t std_x10(uint32_t n, int64_t sum, uint64_t sumsq)
{
    int64_t num;
    if (n < 2u) { return 0u; }
    num = (int64_t)n * (int64_t)sumsq - sum * sum;     /* n*Σx² - (Σx)² >= 0 */
    if (num < 0) { num = 0; }
    return isqrt64((uint64_t)num * 100u / ((uint64_t)n * (n - 1u)));
}

static int32_t mean_x10(uint32_t n, int64_t sum)
{
    int64_t m;
    if (n == 0u) { return 0; }
    m = sum * 10;
    m = (m >= 0) ? (m + (int64_t)n / 2) / (int64_t)n : (m - (int64_t)n / 2) / (int64_t)n;
    return (int32_t)m;
}

static void acquire(sample_t *s)
{
    (void)memset(s, 0, sizeof(*s));
    s->t_ms = Board_Millis();

    /* --- HC-SR04 --- */
    s->us_st = US_Measure(&s->us_raw, &s->echo_us);
    switch (s->us_st) {
        case US_OK:             s_diag.us_ok++;      break;
        case US_ERR_TIMEOUT:    s_diag.us_timeout++; break;
        case US_ERR_RANGE:      s_diag.us_range++;   break;
        default:                s_diag.us_stuck++;   break;
    }

    /* --- VL53L0X --- */
    s->tof_st = TOF_Measure(&s->tof_raw, &s->tof_rs, &s->tof_err);
    switch (s->tof_st) {
        case TOF_OK:          s_diag.tof_ok++;      break;
        case TOF_ERR_I2C:     s_diag.tof_i2c++;     break;
        case TOF_ERR_STATUS:  s_diag.tof_status++;  break;
        case TOF_ERR_RANGE:   s_diag.tof_range++;   break;
        default:              s_diag.tof_offline++; break;
    }
    if (s->tof_st != TOF_ERR_OFFLINE) {
        s_diag.last_tof_rs  = s->tof_rs;
        s_diag.last_tof_err = s->tof_err;
    }

    /* --- фільтр (тільки достовірні значення потрапляють у вікно) --- */
    s->us_mm  = s->us_raw;
    s->tof_mm = s->tof_raw;
    if (s_filter != 0u) {
        if (s->us_st == US_OK)   { median_push(&s_med_us, s->us_raw);   s->us_mm  = median_get(&s_med_us); }
        if (s->tof_st == TOF_OK) { median_push(&s_med_tof, s->tof_raw); s->tof_mm = median_get(&s_med_tof); }
    }

    /* --- перевірка коректності та абсолютна різниця --- */
    s->both_ok = (uint8_t)((s->us_st == US_OK) && (s->tof_st == TOF_OK));
    if (s->both_ok != 0u) {
        s->diff_mm = (s->us_mm > s->tof_mm) ? (uint16_t)(s->us_mm - s->tof_mm)
                                            : (uint16_t)(s->tof_mm - s->us_mm);
        s->alarm = (uint8_t)(s->diff_mm > s_thr_mm);
        s_diag.both_ok++;
        if (s->alarm != 0u) { s_diag.alarms++; }
    }
    s_diag.cycles++;
}

static void show_led(const sample_t *s)
{
    if (s_mode == MODE_EXP)                                { Board_LedSetPattern(LED_PAT_EXP);      }
    else if (s->alarm != 0u)                               { Board_LedSetPattern(LED_PAT_ON);       }
    else if (s->both_ok != 0u)                             { Board_LedSetPattern(LED_PAT_OK);       }
    else if ((s->us_st == US_OK) || (s->tof_st == TOF_OK)) { Board_LedSetPattern(LED_PAT_ONE_BAD);  }
    else                                                   { Board_LedSetPattern(LED_PAT_BOTH_BAD); }
}

static void print_csv_header(void)
{
    UIO_Str("t_ms,us_mm,us_status,echo_us,tof_mm,tof_status,tof_range_status,diff_mm,alarm");
    UIO_NL();
}

static void print_sample(const sample_t *s)
{
    if (s_csv != 0u) {
        UIO_U32(s->t_ms);                     UIO_Chr(',');
        UIO_U32(s->us_mm);                    UIO_Chr(',');
        UIO_Str(US_StatusStr(s->us_st));      UIO_Chr(',');
        UIO_U32(s->echo_us);                  UIO_Chr(',');
        UIO_U32(s->tof_mm);                   UIO_Chr(',');
        UIO_Str(TOF_StatusStr(s->tof_st));    UIO_Chr(',');
        UIO_U32(s->tof_rs);                   UIO_Chr(',');
        if (s->both_ok != 0u) { UIO_U32(s->diff_mm); } else { UIO_Str("-1"); }
        UIO_Chr(',');
        UIO_U32(s->alarm);
        UIO_NL();
        return;
    }

    UIO_Str("t=");    UIO_Ms(s->t_ms);   UIO_Str("s  US=");
    if (s->us_st == US_OK) { UIO_U32w(s->us_mm, 4u); UIO_Str("mm OK        "); }
    else                   { UIO_Str("----mm "); UIO_Str(US_StatusStr(s->us_st)); UIO_Str("  "); }

    UIO_Str("ToF=");
    if (s->tof_st == TOF_OK) {
        UIO_U32w(s->tof_mm, 4u); UIO_Str("mm OK        ");
    } else {
        UIO_Str("----mm "); UIO_Str(TOF_StatusStr(s->tof_st));
        if (s->tof_st == TOF_ERR_STATUS) { UIO_Chr('('); UIO_Str(TOF_RangeStatusStr(s->tof_rs)); UIO_Chr(')'); }
        UIO_Str("  ");
    }

    UIO_Str("|d|=");
    if (s->both_ok != 0u) { UIO_U32w(s->diff_mm, 4u); UIO_Str("mm"); }
    else                  { UIO_Str("----"); }
    if (s_filter != 0u)   { UIO_Str(" [F]"); }
    if (s->alarm != 0u)   { UIO_Str("  ALARM>"); UIO_U32(s_thr_mm); }
    UIO_NL();
}

static void exp_start(uint16_t n)
{
    s_exp_n = n;
    s_exp_attempts = 0u;
    acc_u_reset(&s_acc_us);
    acc_u_reset(&s_acc_tof);
    acc_u_reset(&s_acc_abs);
    acc_s_reset(&s_acc_d);
    s_mode_prev = (s_mode == MODE_EXP) ? MODE_PAUSE : s_mode;
    s_mode = MODE_EXP;
    UIO_Str("EXP start: N="); UIO_U32(n);
    UIO_Str(", ToF profile="); UIO_Str(TOF_ProfileStr(TOF_GetProfile()));
    UIO_Str(", T="); UIO_I32(US_GetTemperature()); UIO_Str("C, filter=OFF(raw)");
    UIO_NL();
    UIO_Str("EXP,i,us_mm,tof_mm,d_mm(us-tof)"); UIO_NL();
}

static void print_acc_u(const char *name, const acc_u_t *a)
{
    UIO_Str(name);
    UIO_Str(" mean=");  UIO_Fixed1(mean_x10(a->n, (int64_t)a->sum));
    UIO_Str(" std=");   UIO_Fixed1((int32_t)std_x10(a->n, (int64_t)a->sum, a->sumsq));
    UIO_Str(" min=");   UIO_U32(a->n ? a->min : 0u);
    UIO_Str(" max=");   UIO_U32(a->max);
    UIO_Str(" mm");     UIO_NL();
}

static void exp_finish(void)
{
    UIO_Str("==== EXP RESULT: valid "); UIO_U32(s_acc_us.n);
    UIO_Str(" of "); UIO_U32(s_exp_attempts); UIO_Str(" attempts ===="); UIO_NL();
    if (s_acc_us.n > 0u) {
        print_acc_u("US     :", &s_acc_us);
        print_acc_u("ToF    :", &s_acc_tof);
        print_acc_u("|d|    :", &s_acc_abs);
        UIO_Str("d=US-ToF: mean="); UIO_Fixed1(mean_x10(s_acc_d.n, s_acc_d.sum));
        UIO_Str(" std=");  UIO_Fixed1((int32_t)std_x10(s_acc_d.n, s_acc_d.sum, s_acc_d.sumsq));
        UIO_Str(" min=");  UIO_I32(s_acc_d.min);
        UIO_Str(" max=");  UIO_I32(s_acc_d.max);
        UIO_Str(" mm  (mean>0: US reads more)"); UIO_NL();
    }
    s_mode = s_mode_prev;
    s_t_next = Board_Millis() + s_period_ms;
}

static void exp_step(const sample_t *s)
{
    s_exp_attempts++;
    if (s->both_ok != 0u) {
        int32_t d = (int32_t)s->us_raw - (int32_t)s->tof_raw;
        acc_u_add(&s_acc_us,  s->us_raw);
        acc_u_add(&s_acc_tof, s->tof_raw);
        acc_u_add(&s_acc_abs, (uint32_t)((d < 0) ? -d : d));
        acc_s_add(&s_acc_d, d);
        UIO_Str("EXP,"); UIO_U32(s_acc_us.n); UIO_Chr(',');
        UIO_U32(s->us_raw); UIO_Chr(','); UIO_U32(s->tof_raw); UIO_Chr(',');
        UIO_I32(d); UIO_NL();
    } else {
        UIO_Str("EXP,skip,US="); UIO_Str(US_StatusStr(s->us_st));
        UIO_Str(",ToF=");        UIO_Str(TOF_StatusStr(s->tof_st)); UIO_NL();
    }
    /* завершення: набрано N або вичерпано 2N спроб (захист від нескінченного режиму) */
    if ((s_acc_us.n >= s_exp_n) || (s_exp_attempts >= (uint16_t)(2u * s_exp_n))) {
        exp_finish();
    }
}

static void do_cycle(void)
{
    sample_t s;
    uint32_t t0 = Board_Millis(), dt;

    acquire(&s);
    if (s_mode == MODE_EXP) {
        exp_step(&s);
    } else {
        print_sample(&s);
    }
    show_led(&s);

    dt = Board_Millis() - t0;
    if (dt > s_diag.max_cycle_ms) { s_diag.max_cycle_ms = dt; }
}

static void print_kv(const char *k, uint32_t v)
{
    UIO_Str(k); UIO_U32(v); UIO_NL();
}

static void print_diag(void)
{
    UIO_Str("==== DIAGNOSTICS ===="); UIO_NL();
    UIO_Str("uptime, s        : "); UIO_Ms(Board_Millis()); UIO_NL();
    UIO_Str("reset reason     : "); UIO_Str(Board_ResetReason()); UIO_NL();
    UIO_Str("mode             : ");
    UIO_Str((s_mode == MODE_RUN) ? "RUN" : (s_mode == MODE_PAUSE) ? "PAUSE" : "EXP"); UIO_NL();
    print_kv("period, ms       : ", s_period_ms);
    print_kv("alarm thr, mm    : ", s_thr_mm);
    print_kv("median filter    : ", s_filter);
    UIO_Str("temperature, C   : "); UIO_I32(US_GetTemperature()); UIO_NL();
    UIO_Str("ToF profile      : "); UIO_Str(TOF_ProfileStr(TOF_GetProfile())); UIO_NL();
    UIO_Str("ToF state        : "); UIO_Str(TOF_IsOnline() ? "ONLINE" : "OFFLINE"); UIO_NL();
    print_kv("cycles           : ", s_diag.cycles);
    print_kv("  both valid     : ", s_diag.both_ok);
    print_kv("  alarms         : ", s_diag.alarms);
    print_kv("  overruns       : ", s_diag.overruns);
    print_kv("  max cycle, ms  : ", s_diag.max_cycle_ms);
    print_kv("US  ok           : ", s_diag.us_ok);
    print_kv("US  timeout      : ", s_diag.us_timeout);
    print_kv("US  out of range : ", s_diag.us_range);
    print_kv("US  echo stuck   : ", s_diag.us_stuck);
    print_kv("ToF ok           : ", s_diag.tof_ok);
    print_kv("ToF i2c/api err  : ", s_diag.tof_i2c);
    print_kv("ToF range status : ", s_diag.tof_status);
    print_kv("ToF out of range : ", s_diag.tof_range);
    print_kv("ToF offline skip : ", s_diag.tof_offline);
    print_kv("ToF re-inits     : ", TOF_ResetCount());
    print_kv("I2C errors total : ", TOF_I2cErrorCount());
    UIO_Str("last RangeStatus : "); UIO_U32(s_diag.last_tof_rs);
    UIO_Chr(' ');                   UIO_Str(TOF_RangeStatusStr(s_diag.last_tof_rs)); UIO_NL();
    UIO_Str("last ST API err  : "); UIO_I32(s_diag.last_tof_err); UIO_NL();
}

static void test_result(const char *name, uint8_t ok)
{
    UIO_Str("  ["); UIO_Str(ok ? "PASS" : "FAIL"); UIO_Str("] "); UIO_Str(name); UIO_NL();
}

void App_PeripheralTest(void)
{
    uint8_t  ok, id = 0u, found = 0u, i;
    uint8_t  a;
    uint32_t t0, dt;
    uint16_t mm;
    uint32_t echo;
    uint8_t  rs;
    int32_t  err;
    us_status_t  us;
    tof_status_t ts;

    UIO_Str("==== PERIPHERAL TEST ===="); UIO_NL();

    /* 1. UART - якщо цей текст видно, TX працює */
    test_result("UART TX (you can read this)", 1u);

    /* 2. GPIO: LED */
    for (i = 0u; i < 3u; i++) {
        Board_LedWrite(1u); Board_DelayMs(200u);
        Board_LedWrite(0u); Board_DelayMs(200u);
    }
    test_result("GPIO LED: 3 blinks (check visually)", 1u);

    /* 3. Timer: порівнюємо системний тік із програмною затримкою CyDelay */
    t0 = Board_Millis();
    CyDelay(100u);
    dt = Board_Millis() - t0;
    UIO_Str("  Timer_Tick: CyDelay(100) = "); UIO_U32(dt); UIO_Str(" ms"); UIO_NL();
    test_result("Timer 1 kHz tick", (uint8_t)((dt >= 98u) && (dt <= 102u)));

    /* 4. GPIO: кнопка */
    UIO_Str("  SW2 state: "); UIO_Str(SW2_Read() ? "released" : "PRESSED"); UIO_NL();

    /* 5. I2C: сканування шини */
    UIO_Str("  I2C scan:");
    for (a = 0x08u; a < 0x78u; a++) {
        if (PSOC_I2C_Probe(a) == 0) {
            UIO_Str(" 0x"); UIO_Hex8(a);
            found++;
        }
        Board_WdtFeed();
    }
    if (found == 0u) { UIO_Str(" none"); }
    UIO_NL();
    test_result("I2C device at 0x29 (VL53L0X)", (uint8_t)(PSOC_I2C_Probe(TOF_I2C_ADDR_8BIT >> 1) == 0));

    /* 6. VL53L0X: ідентифікатор + одне вимірювання */
    err = TOF_ReadModelId(&id);
    UIO_Str("  VL53L0X model id (reg 0xC0) = 0x"); UIO_Hex8(id); UIO_Str(", expected 0xEE"); UIO_NL();
    test_result("VL53L0X model id", (uint8_t)((err == 0) && (id == TOF_MODEL_ID)));
    test_result("VL53L0X init (ST API)", TOF_IsOnline());
    if (TOF_IsOnline() != 0u) {
        ts = TOF_Measure(&mm, &rs, &err);
        UIO_Str("  ToF single: "); UIO_U32(mm); UIO_Str(" mm, status="); UIO_Str(TOF_StatusStr(ts));
        UIO_Str(", RangeStatus="); UIO_Str(TOF_RangeStatusStr(rs)); UIO_NL();
        test_result("VL53L0X ranging", (uint8_t)((ts == TOF_OK) || (ts == TOF_ERR_STATUS) || (ts == TOF_ERR_RANGE)));
    }

    /* 7. HC-SR04: рівень Echo у спокої + 3 виміри */
    UIO_Str("  Echo idle level: "); UIO_U32(Echo_Read()); UIO_NL();
    test_result("HC-SR04 Echo idle = 0", (uint8_t)(Echo_Read() == 0u));
    ok = 0u;
    for (i = 0u; i < 3u; i++) {
        us = US_Measure(&mm, &echo);
        UIO_Str("  US #"); UIO_U32(i + 1u); UIO_Str(": echo="); UIO_U32(echo);
        UIO_Str(" us, "); UIO_U32(mm); UIO_Str(" mm, "); UIO_Str(US_StatusStr(us)); UIO_NL();
        if ((us == US_OK) || (us == US_ERR_RANGE)) { ok = 1u; }   /* echo отримано */
    }
    test_result("HC-SR04 echo received", ok);
    if (s_mode == MODE_PAUSE) { Board_LedSetPattern(LED_PAT_PAUSE); }   /* у RUN ритм задасть наступний цикл */
    UIO_Str("==== END OF TEST ===="); UIO_NL();
}

static void print_help(void)
{
    UIO_Str("Commands:"); UIO_NL();
    UIO_Str("  help          - this list"); UIO_NL();
    UIO_Str("  test          - peripheral self-test"); UIO_NL();
    UIO_Str("  run | stop    - periodic mode on / pause"); UIO_NL();
    UIO_Str("  once          - single measurement (SW2 in pause does the same)"); UIO_NL();
    UIO_Str("  period N      - period, ms (100..5000)"); UIO_NL();
    UIO_Str("  thr N         - |d| alarm threshold, mm (1..2000)"); UIO_NL();
    UIO_Str("  filt 0|1      - median filter (window 5)"); UIO_NL();
    UIO_Str("  temp N        - air temperature, C (-20..50) for sound speed"); UIO_NL();
    UIO_Str("  prof 0|1|2    - ToF profile: default / high speed / high accuracy"); UIO_NL();
    UIO_Str("  fmt 0|1       - output: text / CSV"); UIO_NL();
    UIO_Str("  exp N         - experiment: N valid samples (5..200) + statistics"); UIO_NL();
    UIO_Str("  diag          - diagnostics counters"); UIO_NL();
    UIO_Str("  init          - re-initialise VL53L0X"); UIO_NL();
    UIO_Str("  reset         - software reset MCU"); UIO_NL();
}

static void bad_arg(void)
{
    UIO_Str("ERR: bad argument"); UIO_NL();
}

static void ok_msg(void)
{
    UIO_Str("OK"); UIO_NL();
}

static void handle_command(const char *c)
{
    int32_t v;

    if (strcmp(c, "help") == 0)        { print_help(); }
    else if (strcmp(c, "test") == 0)   { App_PeripheralTest(); }
    else if (strcmp(c, "diag") == 0)   { print_diag(); }
    else if (strcmp(c, "run") == 0)    { s_mode = MODE_RUN; s_t_next = Board_Millis(); ok_msg(); }
    else if (strcmp(c, "stop") == 0)   { s_mode = MODE_PAUSE; Board_LedSetPattern(LED_PAT_PAUSE); ok_msg(); }
    else if (strcmp(c, "once") == 0)   { do_cycle(); }
    else if (strcmp(c, "reset") == 0)  { UIO_Str("reset..."); UIO_NL(); CyDelay(20u); CySoftwareReset(); }
    else if (strcmp(c, "init") == 0) {
        v = TOF_Init();
        UIO_Str("TOF_Init -> "); UIO_I32(v); UIO_NL();
    }
    else if (cmd_arg(c, "period", &v)) {
        if ((v >= (int32_t)PERIOD_MIN_MS) && (v <= (int32_t)PERIOD_MAX_MS)) {
            s_period_ms = (uint32_t)v;
            if ((TOF_GetProfile() == TOF_PROFILE_HIGH_ACCURACY) && (s_period_ms < 300u)) {
                s_period_ms = 300u;
                UIO_Str("note: HIGH_ACCURACY needs >= 300 ms; ");
            }
            ok_msg();
        } else { bad_arg(); }
    }
    else if (cmd_arg(c, "thr", &v)) {
        if ((v >= 1) && (v <= 2000)) { s_thr_mm = (uint16_t)v; ok_msg(); } else { bad_arg(); }
    }
    else if (cmd_arg(c, "filt", &v)) {
        if ((v == 0) || (v == 1)) {
            s_filter = (uint8_t)v;
            median_reset(&s_med_us);
            median_reset(&s_med_tof);
            ok_msg();
        } else { bad_arg(); }
    }
    else if (cmd_arg(c, "temp", &v)) {
        if ((v >= -20) && (v <= 50)) { US_SetTemperature((int8_t)v); ok_msg(); } else { bad_arg(); }
    }
    else if (cmd_arg(c, "prof", &v)) {
        if ((v >= 0) && (v < (int32_t)TOF_PROFILE_COUNT)) {
            int32_t r = TOF_SetProfile((tof_profile_t)v);
            if ((v == (int32_t)TOF_PROFILE_HIGH_ACCURACY) && (s_period_ms < 300u)) {
                s_period_ms = 300u;
                UIO_Str("period raised to 300 ms"); UIO_NL();
            }
            UIO_Str("profile "); UIO_Str(TOF_ProfileStr((tof_profile_t)v));
            UIO_Str(" -> "); UIO_I32(r); UIO_NL();
        } else { bad_arg(); }
    }
    else if (cmd_arg(c, "fmt", &v)) {
        if ((v == 0) || (v == 1)) {
            s_csv = (uint8_t)v;
            if (s_csv != 0u) { print_csv_header(); } else { ok_msg(); }
        } else { bad_arg(); }
    }
    else if (cmd_arg(c, "exp", &v)) {
        if ((v >= 5) && (v <= (int32_t)EXP_MAX_SAMPLES)) { exp_start((uint16_t)v); } else { bad_arg(); }
    }
    else if (strcmp(c, "exp") == 0)    { exp_start(EXP_DEFAULT_SAMPLES); }
    else {
        UIO_Str("ERR: unknown command, type 'help'"); UIO_NL();
    }
}

void App_Init(void)
{
    (void)memset(&s_diag, 0, sizeof(s_diag));
    median_reset(&s_med_us);
    median_reset(&s_med_tof);
    print_help();
    s_t_next = Board_Millis();
}

void App_Loop(void)
{
    uint32_t now;

    Board_WdtFeed();

    /* команди з UART */
    if (UIO_GetLine(s_line, (uint8_t)sizeof(s_line)) != 0u) {
        handle_command(s_line);
    }

    /* кнопка SW2: у паузі - одиночний замір, у RUN - пауза */
    if (Board_ButtonPressed() != 0u) {
        if (s_mode == MODE_PAUSE) {
            do_cycle();
        } else if (s_mode == MODE_RUN) {
            s_mode = MODE_PAUSE;
            Board_LedSetPattern(LED_PAT_PAUSE);
            UIO_Str("PAUSE (SW2). Press SW2 for single shot, 'run' to resume"); UIO_NL();
        } else {
            /* під час експерименту кнопка ігнорується */
        }
    }

    /* захист: автоматичне відновлення ToF після серії збоїв */
    TOF_Service();

    /* планувальник періодичного вимірювання */
    if (s_mode != MODE_PAUSE) {
        now = Board_Millis();
        if ((int32_t)(now - s_t_next) >= 0) {
            s_t_next += s_period_ms;
            if ((int32_t)(now - s_t_next) >= 0) {   /* відстали більше ніж на період */
                s_diag.overruns++;
                s_t_next = now + s_period_ms;
            }
            do_cycle();
        }
    }
}
