#include <project.h>
#include "board.h"
#include "app_config.h"

static volatile uint32_t s_ms = 0u;
static const char *s_reset_reason = "POR/XRES";

static void led_update_isr(uint32_t now);

/* Timer ISR */
CY_ISR(Tick_ISR)
{
    Timer_Tick_ClearInterrupt(Timer_Tick_INTR_MASK_TC);
    s_ms++;
    led_update_isr(s_ms);
}

void Board_Init(void)
{
#if USE_WATCHDOG
    if (CySysGetResetReason(CY_SYS_RESET_WDT) != 0u) {
        s_reset_reason = "WATCHDOG";
    } else if (CySysGetResetReason(CY_SYS_RESET_SW) != 0u) {
        s_reset_reason = "SOFTWARE";
    } else if (CySysGetResetReason(CY_SYS_RESET_PROTFAULT) != 0u) {
        s_reset_reason = "PROT_FAULT";
    }
#endif
    Board_LedWrite(0u);
    Timer_Tick_Start();
    isr_tick_StartEx(Tick_ISR);
}

uint32_t Board_Millis(void)
{
    /* 32-бітне читання на Cortex-M0 атомарне */
    return s_ms;
}

void Board_DelayMs(uint32_t ms)
{
    uint32_t start = Board_Millis();
    while ((Board_Millis() - start) < ms) {
        Board_WdtFeed();
    }
}

typedef struct {
    uint16_t period_ms;
    uint8_t  flashes;
    uint16_t on_ms;
    uint16_t gap_ms;
} led_rhythm_t;

static const led_rhythm_t s_rhythm[] = {
    /* LED_PAT_OFF      */ { 1000u, 0u,    0u,   0u },
    /* LED_PAT_ON       */ { 1000u, 1u, 1000u,   0u },
    /* LED_PAT_OK       */ { 1000u, 1u,   50u,   0u },
    /* LED_PAT_ONE_BAD  */ { 1000u, 1u,  500u,   0u },
    /* LED_PAT_BOTH_BAD */ {  200u, 1u,  100u,   0u },
    /* LED_PAT_EXP      */ { 1000u, 2u,   80u, 120u },
    /* LED_PAT_PAUSE    */ { 2000u, 1u,   20u,   0u },
};

static volatile led_pattern_t s_pattern = LED_PAT_OFF;
static volatile uint32_t      s_pattern_t0 = 0u;
static volatile uint8_t       s_led_manual = 1u; 

static void led_out(uint8_t on)
{
    
#if LED_ACTIVE_LOW
    LED_Write(on ? 0u : 1u);
#else
    LED_Write(on ? 1u : 0u);
#endif
}

static void led_update_isr(uint32_t now)
{
    const led_rhythm_t *r;
    uint32_t phase, slot;
    uint8_t  on = 0u;

    if (s_led_manual != 0u) {
        return;
    }
    r = &s_rhythm[s_pattern];
    phase = (now - s_pattern_t0) % r->period_ms;
    slot  = (uint32_t)r->on_ms + r->gap_ms;
    if ((r->flashes != 0u) && (phase < slot * r->flashes)) {
        on = (uint8_t)((phase % slot) < r->on_ms);
    }
    led_out(on);
}

void Board_LedWrite(uint8_t on)
{
    s_led_manual = 1u;                 /* пряме керування вимикає автоматичний ритм */
    led_out(on);
}

void Board_LedSetPattern(led_pattern_t p)
{
    uint8_t irq = CyEnterCriticalSection();
    if ((p != s_pattern) || (s_led_manual != 0u)) {   
        s_pattern    = p;
        s_pattern_t0 = s_ms;
        s_led_manual = 0u;
    }
    CyExitCriticalSection(irq);
}

uint8_t Board_ButtonPressed(void)
{
    static uint8_t  stable = 1u;      /* 1 = відпущена (pull-up) */
    static uint8_t  last_raw = 1u;
    static uint32_t t_change = 0u;
    uint8_t raw = (uint8_t)SW2_Read();
    uint32_t now = Board_Millis();

    if (raw != last_raw) {
        last_raw = raw;
        t_change = now;
    }
    if ((raw != stable) && ((now - t_change) >= BTN_DEBOUNCE_MS)) {
        stable = raw;
        if (stable == 0u) {
            return 1u;                /* фронт натискання */
        }
    }
    return 0u;
}

void Board_WdtStart(void)
{
#if USE_WATCHDOG
    /* WDT0 тактується від ILO (~32 кГц): match 0xFFFF ~ 2 с.
     * Якщо головний цикл зависне і не викличе Board_WdtFeed() - MCU скинеться. */
    CySysWdtUnlock();
    CySysWdtWriteMode(CY_SYS_WDT_COUNTER0, CY_SYS_WDT_MODE_RESET);
    CySysWdtWriteMatch(CY_SYS_WDT_COUNTER0, 0xFFFFu);
    CySysWdtWriteClearOnMatch(CY_SYS_WDT_COUNTER0, 1u);
    CySysWdtEnable(CY_SYS_WDT_COUNTER0_MASK);

#endif
}

void Board_WdtFeed(void)
{
#if USE_WATCHDOG
    CySysWdtResetCounters(CY_SYS_WDT_COUNTER0_RESET);
#endif
}

const char *Board_ResetReason(void)
{
    return s_reset_reason;
}
