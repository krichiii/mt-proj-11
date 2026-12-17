#include <project.h>
#include <stddef.h>
#include "hcsr04.h"
#include "board.h"
#include "app_config.h"

static volatile uint8_t  s_done = 0u;
static volatile uint32_t s_capture = 0u;
static uint32_t          s_last_trig_ms = 0u;
static uint8_t           s_first = 1u;
static int8_t            s_temp_c = TEMP_DEFAULT_C;

CY_ISR(Echo_ISR)
{
    uint32_t src = Echo_Cnt_GetInterruptSource();
    if ((src & Echo_Cnt_INTR_MASK_CC_MATCH) != 0u) {
        s_capture = Echo_Cnt_ReadCapture();
        s_done = 1u;
    }
    Echo_Cnt_ClearInterrupt(src);
}

void US_Init(void)
{
    Trig_Write(0u);
    Echo_Cnt_Start();
    isr_echo_StartEx(Echo_ISR);
}

void US_SetTemperature(int8_t temp_c)
{
    s_temp_c = temp_c;
}

int8_t US_GetTemperature(void)
{
    return s_temp_c;
}

us_status_t US_Measure(uint16_t *mm, uint32_t *echo_us)
{
    uint32_t start, us, c_x10, d;

    /* Захист: не частіше ніж раз на US_MIN_INTERVAL_MS (інакше ловимо старе відлуння) */
    if (s_first == 0u) {
        while ((Board_Millis() - s_last_trig_ms) < US_MIN_INTERVAL_MS) {
            Board_WdtFeed();
        }
    }
    s_first = 0u;

    if (Echo_Read() != 0u) {
        *mm = 0u;
        if (echo_us != NULL) { *echo_us = 0u; }
        s_last_trig_ms = Board_Millis();
        return US_ERR_ECHO_STUCK;
    }

    s_done = 0u;

    Trig_Write(1u);
    CyDelayUs(US_TRIG_PULSE_US);
    Trig_Write(0u);
    s_last_trig_ms = Board_Millis();

    start = Board_Millis();
    while ((s_done == 0u) && ((Board_Millis() - start) <= US_ECHO_TIMEOUT_MS)) {
        /* чекаємо спадаючого фронту Echo (захоплення в ISR) */
    }

    if (s_done == 0u) {
        *mm = 0u;
        if (echo_us != NULL) { *echo_us = 0u; }
        return US_ERR_TIMEOUT;
    }

    us = s_capture;
    if (echo_us != NULL) { *echo_us = us; }

    c_x10 = (uint32_t)(3313 + 6 * (int32_t)s_temp_c);
    d = (us * c_x10 + 10000u) / 20000u;           /* з округленням */
    *mm = (d > 0xFFFFu) ? 0xFFFFu : (uint16_t)d;

    if ((d < US_MIN_MM) || (d > US_MAX_MM)) {
        return US_ERR_RANGE;
    }
    return US_OK;
}

const char *US_StatusStr(us_status_t s)
{
    switch (s) {
        case US_OK:             return "OK";
        case US_ERR_TIMEOUT:    return "TIMEOUT";
        case US_ERR_ECHO_STUCK: return "ECHO_STUCK";
        case US_ERR_RANGE:      return "RANGE";
        default:                return "?";
    }
}
