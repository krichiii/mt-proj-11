#include <project.h>
#include <string.h>
#include "tof.h"
#include "board.h"
#include "app_config.h"
#include "st-api/vl53l0x_api.h"

static VL53L0X_Dev_t s_dev;
static uint8_t       s_online = 0u;
static uint8_t       s_consec_err = 0u;
static uint32_t      s_resets = 0u;
static uint32_t      s_next_try_ms = 0u;
static tof_profile_t s_profile = TOF_PROFILE_DEFAULT;

static void tof_hw_reset(void)
{
    TOF_XSHUT_Write(0u);          /* XSHUT = 0 -> hardware standby */
    Board_DelayMs(10u);
    TOF_XSHUT_Write(1u);          /* відпускаємо (pull-up модуля) */
    Board_DelayMs(5u);            /* tBOOT max 1.2 мс + запас */
}

static VL53L0X_Error tof_apply_profile(tof_profile_t p)
{
    VL53L0X_Error st = VL53L0X_ERROR_NONE;
    FixPoint1616_t signal = (FixPoint1616_t)(25u * 65536u / 100u);   /* 0.25 MCPS */
    FixPoint1616_t sigma;
    uint32_t budget_us;

    switch (p) {
        case TOF_PROFILE_HIGH_SPEED:
            sigma = (FixPoint1616_t)(32u * 65536u); budget_us = 20000u;  break;
        case TOF_PROFILE_HIGH_ACCURACY:
            sigma = (FixPoint1616_t)(18u * 65536u); budget_us = 200000u; break;
        default:
            sigma = (FixPoint1616_t)(18u * 65536u); budget_us = 33000u;  break;
    }

    st = VL53L0X_SetLimitCheckEnable(&s_dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1u);
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_SetLimitCheckEnable(&s_dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1u);
    }
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_SetLimitCheckValue(&s_dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, signal);
    }
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_SetLimitCheckValue(&s_dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, sigma);
    }
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(&s_dev, budget_us);
    }
    return st;
}

int32_t TOF_Init(void)
{
    VL53L0X_Error st;
    uint32_t ref_spad_count = 0u;
    uint8_t  is_aperture = 0u, vhv = 0u, phase = 0u;

    s_online = 0u;
    s_consec_err = 0u;

    tof_hw_reset();

    (void)memset(&s_dev, 0, sizeof(s_dev));
    s_dev.I2cDevAddr      = TOF_I2C_ADDR_8BIT;
    s_dev.comms_type      = 1u;     /* I2C */
    s_dev.comms_speed_khz = 400u;

    st = VL53L0X_DataInit(&s_dev);
    Board_WdtFeed();
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_StaticInit(&s_dev);
        Board_WdtFeed();
    }
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_PerformRefSpadManagement(&s_dev, &ref_spad_count, &is_aperture);
        Board_WdtFeed();
    }
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_PerformRefCalibration(&s_dev, &vhv, &phase);
        Board_WdtFeed();
    }
    if (st == VL53L0X_ERROR_NONE) {
        st = VL53L0X_SetDeviceMode(&s_dev, VL53L0X_DEVICEMODE_SINGLE_RANGING);
    }
    if (st == VL53L0X_ERROR_NONE) {
        st = tof_apply_profile(s_profile);
    }

    if (st == VL53L0X_ERROR_NONE) {
        s_online = 1u;
    } else {
        s_next_try_ms = Board_Millis() + TOF_REINIT_BACKOFF_MS;
    }
    return (int32_t)st;
}

uint8_t TOF_IsOnline(void)
{
    return s_online;
}

int32_t TOF_ReadModelId(uint8_t *id)
{
    VL53L0X_Dev_t probe;
    probe.I2cDevAddr = TOF_I2C_ADDR_8BIT;
    return (int32_t)VL53L0X_RdByte(&probe, VL53L0X_REG_IDENTIFICATION_MODEL_ID, id);
}

tof_status_t TOF_Measure(uint16_t *mm, uint8_t *range_status, int32_t *api_err)
{
    VL53L0X_RangingMeasurementData_t data;
    VL53L0X_Error st;

    *mm = 0u;
    *range_status = 255u;
    *api_err = 0;

    if (s_online == 0u) {
        return TOF_ERR_OFFLINE;
    }

    st = VL53L0X_PerformSingleRangingMeasurement(&s_dev, &data);
    *api_err = (int32_t)st;
    if (st != VL53L0X_ERROR_NONE) {
        if (s_consec_err < 255u) { s_consec_err++; }
        return TOF_ERR_I2C;
    }
    s_consec_err = 0u;               /* зв'язок є - лічильник збоїв шини скидаємо */

    *mm = data.RangeMilliMeter;
    *range_status = data.RangeStatus;

    if (data.RangeStatus != 0u) {
        return TOF_ERR_STATUS;       /* немає цілі / слабкий сигнал - не апаратний збій */
    }
    if ((data.RangeMilliMeter < TOF_MIN_MM) || (data.RangeMilliMeter > TOF_MAX_MM)) {
        return TOF_ERR_RANGE;
    }
    return TOF_OK;
}

void TOF_Service(void)
{
    uint32_t now = Board_Millis();

    if ((s_online != 0u) && (s_consec_err >= TOF_MAX_CONSEC_ERRORS)) {
        s_online = 0u;               /* переходимо в режим відновлення */
        s_next_try_ms = now;
    }
    if ((s_online == 0u) && ((int32_t)(now - s_next_try_ms) >= 0)) {
        s_resets++;
        (void)TOF_Init();            /* при невдачі сам призначить наступну спробу */
    }
}

int32_t TOF_SetProfile(tof_profile_t p)
{
    VL53L0X_Error st = VL53L0X_ERROR_NONE;
    if (p >= TOF_PROFILE_COUNT) {
        return -1;
    }
    s_profile = p;
    if (s_online != 0u) {
        st = tof_apply_profile(p);
    }
    return (int32_t)st;
}

tof_profile_t TOF_GetProfile(void)
{
    return s_profile;
}

const char *TOF_ProfileStr(tof_profile_t p)
{
    switch (p) {
        case TOF_PROFILE_DEFAULT:       return "DEFAULT(33ms)";
        case TOF_PROFILE_HIGH_SPEED:    return "HIGH_SPEED(20ms)";
        case TOF_PROFILE_HIGH_ACCURACY: return "HIGH_ACCURACY(200ms)";
        default:                        return "?";
    }
}

const char *TOF_StatusStr(tof_status_t s)
{
    switch (s) {
        case TOF_OK:          return "OK";
        case TOF_ERR_I2C:     return "I2C_ERR";
        case TOF_ERR_STATUS:  return "STATUS";
        case TOF_ERR_RANGE:   return "RANGE";
        case TOF_ERR_OFFLINE: return "OFFLINE";
        default:              return "?";
    }
}

const char *TOF_RangeStatusStr(uint8_t rs)
{
    switch (rs) {
        case 0u:  return "valid";
        case 1u:  return "sigma_fail";
        case 2u:  return "signal_fail";
        case 3u:  return "min_range_fail";
        case 4u:  return "phase_fail";
        case 5u:  return "hw_fail";
        default:  return "none";
    }
}

uint32_t TOF_ResetCount(void)
{
    return s_resets;
}

uint32_t TOF_I2cErrorCount(void)
{
    return g_vl53l0x_i2c_errors;
}
