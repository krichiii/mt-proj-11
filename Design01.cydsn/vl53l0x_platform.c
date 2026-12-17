#include <project.h>
#include "vl53l0x_platform.h"
#include "st-api/vl53l0x_api.h"
#include "app_config.h"
#include "board.h"

#define VL53L0X_MAX_I2C_XFER_SIZE   64u

volatile uint32_t g_vl53l0x_i2c_errors = 0u;

static void i2c_recover(void)
{
    I2C_Stop();
    CyDelayUs(50u);
    I2C_Start();
}

/* Очікування завершення транзакції з таймаутом. 0 - успіх. */
static int32_t i2c_wait(uint32_t done_flag)
{
    uint32_t t = 0u;
    while ((I2C_I2CMasterStatus() & done_flag) == 0u) {
        CyDelayUs(10u);
        t += 10u;
        if (t >= I2C_TIMEOUT_US) {
            i2c_recover();
            return -1;                       /* таймаут: шина зависла / немає підтягування */
        }
    }
    if ((I2C_I2CMasterStatus() & I2C_I2C_MSTAT_ERR_XFER) != 0u) {
        return -2;                           /* NAK адреси/даних, втрата арбітражу */
    }
    return 0;
}

static int32_t i2c_write(uint8_t addr8, uint8_t *buf, uint32_t n)
{
    uint32_t rc;
    (void)I2C_I2CMasterClearStatus();
    rc = I2C_I2CMasterWriteBuf((uint32)(addr8 >> 1), buf, n, I2C_I2C_MODE_COMPLETE_XFER);
    if (rc != I2C_I2C_MSTR_NO_ERROR) {
        return -3;                           /* шина зайнята / помилка запуску */
    }
    return i2c_wait(I2C_I2C_MSTAT_WR_CMPLT);
}

static int32_t i2c_read(uint8_t addr8, uint8_t index, uint8_t *buf, uint32_t n)
{
    uint32_t rc;
    int32_t  r;

    r = i2c_write(addr8, &index, 1u);        /* встановлюємо вказівник регістра */
    if (r != 0) {
        return r;
    }
    (void)I2C_I2CMasterClearStatus();
    rc = I2C_I2CMasterReadBuf((uint32)(addr8 >> 1), buf, n, I2C_I2C_MODE_COMPLETE_XFER);
    if (rc != I2C_I2C_MSTR_NO_ERROR) {
        return -3;
    }
    return i2c_wait(I2C_I2C_MSTAT_RD_CMPLT);
}

static VL53L0X_Error to_status(int32_t r)
{
    if (r != 0) {
        g_vl53l0x_i2c_errors++;
        return VL53L0X_ERROR_CONTROL_INTERFACE;
    }
    return VL53L0X_ERROR_NONE;
}

/* Перевірка наявності пристрою на шині (для тесту периферії / сканера I2C).
 * Читає 1 байт за 7-бітною адресою. 0 - пристрій відповів ACK. */
int32_t PSOC_I2C_Probe(uint8_t addr7)
{
    uint8_t dummy;
    uint32_t rc;
    (void)I2C_I2CMasterClearStatus();
    rc = I2C_I2CMasterReadBuf((uint32)addr7, &dummy, 1u, I2C_I2C_MODE_COMPLETE_XFER);
    if (rc != I2C_I2C_MSTR_NO_ERROR) {
        return -3;
    }
    return i2c_wait(I2C_I2C_MSTAT_RD_CMPLT);
}

/* ------------------------------------------------------------------ API */
VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev)
{
    (void)Dev;
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev)
{
    (void)Dev;
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
    uint8_t buf[VL53L0X_MAX_I2C_XFER_SIZE + 1u];
    uint32_t i;

    if ((count == 0u) || (count > VL53L0X_MAX_I2C_XFER_SIZE)) {
        return VL53L0X_ERROR_INVALID_PARAMS;
    }
    buf[0] = index;
    for (i = 0u; i < count; i++) {
        buf[i + 1u] = pdata[i];
    }
    return to_status(i2c_write(Dev->I2cDevAddr, buf, count + 1u));
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
    if ((count == 0u) || (count > VL53L0X_MAX_I2C_XFER_SIZE)) {
        return VL53L0X_ERROR_INVALID_PARAMS;
    }
    return to_status(i2c_read(Dev->I2cDevAddr, index, pdata, count));
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data)
{
    uint8_t buf[2];
    buf[0] = index;
    buf[1] = data;
    return to_status(i2c_write(Dev->I2cDevAddr, buf, 2u));
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data)
{
    uint8_t buf[3];
    buf[0] = index;
    buf[1] = (uint8_t)(data >> 8);
    buf[2] = (uint8_t)(data & 0xFFu);
    return to_status(i2c_write(Dev->I2cDevAddr, buf, 3u));
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data)
{
    uint8_t buf[5];
    buf[0] = index;
    buf[1] = (uint8_t)(data >> 24);
    buf[2] = (uint8_t)(data >> 16);
    buf[3] = (uint8_t)(data >> 8);
    buf[4] = (uint8_t)(data & 0xFFu);
    return to_status(i2c_write(Dev->I2cDevAddr, buf, 5u));
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data)
{
    return to_status(i2c_read(Dev->I2cDevAddr, index, data, 1u));
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data)
{
    uint8_t buf[2];
    VL53L0X_Error st = to_status(i2c_read(Dev->I2cDevAddr, index, buf, 2u));
    if (st == VL53L0X_ERROR_NONE) {
        *data = (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    }
    return st;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data)
{
    uint8_t buf[4];
    VL53L0X_Error st = to_status(i2c_read(Dev->I2cDevAddr, index, buf, 4u));
    if (st == VL53L0X_ERROR_NONE) {
        *data = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
                ((uint32_t)buf[2] << 8)  |  (uint32_t)buf[3];
    }
    return st;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index, uint8_t AndData, uint8_t OrData)
{
    uint8_t data = 0u;
    VL53L0X_Error st = VL53L0X_RdByte(Dev, index, &data);
    if (st == VL53L0X_ERROR_NONE) {
        data = (uint8_t)((data & AndData) | OrData);
        st = VL53L0X_WrByte(Dev, index, data);
    }
    return st;
}

/* Викликається API у циклах очікування готовності сенсора */
VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev)
{
    (void)Dev;
    CyDelay(1u);
    Board_WdtFeed();
    return VL53L0X_ERROR_NONE;
}
