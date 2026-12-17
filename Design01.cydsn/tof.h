#ifndef TOF_H
#define TOF_H

#include <stdint.h>

typedef enum {
    TOF_OK = 0,
    TOF_ERR_I2C,        
    TOF_ERR_STATUS,     
    TOF_ERR_RANGE,      
    TOF_ERR_OFFLINE
} tof_status_t;

typedef enum {
    TOF_PROFILE_DEFAULT = 0,   /* 33 мс, до ~1.2 м        */
    TOF_PROFILE_HIGH_SPEED,    /* 20 мс, менша точність   */
    TOF_PROFILE_HIGH_ACCURACY, /* 200 мс, найменший шум   */
    TOF_PROFILE_COUNT
} tof_profile_t;

int32_t      TOF_Init(void);
uint8_t      TOF_IsOnline(void);

int32_t      TOF_ReadModelId(uint8_t *id);

tof_status_t TOF_Measure(uint16_t *mm, uint8_t *range_status, int32_t *api_err);

/* Викликати регулярно: після TOF_MAX_CONSEC_ERRORS помилок поспіль робить
 * апаратний reset (XSHUT) та повторну ініціалізацію з затримкою TOF_REINIT_BACKOFF_MS. */
void         TOF_Service(void);

int32_t      TOF_SetProfile(tof_profile_t p);
tof_profile_t TOF_GetProfile(void);
const char  *TOF_ProfileStr(tof_profile_t p);

const char  *TOF_StatusStr(tof_status_t s);
const char  *TOF_RangeStatusStr(uint8_t rs);

/* Лічильники для діагностики */
uint32_t     TOF_ResetCount(void);
uint32_t     TOF_I2cErrorCount(void);   /* з платформного шару */

#endif /* TOF_H */
