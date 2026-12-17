#ifndef HCSR04_H
#define HCSR04_H

#include <stdint.h>

typedef enum {
    US_OK = 0,
    US_ERR_TIMEOUT,      
    US_ERR_ECHO_STUCK,  
    US_ERR_RANGE
} us_status_t;

void        US_Init(void);
void        US_SetTemperature(int8_t temp_c);
int8_t      US_GetTemperature(void);

/* Блокуюче вимірювання (до ~40 мс). echo_us може бути NULL. */
us_status_t US_Measure(uint16_t *mm, uint32_t *echo_us);

const char *US_StatusStr(us_status_t s);

#endif /* HCSR04_H */
