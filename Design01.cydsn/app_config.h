#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

#define FW_VERSION_STR          "1.0"

#define PERIOD_DEFAULT_MS       200u
#define PERIOD_MIN_MS           100u   /* HC-SR04: >= 60 мс між запусками + ToF ~33 мс */
#define PERIOD_MAX_MS           5000u

#define US_MIN_MM               20u   
#define US_MAX_MM               4000u 
#define US_ECHO_TIMEOUT_MS      40u    
#define US_MIN_INTERVAL_MS      60u    
#define US_TRIG_PULSE_US        10u    
#define TEMP_DEFAULT_C          20     

#define TOF_I2C_ADDR_8BIT       0x52u  /* адреса за замовчуванням (7-біт 0x29)   */
#define TOF_MODEL_ID            0xEEu  /* вміст регістра 0xC0                    */
#define TOF_MIN_MM              30u
#define TOF_MAX_MM              2000u 
#define TOF_MAX_CONSEC_ERRORS   3u    
#define TOF_REINIT_BACKOFF_MS   2000u  

#define DIFF_ALARM_DEFAULT_MM   50u   
#define MEDIAN_WINDOW           5u     
#define EXP_MAX_SAMPLES         200u   
#define EXP_DEFAULT_SAMPLES     50u

#define I2C_TIMEOUT_US          5000u 
#define USE_WATCHDOG            1    

#define LED_ACTIVE_LOW          1

#define BTN_DEBOUNCE_MS         30u

#endif /* APP_CONFIG_H */


/* [] END OF FILE */
