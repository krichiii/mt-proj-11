/* ========================================
 *
 * Copyright YOUR COMPANY, THE YEAR
 * All Rights Reserved
 * UNPUBLISHED, LICENSED SOFTWARE.
 *
 * CONFIDENTIAL AND PROPRIETARY INFORMATION
 * WHICH IS THE PROPERTY OF your company.
 *
 * ========================================
*/

#include <project.h>
#include "app_config.h"
#include "board.h"
#include "uart_io.h"
#include "hcsr04.h"
#include "tof.h"
#include "app.h"

int main(void)
{ 
    int32_t st;

    CyGlobalIntEnable;

    Board_Init();          // Timer_Tick + isr_tick, LED  
    UIO_Init();            // UART 115200 8N1              
    I2C_Start();           // SCB I2C master               
    US_Init();             // Echo_Cnt + isr_echo, Trig = 0 

    UIO_NL();
    UIO_Str("==== HC-SR04 vs VL53L0X  fw " FW_VERSION_STR " ===="); UIO_NL();
    UIO_Str("reset reason: "); UIO_Str(Board_ResetReason()); UIO_NL();

    UIO_Str("VL53L0X init... ");
    st = TOF_Init();
    if (st == 0) {
        UIO_Str("OK");
    } else {
        UIO_Str("FAIL, ST API error "); UIO_I32(st);
        UIO_Str(" (will retry automatically)");
    }
    UIO_NL();

    App_PeripheralTest(); 

    Board_WdtStart();
    App_Init();

    for (;;) {
        App_Loop();
    } 
}

/*
#include <project.h>

int main(void)
{
    CyGlobalIntEnable;
    UART_Start();
    for (;;) {
        LED_Write(!LED_Read());          // LED блимає раз на 0.5 с
        UART_UartPutString("alive\r\n");
        CyDelay(500u);
    }
}
*/
/* [] END OF FILE */
