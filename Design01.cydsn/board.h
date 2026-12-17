#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

typedef enum {
    LED_PAT_OFF = 0,   /* вимкнено                                           */
    LED_PAT_ON,        /* світиться постійно           - ТРИВОГА |d| > поріг */
    LED_PAT_OK,        /* короткий спалах раз на 1 с   - обидва покази коректні */
    LED_PAT_ONE_BAD,   /* блимання 1 Гц (0.5/0.5 с)    - коректний лише один сенсор */
    LED_PAT_BOTH_BAD,  /* часте блимання 5 Гц          - обидва некоректні   */
    LED_PAT_EXP,       /* подвійний спалах раз на 1 с  - режим експерименту  */
    LED_PAT_PAUSE      /* ледь помітний спалах раз на 2 с - пауза            */
} led_pattern_t;

void     Board_Init(void);          
uint32_t Board_Millis(void);        
void     Board_DelayMs(uint32_t ms);

/* Пряме керування (тест). Вимикає автоматичний ритм до наступного SetPattern. */
void     Board_LedWrite(uint8_t on);
void     Board_LedSetPattern(led_pattern_t p);

uint8_t  Board_ButtonPressed(void);

/* Watchdog */
void     Board_WdtStart(void);
void     Board_WdtFeed(void);

const char *Board_ResetReason(void);

#endif /* BOARD_H */
