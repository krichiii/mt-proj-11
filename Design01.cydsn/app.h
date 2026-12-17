#ifndef APP_H
#define APP_H

#include <stdint.h>

void App_Init(void);       /* після ініціалізації периферії */
void App_Loop(void);       /* один прохід суперциклу (викликати безперервно) */

void App_PeripheralTest(void);

#endif /* APP_H */
