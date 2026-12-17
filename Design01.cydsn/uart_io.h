#ifndef UART_IO_H
#define UART_IO_H

#include <stdint.h>

void UIO_Init(void);

void UIO_Str(const char *s);
void UIO_Chr(char c);
void UIO_NL(void);
void UIO_U32(uint32_t v);
void UIO_I32(int32_t v);
void UIO_U32w(uint32_t v, uint8_t width);   /* вирівнювання пробілами вправо */
void UIO_Hex8(uint8_t v);
void UIO_Ms(uint32_t ms);                   /* "12.345" (секунди)            */
void UIO_Fixed1(int32_t x10);               /* значення*10 -> "123.4"        */

/* Неблокуючий прийом рядка команди. Повертає 1, коли рядок завершено (CR/LF);
 * рядок (без CR/LF) кладеться в buf, нуль-термінований. */
uint8_t UIO_GetLine(char *buf, uint8_t size);

#endif /* UART_IO_H */
