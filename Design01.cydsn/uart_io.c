#include <project.h>
#include "uart_io.h"

void UIO_Init(void)
{
    UART_Start();
}

void UIO_Str(const char *s)
{
    UART_UartPutString(s);
}

void UIO_Chr(char c)
{
    UART_UartPutChar((uint32)(uint8_t)c);
}

void UIO_NL(void)
{
    UART_UartPutString("\r\n");
}

void UIO_U32(uint32_t v)
{
    char buf[11];
    uint8_t i = sizeof(buf) - 1u;
    buf[i] = '\0';
    do {
        buf[--i] = (char)('0' + (v % 10u));
        v /= 10u;
    } while ((v != 0u) && (i > 0u));
    UART_UartPutString(&buf[i]);
}

void UIO_I32(int32_t v)
{
    if (v < 0) {
        UIO_Chr('-');
        UIO_U32((uint32_t)(-(v + 1)) + 1u);   /* без переповнення для INT32_MIN */
    } else {
        UIO_U32((uint32_t)v);
    }
}

void UIO_U32w(uint32_t v, uint8_t width)
{
    uint8_t digits = 1u;
    uint32_t t = v;
    while (t >= 10u) { t /= 10u; digits++; }
    while (width > digits) { UIO_Chr(' '); width--; }
    UIO_U32(v);
}

void UIO_Hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    UIO_Chr(hex[(v >> 4) & 0x0Fu]);
    UIO_Chr(hex[v & 0x0Fu]);
}

void UIO_Ms(uint32_t ms)
{
    uint32_t frac = ms % 1000u;
    UIO_U32(ms / 1000u);
    UIO_Chr('.');
    UIO_Chr((char)('0' + frac / 100u));
    UIO_Chr((char)('0' + (frac / 10u) % 10u));
    UIO_Chr((char)('0' + frac % 10u));
}

void UIO_Fixed1(int32_t x10)
{
    if (x10 < 0) { UIO_Chr('-'); x10 = -x10; }
    UIO_U32((uint32_t)x10 / 10u);
    UIO_Chr('.');
    UIO_Chr((char)('0' + (uint32_t)x10 % 10u));
}

uint8_t UIO_GetLine(char *buf, uint8_t size)
{
    static uint8_t len = 0u;
    uint32_t ch;

    while (UART_SpiUartGetRxBufferSize() != 0u) {
        ch = UART_UartGetChar();
        if ((ch == '\r') || (ch == '\n')) {
            if (len == 0u) {
                continue;               /* порожній рядок / пара CR+LF */
            }
            buf[len] = '\0';
            len = 0u;
            UIO_NL();
            return 1u;
        } else if ((ch == 0x08u) || (ch == 0x7Fu)) {   /* Backspace */
            if (len > 0u) {
                len--;
                UIO_Str("\b \b");
            }
        } else if ((ch >= 0x20u) && (ch < 0x7Fu)) {
            if (len < (uint8_t)(size - 1u)) {
                buf[len++] = (char)ch;
                UIO_Chr((char)ch);      /* ехо */
            }
        } else {
            /* інші керуючі символи ігноруємо */
        }
    }
    return 0u;
}
