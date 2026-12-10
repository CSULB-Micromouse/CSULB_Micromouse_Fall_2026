#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "stm32f411xe.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
@brief Initializes a UART, 8 data bits, no parity, 1 stop bit, no flow control
       USART1: PA9 (TX), PA10 (RX) -> BLE module
       USART2: PA2 (TX), PA3 (RX)  -> ST-Link USB virtual COM port
@param uart USART1 or USART2
@param baud Baud rate (115200 for both on this board)
@return true if successful, false if the UART is not supported
*/
bool UART_Init(USART_TypeDef *uart, uint32_t baud);

/*
@brief Sends bytes, blocks until all bytes are sent
@param uart USART1 or USART2
@param data Pointer to bytes to send
@param length Number of bytes to send
@return true if successful, false on timeout
*/
bool UART_Write(USART_TypeDef *uart, const uint8_t *data, uint16_t length);

/*
@brief Sends a null terminated string
@param uart USART1 or USART2
@param str String to send
@return true if successful, false on timeout
*/
bool UART_WriteString(USART_TypeDef *uart, const char *str);

/*
@brief Reads one byte if one is waiting, does not block
@param uart USART1 or USART2
@param byte Byte to fill
@return true if a byte was read, false if nothing was waiting
*/
bool UART_ReadByte(USART_TypeDef *uart, uint8_t *byte);

#ifdef __cplusplus
}
#endif