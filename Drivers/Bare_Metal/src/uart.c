#include "uart.h"

#define UART_TIMEOUT 100000u

static bool UART_WaitFlag(USART_TypeDef *uart, uint32_t flag)
{
    uint32_t timeout = UART_TIMEOUT;

    while (timeout-- > 0u)
    {
        if ((uart->SR & flag) != 0u)
            return true;
    }
    return false;
}

// Works out the bus clock the UART runs from (USART1 on APB2, USART2 on APB1).
static uint32_t UART_GetPclk(USART_TypeDef *uart)
{
    static const uint8_t apb_divisors[8] = {1, 1, 1, 1, 2, 4, 8, 16};
    uint32_t ppre;

    SystemCoreClockUpdate();

    if (uart == USART1)
        ppre = (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
    else
        ppre = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;

    return SystemCoreClock / apb_divisors[ppre];
}

bool UART_Init(USART_TypeDef *uart, uint32_t baud)
{
    if (baud == 0u)
        return false;

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    if (uart == USART1)
    {
        RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
        (void)RCC->APB2ENR;

        // PA9 (TX), PA10 (RX): alternate function 7, push-pull, pull-up on RX.
        GPIOA->MODER &= ~0x003C0000;
        GPIOA->MODER |=  0x00280000;
        GPIOA->OTYPER &= ~0x00000600;
        GPIOA->OSPEEDR |= 0x003C0000;
        GPIOA->PUPDR &= ~0x003C0000;
        GPIOA->PUPDR |=  0x00100000;
        GPIOA->AFR[1] &= ~0x00000FF0;
        GPIOA->AFR[1] |=  0x00000770;

        RCC->APB2RSTR |= RCC_APB2RSTR_USART1RST;
        RCC->APB2RSTR &= ~RCC_APB2RSTR_USART1RST;
    }
    else if (uart == USART2)
    {
        RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
        (void)RCC->APB1ENR;

        // PA2 (TX), PA3 (RX): alternate function 7, push-pull, pull-up on RX.
        GPIOA->MODER &= ~0x000000F0;
        GPIOA->MODER |=  0x000000A0;
        GPIOA->OTYPER &= ~0x0000000C;
        GPIOA->OSPEEDR |= 0x000000F0;
        GPIOA->PUPDR &= ~0x000000F0;
        GPIOA->PUPDR |=  0x00000040;
        GPIOA->AFR[0] &= ~0x0000FF00;
        GPIOA->AFR[0] |=  0x00007700;

        RCC->APB1RSTR |= RCC_APB1RSTR_USART2RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_USART2RST;
    }
    else
    {
        return false;
    }

    // With 16x oversampling, BRR = PCLK / baud (rounded).
    uint32_t pclk = UART_GetPclk(uart);

    uart->CR1 = 0;                                  // Disable during setup
    uart->CR2 = 0;                                  // 1 stop bit
    uart->CR3 = 0;                                  // No flow control
    uart->BRR = (pclk + baud / 2u) / baud;
    uart->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;   // 8N1, TX + RX on
    return true;
}

bool UART_Write(USART_TypeDef *uart, const uint8_t *data, uint16_t length)
{
    if (data == 0)
        return false;

    for (uint16_t i = 0u; i < length; ++i)
    {
        if (!UART_WaitFlag(uart, USART_SR_TXE))
            return false;
        uart->DR = data[i];
    }

    // Wait for the last byte to fully leave the shift register.
    return UART_WaitFlag(uart, USART_SR_TC);
}

bool UART_WriteString(USART_TypeDef *uart, const char *str)
{
    if (str == 0)
        return false;

    uint16_t length = 0u;
    while (str[length] != '\0')
        length++;

    return UART_Write(uart, (const uint8_t *)str, length);
}

bool UART_ReadByte(USART_TypeDef *uart, uint8_t *byte)
{
    uint32_t status = uart->SR;

    // Reading SR then DR clears overrun / noise / framing errors.
    if ((status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE)) != 0u)
    {
        (void)uart->DR;
        return false;
    }

    if ((status & USART_SR_RXNE) == 0u)
        return false;

    *byte = (uint8_t)uart->DR;
    return true;
}