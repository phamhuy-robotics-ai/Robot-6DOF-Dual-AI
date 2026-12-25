/**
 * @file    uart_link.c
 * @brief   Cai dat trinh phuc vu ngat USART2_IRQHandler va bo dem vong (Ring Buffer).
 */
#include "uart_link.h"

static volatile uint8_t  s_rx_ring[UART_LINK_RX_SIZE];
static volatile uint16_t s_rx_head  = 0U;
static volatile uint16_t s_rx_tail  = 0U;
static volatile uint8_t  s_rx_error = 0U;

void UARTLink_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_AFIO_REMAP_USART2_DISABLE();

    /* PA2: USART2_TX (Alternate Function Push-Pull) */
    gpio.Pin   = GPIO_PIN_2;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* PA3: USART2_RX (Input Pull-Up) */
    gpio.Pin   = GPIO_PIN_3;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;
    USART2->BRR = (HAL_RCC_GetPCLK1Freq() + UART_LINK_BAUD / 2U) / UART_LINK_BAUD;
    (void)USART2->SR;
    (void)USART2->DR;

    HAL_NVIC_SetPriority(USART2_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
}

void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    uint8_t byte;
    uint16_t next;

    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) == 0U) {
        return;
    }

    byte = (uint8_t)USART2->DR;
    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        s_rx_error = 1U;
        return;
    }

    next = (uint16_t)((s_rx_head + 1U) & (UART_LINK_RX_SIZE - 1U));
    if (next == s_rx_tail) {
        s_rx_error = 1U;
        return;
    }

    s_rx_ring[s_rx_head] = byte;
    s_rx_head = next;
}

void UARTLink_Send(const char *str)
{
    uint32_t start = HAL_GetTick();
    while (*str != '\0') {
        while ((USART2->SR & USART_SR_TXE) == 0U) {
            if ((uint32_t)(HAL_GetTick() - start) > 30U) {
                return;
            }
        }
        USART2->DR = (uint8_t)*str++;
    }
}

void UARTLink_Service(UARTLink_LineCallback_t on_line)
{
    static char    line_buf[UART_LINK_LINE_SIZE];
    static uint16_t used    = 0U;
    static uint8_t  discard = 0U;
    uint16_t budget = 128U;
    uint8_t ch;

    if (s_rx_error) {
        __disable_irq();
        s_rx_tail  = s_rx_head;
        s_rx_error = 0U;
        __enable_irq();
        used    = 0U;
        discard = 1U;
    }

    while (s_rx_tail != s_rx_head && budget-- > 0U) {
        ch = s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) & (UART_LINK_RX_SIZE - 1U));

        if (ch == '\n') {
            if (!discard && used > 0U && on_line != NULL) {
                line_buf[used] = '\0';
                on_line(line_buf);
            }
            used    = 0U;
            discard = 0U;
        } else if (ch == '\r') {
            /* Bo qua ky tu CR */
        } else if (ch < 32U || ch > 126U || used >= (UART_LINK_LINE_SIZE - 1U)) {
            discard = 1U;
            used    = 0U;
        } else if (!discard) {
            line_buf[used++] = (char)ch;
        }
    }
}
