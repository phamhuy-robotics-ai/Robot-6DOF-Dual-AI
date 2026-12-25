/**
 * @file    bsp_board.c
 * @brief   Cai dat bo tao tre chinh xac theo xung clock CPU (DWT) va LED trang thai PC13.
 */
#include "bsp_board.h"

void BSP_DelayInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void BSP_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000U);
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
        /* Cho du so chu ky CPU */
    }
}

void BSP_UpdateStatusLED(uint8_t pca_ok, uint8_t ps2_ok, uint8_t ps2_armed, uint32_t activity_until_ms)
{
    /* Ma nhay LED PC13 (active LOW):
     *  - Nhay rat nhanh (80 ms)    : PCA9685 loi I2C / mat nguon logic
     *  - Chop ngan 1 lan / 1 giay  : Chua thay tay cam PS2
     *  - Nhay deu 0.5 s            : PS2 da ket noi, chua bam START de ARM
     *  - Sang dung                 : Da ARM (PS2) hoac dang nhan lenh UART tu Pi 5
     */
    uint32_t now = HAL_GetTick();
    GPIO_PinState led_on  = GPIO_PIN_RESET;
    GPIO_PinState led_off = GPIO_PIN_SET;

    if (!pca_ok) {
        HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, ((now / 80U) & 1U) ? led_off : led_on);
    } else if ((int32_t)(activity_until_ms - now) > 0 || ps2_armed) {
        HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, led_on);
    } else if (!ps2_ok) {
        HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, ((now % 1000U) < 90U) ? led_on : led_off);
    } else {
        HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, ((now / 500U) & 1U) ? led_off : led_on);
    }
}
