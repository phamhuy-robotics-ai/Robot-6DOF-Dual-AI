/**
 * @file    main.c
 * @brief   Chuong trinh chinh cho STM32F103C8T6 — Canh tay Robot 6-DOF Dual-AI (Rev P2.1).
 *
 * Kien truc firmware phan lop gom 5 thu vien tach biet:
 *  - bsp_board         : So do chan phan cung, bo dem tre DWT (us), LED trang thai PC13
 *  - pca9685_driver    : Driver PWM 12-bit 50 Hz qua I2C1 + tu hoi phuc bus & Brownout
 *  - ps2_driver        : Driver tay cam PS2 qua SPI mem (Sony Mode 3)
 *  - uart_link         : Giao tiep UART2 (115200 8N1) dung ngat RX + Ring Buffer 256B
 *  - robot_controller  : Noi suy chuyen dong 50 Hz, Soft-Start, LIMIT, Watchdog & lenh ASCII
 */
#include "main.h"
#include "bsp_board.h"
#include "uart_link.h"
#include "robot_controller.h"

I2C_HandleTypeDef hi2c1;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);

int main(void)
{
    uint32_t next_tick;

    /* 1. Khoi tao he thong HAL, xung clock 64 MHz (HSI+PLL) va ngoai vi */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();

    /* 2. Khoi tao cac thu vien tang thap & bo dieu khien Robot 6-DOF */
    BSP_DelayInit();
    UARTLink_Init();
    Robot_Init(&hi2c1);

    next_tick = HAL_GetTick();

    /* 3. Vong lap thoi gian thuc: xu ly UART/Watchdog lien tuc + dieu khien 50 Hz (20 ms) */
    while (1) {
        Robot_BackgroundTasks();

        if ((uint32_t)(HAL_GetTick() - next_tick) >= ROBOT_CONTROL_PERIOD_MS) {
            next_tick = HAL_GetTick();
            Robot_Tick50Hz();
        }
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clock = {0};

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL          = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clock.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                           RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clock.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider = RCC_HCLK_DIV2;
    clock.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 100000U;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0U;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOB,
                      BSP_PCA_OE_PIN | BSP_PS2_ATT_PIN | BSP_PS2_CLK_PIN | BSP_PS2_CMD_PIN,
                      GPIO_PIN_SET);
    HAL_GPIO_WritePin(BSP_LED_PORT, BSP_LED_PIN, GPIO_PIN_SET);

    gpio.Pin   = BSP_PCA_OE_PIN | BSP_PS2_ATT_PIN | BSP_PS2_CLK_PIN | BSP_PS2_CMD_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB14 (PS2 DAT): bat Pull-Up trong de chong nhieu 0x00 khi tay cam ngu hoac chua cam */
    gpio.Pin   = BSP_PS2_DAT_PIN;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin   = BSP_LED_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BSP_LED_PORT, &gpio);
}

void Error_Handler(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(BSP_PCA_OE_PORT, BSP_PCA_OE_PIN, GPIO_PIN_SET);
    while (1) {
        HAL_GPIO_TogglePin(BSP_LED_PORT, BSP_LED_PIN);
        HAL_Delay(50U);
    }
}
