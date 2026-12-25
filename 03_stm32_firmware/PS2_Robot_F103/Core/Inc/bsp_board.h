/**
 * @file    bsp_board.h
 * @brief   Board Support Package (BSP) cho bo mach Carrier Robot 6-DOF Rev P2.1 (STM32F103C8T6).
 *          Dinh nghia so do chan phan cung, bo dem tre vi giay (DWT) va LED trang thai PC13.
 */
#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* ---- Cau hinh tong quan Robot 6-DOF ---- */
#define ROBOT_SERVO_COUNT        6U
#define ROBOT_CONTROL_PERIOD_MS  20U       /* Tan so vong lap dieu khien 50 Hz */

/* ---- So do chan phan cung tren STM32F103C8T6 (Blue Pill) ---- */
#define BSP_PCA_OE_PORT          GPIOB
#define BSP_PCA_OE_PIN           GPIO_PIN_0    /* Active LOW: cho phep xung PWM PCA9685 */

#define BSP_PS2_PORT             GPIOB
#define BSP_PS2_ATT_PIN          GPIO_PIN_12
#define BSP_PS2_CLK_PIN          GPIO_PIN_13
#define BSP_PS2_DAT_PIN          GPIO_PIN_14
#define BSP_PS2_CMD_PIN          GPIO_PIN_15

#define BSP_LED_PORT             GPIOC
#define BSP_LED_PIN              GPIO_PIN_13   /* Active LOW: LED bao trang thai */

/* ---- Ham tien ich phan cung ---- */
void BSP_DelayInit(void);
void BSP_DelayUs(uint32_t us);
void BSP_UpdateStatusLED(uint8_t pca_ok, uint8_t ps2_ok, uint8_t ps2_armed, uint32_t activity_until_ms);

#endif /* BSP_BOARD_H */
