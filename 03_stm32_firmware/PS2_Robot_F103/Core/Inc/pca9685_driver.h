/**
 * @file    pca9685_driver.h
 * @brief   Thu vien dieu khien mach PWM 16 kenh 12-bit PCA9685 qua I2C1 (50 Hz).
 *          Ho tro tu dong giai phong bus I2C (9 xung SCL) va tu hoi phuc sau sut ap (Brownout).
 */
#ifndef PCA9685_DRIVER_H
#define PCA9685_DRIVER_H

#include "bsp_board.h"

#define PCA9685_I2C_ADDR        (0x40U << 1)
#define PCA9685_OUTPUT_COUNT    16U
#define PCA9685_PRESCALE_50HZ   121U        /* round(25MHz / (4096 * 50Hz)) - 1 = 121 */

/* Khoi tao PCA9685 o 50 Hz, tat toan bo 16 kenh (FULL_OFF) truoc khi bat chan OE */
uint8_t PCA9685_Init(I2C_HandleTypeDef *hi2c);

/* Giai phong bus I2C1 bi treo bang 9 xung SCL tren PB6 va reset phan cung I2C1 */
void PCA9685_I2CBusRecover(void);

/* Xuat xung PWM theo goc [0..180] do (500..2500 us); angle_deg < 0 se tat kenh (FULL_OFF) */
uint8_t PCA9685_WriteChannelAngle(uint8_t channel, int16_t angle_deg);

/* Kiem tra thanh ghi MODE1; neu PCA9685 vua bi sut ap reset -> tu khoi tao & nap lai goc 6 khop */
uint8_t PCA9685_CheckAndRecover(const int16_t *saved_angles, const uint8_t *channels, uint8_t count);

/* Tra ve 1 neu PCA9685 dang hoat dong binh thuong, 0 neu dang loi I2C */
uint8_t PCA9685_IsReady(void);

#endif /* PCA9685_DRIVER_H */
