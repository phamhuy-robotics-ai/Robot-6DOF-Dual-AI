/**
 * @file    pca9685_driver.c
 * @brief   Cai dat driver PCA9685 qua I2C1 kem co che chong treo bus va chong sut ap Brownout.
 */
#include "pca9685_driver.h"

#define PCA_REG_MODE1       0x00U
#define PCA_REG_MODE2       0x01U
#define PCA_REG_LED0_ON_L   0x06U
#define PCA_REG_ALL_ON_L    0xFAU
#define PCA_REG_PRESCALE    0xFEU

static I2C_HandleTypeDef *s_hi2c = NULL;
static uint8_t s_pca_ready = 0U;

void PCA9685_I2CBusRecover(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t pulse;

    if (s_hi2c == NULL) {
        return;
    }

    HAL_I2C_DeInit(s_hi2c);
    __HAL_RCC_I2C1_FORCE_RESET();
    BSP_DelayUs(20U);
    __HAL_RCC_I2C1_RELEASE_RESET();

    /* Phat 9 xung clock tren SCL (PB6) de nha thiet bi slave dang keo thap SDA (PB7) */
    gpio.Pin   = GPIO_PIN_6;
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin   = GPIO_PIN_7;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    for (pulse = 0U; pulse < 9U; ++pulse) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        BSP_DelayUs(10U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        BSP_DelayUs(10U);
    }

    HAL_I2C_Init(s_hi2c);
}

static uint8_t pca_write_bytes(uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t attempt;
    if (s_hi2c == NULL) {
        return 0U;
    }

    for (attempt = 0U; attempt < 3U; ++attempt) {
        if (HAL_I2C_Mem_Write(s_hi2c, PCA9685_I2C_ADDR, reg,
                              I2C_MEMADD_SIZE_8BIT, data, length, 15U) == HAL_OK) {
            s_pca_ready = 1U;
            return 1U;
        }
        PCA9685_I2CBusRecover();
        HAL_Delay(1U);
    }

    s_pca_ready = 0U;
    return 0U;
}

static uint8_t pca_write_reg(uint8_t reg, uint8_t val)
{
    return pca_write_bytes(reg, &val, 1U);
}

uint8_t PCA9685_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t ch;
    uint8_t full_off[4] = {0U, 0U, 0U, 0x10U};

    if (hi2c != NULL) {
        s_hi2c = hi2c;
    }
    if (s_hi2c == NULL) {
        return 0U;
    }

    /* Khoa ngo ra PWM (OE = HIGH) trong luc cau hinh de chong giat servo luc cap dien */
    HAL_GPIO_WritePin(BSP_PCA_OE_PORT, BSP_PCA_OE_PIN, GPIO_PIN_SET);

    if (HAL_I2C_IsDeviceReady(s_hi2c, PCA9685_I2C_ADDR, 3U, 20U) != HAL_OK) {
        s_pca_ready = 0U;
        return 0U;
    }

    /* Bat SLEEP (bit 4) + Auto-Increment (bit 5) moi duoc phep ghi thanh ghi PRESCALE */
    if (!pca_write_reg(PCA_REG_MODE1, 0x30U)) return 0U;
    if (!pca_write_reg(PCA_REG_PRESCALE, PCA9685_PRESCALE_50HZ)) return 0U;
    if (!pca_write_reg(PCA_REG_MODE2, 0x04U)) return 0U; /* Ngo ra Totem-pole */

    if (!pca_write_reg(PCA_REG_ALL_ON_L, 0U) ||
        !pca_write_reg((uint8_t)(PCA_REG_ALL_ON_L + 1U), 0U) ||
        !pca_write_reg((uint8_t)(PCA_REG_ALL_ON_L + 2U), 0U) ||
        !pca_write_reg((uint8_t)(PCA_REG_ALL_ON_L + 3U), 0U)) {
        return 0U;
    }

    /* Tat toan bo 16 kenh truoc khi danh thuc bo dao dong */
    for (ch = 0U; ch < PCA9685_OUTPUT_COUNT; ++ch) {
        if (!pca_write_bytes((uint8_t)(PCA_REG_LED0_ON_L + 4U * ch), full_off, 4U)) {
            return 0U;
        }
    }

    /* Danh thuc PCA9685 (SLEEP = 0, AI = 1) va gui bit RESTART (0xA0) */
    if (!pca_write_reg(PCA_REG_MODE1, 0x20U)) return 0U;
    HAL_Delay(2U);
    if (!pca_write_reg(PCA_REG_MODE1, 0xA0U)) return 0U;

    /* Cho phep ngo ra PWM (OE = LOW), tat ca kenh dang o trang thai FULL_OFF an toan */
    HAL_GPIO_WritePin(BSP_PCA_OE_PORT, BSP_PCA_OE_PIN, GPIO_PIN_RESET);
    s_pca_ready = 1U;
    return 1U;
}

uint8_t PCA9685_WriteChannelAngle(uint8_t channel, int16_t angle_deg)
{
    uint32_t pulse_us;
    uint16_t ticks;
    uint8_t buf[4];

    if (channel >= PCA9685_OUTPUT_COUNT) {
        return 0U;
    }

    if (angle_deg < 0) {
        /* Tat xung (FULL_OFF) -> servo tha luc */
        buf[0] = 0U;
        buf[1] = 0U;
        buf[2] = 0U;
        buf[3] = 0x10U;
    } else {
        if (angle_deg > 180) {
            angle_deg = 180;
        }
        /* Quy doi goc [0..180] do -> do rong xung [500..2500] us -> ticks 12-bit tai 50 Hz */
        pulse_us = 500U + ((uint32_t)angle_deg * 2000U) / 180U;
        ticks = (uint16_t)((pulse_us * 25U + 61U) / 122U);

        buf[0] = 0U;
        buf[1] = 0U;
        buf[2] = (uint8_t)(ticks & 0xFFU);
        buf[3] = (uint8_t)((ticks >> 8) & 0x0FU);
    }

    return pca_write_bytes((uint8_t)(PCA_REG_LED0_ON_L + 4U * channel), buf, 4U);
}

uint8_t PCA9685_CheckAndRecover(const int16_t *saved_angles, const uint8_t *channels, uint8_t count)
{
    uint8_t mode1 = 0U;
    uint8_t i;

    if (s_hi2c == NULL) {
        return 0U;
    }

    /* Kiem tra thanh ghi MODE1: binh thuong SLEEP (bit 4) = 0 va Auto-Increment (bit 5) = 1 */
    if (HAL_I2C_Mem_Read(s_hi2c, PCA9685_I2C_ADDR, PCA_REG_MODE1,
                         I2C_MEMADD_SIZE_8BIT, &mode1, 1U, 10U) == HAL_OK) {
        if ((mode1 & 0x30U) == 0x20U) {
            s_pca_ready = 1U;
            return 1U;
        }
    }

    /* Phat hien PCA9685 vua bi sut ap reset ve SLEEP -> tu phuc hoi bus & nap lai goc dang giu */
    PCA9685_I2CBusRecover();
    if (!PCA9685_Init(s_hi2c)) {
        return 0U;
    }

    if (saved_angles != NULL && channels != NULL) {
        for (i = 0U; i < count; ++i) {
            if (saved_angles[i] >= 0) {
                (void)PCA9685_WriteChannelAngle(channels[i], saved_angles[i]);
            }
        }
    }
    return 1U;
}

uint8_t PCA9685_IsReady(void)
{
    return s_pca_ready;
}
