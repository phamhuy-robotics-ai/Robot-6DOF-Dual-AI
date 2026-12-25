/**
 * @file    ps2_driver.c
 * @brief   Cai dat giao tiep SPI mem (PB12..PB15) doc tay cam PS2 Analog va Digital fallback.
 */
#include "ps2_driver.h"
#include <string.h>

#define PS2_HALF_CLOCK_US  16U   /* ~31 kHz on dinh voi receiver khong day va dien tro 1k tren DAT */
#define PS2_BYTE_GAP_US    35U
#define PS2_ATT_LEAD_US    40U

static uint8_t s_last_raw[9] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x80, 0x80, 0x80};

static uint8_t ps2_transfer_byte(uint8_t tx_val)
{
    uint8_t bit;
    uint8_t rx_val = 0U;

    for (bit = 0U; bit < 8U; ++bit) {
        HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_CLK_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_CMD_PIN,
                          (tx_val & (1U << bit)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        BSP_DelayUs(PS2_HALF_CLOCK_US);

        if (HAL_GPIO_ReadPin(BSP_PS2_PORT, BSP_PS2_DAT_PIN) == GPIO_PIN_SET) {
            rx_val |= (uint8_t)(1U << bit);
        }

        HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_CLK_PIN, GPIO_PIN_SET);
        BSP_DelayUs(PS2_HALF_CLOCK_US);
    }

    HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_CMD_PIN, GPIO_PIN_SET);
    BSP_DelayUs(PS2_BYTE_GAP_US);
    return rx_val;
}

static void ps2_send_cmd(const uint8_t *cmd, uint8_t length)
{
    uint8_t i;
    HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_ATT_PIN, GPIO_PIN_RESET);
    BSP_DelayUs(PS2_ATT_LEAD_US);
    for (i = 0U; i < length; ++i) {
        (void)ps2_transfer_byte(cmd[i]);
    }
    HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_ATT_PIN, GPIO_PIN_SET);
    HAL_Delay(12U);
}

static uint8_t ps2_frame_is_sane(const uint8_t *f)
{
    /* Loai bo goi loi khi receiver ngu (tat ca 16 nut = 0 hoac 4 truc ke 0x00 / 0xFF) */
    if (f[3] == 0x00U && f[4] == 0x00U) return 0U;
    if ((uint8_t)(f[5] | f[6] | f[7] | f[8]) == 0x00U) return 0U;
    if ((uint8_t)(f[5] & f[6] & f[7] & f[8]) == 0xFFU) return 0U;
    return 1U;
}

uint8_t PS2_Poll(uint8_t *frame)
{
    uint8_t i;
    uint8_t length;

    memset(frame, 0xFF, 21U);
    HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_ATT_PIN, GPIO_PIN_RESET);
    BSP_DelayUs(PS2_ATT_LEAD_US);

    frame[0] = ps2_transfer_byte(0x01U);
    frame[1] = ps2_transfer_byte(0x42U);
    frame[2] = ps2_transfer_byte(0x00U);

    length = (uint8_t)(3U + 2U * (frame[1] & 0x0FU));
    if (length > 21U) length = 21U;
    if (length < 5U)  length = 5U;

    for (i = 3U; i < length; ++i) {
        frame[i] = ps2_transfer_byte(0x00U);
    }
    HAL_GPIO_WritePin(BSP_PS2_PORT, BSP_PS2_ATT_PIN, GPIO_PIN_SET);
    memcpy(s_last_raw, frame, 9U);

    if (frame[2] != 0x5AU) {
        return PS2_POLL_NONE;
    }
    if (frame[1] == 0x41U) {
        if (frame[3] == 0x00U && frame[4] == 0x00U) {
            return PS2_POLL_NONE;
        }
        return PS2_POLL_DIGITAL;
    }
    if ((frame[1] == 0x73U || frame[1] == 0x79U) && ps2_frame_is_sane(frame)) {
        return PS2_POLL_ANALOG;
    }
    return PS2_POLL_NONE;
}

void PS2_Configure(void)
{
    static const uint8_t enter_cfg[5] = {0x01U, 0x43U, 0x00U, 0x01U, 0x00U};
    static const uint8_t set_analog[9] = {0x01U, 0x44U, 0x00U, 0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U};
    static const uint8_t exit_cfg[9]  = {0x01U, 0x43U, 0x00U, 0x00U, 0x5AU, 0x5AU, 0x5AU, 0x5AU, 0x5AU};
    uint8_t dummy[21];

    (void)PS2_Poll(dummy);
    HAL_Delay(12U);
    ps2_send_cmd(enter_cfg, 5U);
    ps2_send_cmd(set_analog, 9U);
    ps2_send_cmd(exit_cfg, 9U);
}

int16_t PS2_AxisToStepDeg(uint8_t raw, int16_t center, int16_t max_step)
{
    int32_t val = (int32_t)raw - (int32_t)center;
    int32_t mag = (val < 0) ? -val : val;
    int32_t span = 127 - PS2_AXIS_DEADBAND;
    int32_t step;

    if (mag <= PS2_AXIS_DEADBAND) {
        return 0;
    }
    if (mag > 127) {
        mag = 127;
    }
    step = ((mag - PS2_AXIS_DEADBAND) * max_step + (span - 1)) / span;
    if (step == 0) {
        step = 1;
    }
    return (int16_t)((val < 0) ? -step : step);
}

const uint8_t *PS2_GetLastRaw(void)
{
    return s_last_raw;
}
