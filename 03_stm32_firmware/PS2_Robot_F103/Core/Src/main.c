/* STM32F103C8T6 + PCA9685 — Unified PS2 + UART2 (Laptop / Pi 5 AI) 6-Servo Controller
 *
 * Hardware pinout:
 * - I2C1 (PCA9685): PB6 = SCL, PB7 = SDA, PB0 = OE (active LOW), addr = 0x40
 * - Servo channels: 1->CH0(Base), 2->CH1(Shoulder), 3->CH2(Elbow),
 *                   4->CH5(WristPitch), 5->CH10(WristRoll), 6->CH15(Gripper)
 * - PS2 Receiver:   PB12 = ATT, PB13 = CLK, PB14 = DAT (floating), PB15 = CMD
 * - UART2 (Pi5/PC): PA2 = TX, PA3 = RX, 115200 8N1, common GND
 * - Status LED:     PC13 (active LOW)
 *
 * Controls (ALL work seamlessly together — UART works even if PS2 is OFF):
 * 1) PS2 Controller:
 *    - START: soft-arm all 6 joints (staggered 80ms/joint to prevent brownout spike)
 *    - SELECT: emergency OFF (releases all 6 servos)
 *    - Sticks / Buttons (once armed):
 *        LX = Joint 1 (Base), LY = Joint 2 (Shoulder), RY = Joint 3 (Elbow),
 *        RX = Joint 4 (Wrist Pitch), LEFT/RIGHT = Joint 5 (Roll), R1/R2 = Joint 6 (Gripper)
 * 2) UART2 Plain-ASCII Commands ('\n' terminated):
 *    - "<1..6> <0..180>"                  -> smoothly move joint 1..6 to angle
 *    - "REL <1..6> <-90..90>"             -> relative delta on joint 1..6 (syncs with PS2!)
 *    - "ALL <a1> <a2> <a3> <a4> <a5> <a6>"-> smoothly move all 6 joints (staggered soft-arm)
 *    - "SPEED <1..180>"                   -> max deg per 20ms step (default 4 -> smooth 200 deg/s)
 *    - "STOP"                             -> immediate freeze at current angles (safe voice E-stop)
 *    - "HOME"                             -> soft-move all 6 joints to 90 deg
 *    - "OFF"                              -> disable PWM on all 6 joints (releases torque)
 *    - "PING" / "STATUS"                  -> returns "OK PONG" / angles + moving + ps2/pca state
 */
#include "main.h"
#include <ctype.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SERVO_COUNT        6U
#define PCA_OUTPUT_COUNT   16U
#define PCA_ADDRESS        (0x40U << 1)
#define PCA_PRESCALE       121U        /* 50 Hz */
#define CONTROL_PERIOD_MS  20U
#define PS2_HALF_CLOCK_US  16U         /* ~31 kHz rock-solid for wireless PS2 + 1k series DAT */
#define PS2_BYTE_GAP_US    35U
#define PS2_ATT_LEAD_US    40U
#define PS2_LOST_DISARM_MS 2500U       /* Disarm PS2 cleanly if wireless drops > 2.5s */
#define AXIS_DEADBAND      26
#define LINK_BAUD          115200U
#define LINK_RX_SIZE       256U
#define LINK_LINE_SIZE     96U

#define PS2_ATT            GPIO_PIN_12
#define PS2_CLK            GPIO_PIN_13
#define PS2_DAT            GPIO_PIN_14
#define PS2_CMD            GPIO_PIN_15
#define PCA_OE             GPIO_PIN_0
#define LED_PIN            GPIO_PIN_13

#define BTN_SELECT         0x0001U
#define BTN_START          0x0008U
#define BTN_UP             0x0010U
#define BTN_RIGHT          0x0020U
#define BTN_DOWN           0x0040U
#define BTN_LEFT           0x0080U
#define BTN_L2             0x0100U
#define BTN_R2             0x0200U
#define BTN_L1             0x0400U
#define BTN_R1             0x0800U
#define BTN_TRIANGLE       0x1000U
#define BTN_CIRCLE         0x2000U
#define BTN_CROSS          0x4000U
#define BTN_SQUARE         0x8000U

static const uint8_t servo_channel[SERVO_COUNT] = {0U, 1U, 2U, 5U, 10U, 15U};
static const int8_t ps2_dir[SERVO_COUNT]        = {1, 1, 1, 1, 1, 1};
static const int16_t ps2_max_step[SERVO_COUNT]  = {5, 4, 4, 5, 5, 5}; /* gentle safe deg / 20ms */

/* Per-joint angle limits [min..max] in degrees (default full 0..180 for calibration; tighten via LIMIT cmd) */
static int16_t joint_min[SERVO_COUNT]           = {0, 0, 0, 0, 0, 0};
static int16_t joint_max[SERVO_COUNT]           = {180, 180, 180, 180, 180, 180};

I2C_HandleTypeDef hi2c1;

/* -1 means channel is OFF (FULL_OFF on PCA9685) */
static int16_t cur_angle[SERVO_COUNT]  = {-1, -1, -1, -1, -1, -1};
static int16_t goal_angle[SERVO_COUNT] = {-1, -1, -1, -1, -1, -1};
static int16_t uart_step_deg           = 3; /* safe smooth 3 deg/20ms (150 deg/s); use SPEED 1..20 */

static uint8_t pca_ok           = 0U;
static uint8_t ps2_ok           = 0U;
static uint8_t ps2_armed        = 0U;
static uint8_t have_prev_btn    = 0U;
static uint16_t prev_buttons    = 0U;
static uint8_t ps2_good_streak  = 0U;
static uint32_t ps2_last_ok_ms  = 0U;
static uint8_t ps2_last_raw[9]  = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x80, 0x80, 0x80, 0x80};
static int16_t ps2_center[4]    = {128, 128, 128, 128}; /* RX, RY, LX, LY auto-calibrated on START */
static uint8_t ps2_axis_ok[4]   = {1U, 1U, 1U, 1U};     /* 0 = axis glitched at START -> ignored (never blocks arming) */
static uint8_t ps2_digital      = 0U;                    /* 1 = receiver stuck in Digital (0x41): buttons-only fallback */
static uint32_t activity_until  = 0U;
static uint32_t last_cmd_tick   = 0U;
static uint32_t idle_off_ms     = 180000U; /* Auto-OFF after 180s idle to keep firm torque during demos (0 = disabled) */

static volatile uint8_t link_rx[LINK_RX_SIZE];
static volatile uint16_t link_head = 0U, link_tail = 0U;
static volatile uint8_t link_rx_error = 0U;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
void Error_Handler(void);

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000U);
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) { }
}

/* ---------- PCA9685 over I2C1 (PB6/PB7) with Brownout & I2C BUSY Auto-Recovery ---------- */
static void i2c1_bus_recover(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t k;

    HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_I2C1_FORCE_RESET();
    delay_us(20U);
    __HAL_RCC_I2C1_RELEASE_RESET();

    /* Pulse SCL (PB6) 9 times to release any slave holding SDA (PB7) low after an EMI/brownout glitch */
    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);

    for (k = 0U; k < 9U; ++k) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        delay_us(10U);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        delay_us(10U);
    }
    HAL_I2C_Init(&hi2c1);
}

static uint8_t pca_write(uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t attempt;
    for (attempt = 0U; attempt < 3U; ++attempt) {
        if (HAL_I2C_Mem_Write(&hi2c1, PCA_ADDRESS, reg,
                              I2C_MEMADD_SIZE_8BIT, data, length, 15U) == HAL_OK) {
            pca_ok = 1U;
            return 1U;
        }
        i2c1_bus_recover();
        HAL_Delay(1U);
    }
    pca_ok = 0U;
    return 0U;
}

static uint8_t pca_reg(uint8_t reg, uint8_t val)
{
    return pca_write(reg, &val, 1U);
}

static uint8_t pca_init(void)
{
    uint8_t ch;
    uint8_t off[4] = {0U, 0U, 0U, 0x10U};

    HAL_GPIO_WritePin(GPIOB, PCA_OE, GPIO_PIN_SET);
    if (HAL_I2C_IsDeviceReady(&hi2c1, PCA_ADDRESS, 3U, 20U) != HAL_OK) {
        pca_ok = 0U;
        return 0U;
    }
    if (!pca_reg(0x00U, 0x30U)) return 0U;        /* Sleep + AI */
    if (!pca_reg(0xFEU, PCA_PRESCALE)) return 0U; /* 50 Hz */
    if (!pca_reg(0x01U, 0x04U)) return 0U;        /* Totem-pole */
    if (!pca_reg(0xFAU, 0U) || !pca_reg(0xFBU, 0U) ||
        !pca_reg(0xFCU, 0U) || !pca_reg(0xFDU, 0U)) return 0U;
    for (ch = 0U; ch < PCA_OUTPUT_COUNT; ++ch) {
        if (!pca_write((uint8_t)(0x06U + 4U * ch), off, 4U)) return 0U;
    }
    if (!pca_reg(0x00U, 0x20U)) return 0U;
    HAL_Delay(2U);
    if (!pca_reg(0x00U, 0xA0U)) return 0U;

    HAL_GPIO_WritePin(GPIOB, PCA_OE, GPIO_PIN_RESET); /* Outputs enabled, all channels FULL_OFF */
    pca_ok = 1U;
    return 1U;
}

static int16_t clamp_joint(uint8_t idx, int16_t angle)
{
    if (idx >= SERVO_COUNT) return 90;
    if (angle < joint_min[idx]) return joint_min[idx];
    if (angle > joint_max[idx]) return joint_max[idx];
    return angle;
}

static uint8_t any_servo_active(void)
{
    uint8_t i;
    for (i = 0U; i < SERVO_COUNT; ++i) {
        if (cur_angle[i] >= 0 || goal_angle[i] >= 0) return 1U;
    }
    return 0U;
}

static uint8_t pca_write_angle(uint8_t idx, int16_t angle)
{
    uint32_t pulse_us;
    uint16_t ticks;
    uint8_t buf[4];

    if (idx >= SERVO_COUNT) return 0U;
    if (angle < 0) {
        buf[0] = 0U; buf[1] = 0U; buf[2] = 0U; buf[3] = 0x10U;
    } else {
        angle = clamp_joint(idx, angle);
        pulse_us = 500U + ((uint32_t)angle * 2000U) / 180U;
        ticks = (uint16_t)((pulse_us * 25U + 61U) / 122U);
        buf[0] = 0U;
        buf[1] = 0U;
        buf[2] = (uint8_t)(ticks & 0xFFU);
        buf[3] = (uint8_t)((ticks >> 8) & 0x0FU);
    }
    if (pca_write((uint8_t)(0x06U + 4U * servo_channel[idx]), buf, 4U)) {
        cur_angle[idx] = angle;
        return 1U;
    }
    return 0U;
}

/* Detect silent PCA9685 power brownout (MODE1 resets to SLEEP=0x11 / 200Hz!) and auto-restore all 6 servos */
static uint8_t pca_check_and_recover(void)
{
    uint8_t mode1 = 0U;
    uint8_t i;
    int16_t saved[SERVO_COUNT];

    if (HAL_I2C_Mem_Read(&hi2c1, PCA_ADDRESS, 0x00U,
                         I2C_MEMADD_SIZE_8BIT, &mode1, 1U, 10U) == HAL_OK) {
        /* Healthy active PCA9685 has SLEEP (bit 4) == 0 and Auto-Increment (bit 5) == 1 */
        if ((mode1 & 0x30U) == 0x20U) {
            pca_ok = 1U;
            return 1U;
        }
    }

    for (i = 0U; i < SERVO_COUNT; ++i) saved[i] = cur_angle[i];
    i2c1_bus_recover();
    if (!pca_init()) {
        return 0U;
    }
    /* Re-apply last active servo angles immediately so the arm recovers torque instead of flopping dead */
    for (i = 0U; i < SERVO_COUNT; ++i) {
        if (saved[i] >= 0) {
            (void)pca_write_angle(i, saved[i]);
        }
    }
    return 1U;
}

static void all_servos_off(void)
{
    uint8_t i;
    ps2_armed = 0U;
    for (i = 0U; i < SERVO_COUNT; ++i) {
        goal_angle[i] = -1;
        (void)pca_write_angle(i, -1);
    }
}

static void soft_arm_home(uint8_t arm_ps2)
{
    /* Enable any OFF joints one by one (staggered) to prevent 6-servo surge brownout. */
    uint8_t i;
    for (i = 0U; i < SERVO_COUNT; ++i) {
        if (cur_angle[i] < 0) {
            int16_t safe_home = clamp_joint(i, 90);
            goal_angle[i] = safe_home;
            (void)pca_write_angle(i, safe_home);
            HAL_Delay(80U);
        } else {
            goal_angle[i] = cur_angle[i];
        }
    }
    if (arm_ps2) ps2_armed = 1U;
    last_cmd_tick = HAL_GetTick();
}

static void servo_motion_step(void)
{
    uint8_t i;
    uint8_t armed_one_this_tick = 0U;
    for (i = 0U; i < SERVO_COUNT; ++i) {
        if (goal_angle[i] < 0) {
            if (cur_angle[i] >= 0) (void)pca_write_angle(i, -1);
            continue;
        }
        if (cur_angle[i] < 0) {
            /* Stagger cold activation: enable at most 1 OFF joint per 20ms tick to avoid surge */
            if (!armed_one_this_tick) {
                (void)pca_write_angle(i, goal_angle[i]);
                armed_one_this_tick = 1U;
            }
            continue;
        }
        if (cur_angle[i] != goal_angle[i]) {
            int16_t diff = goal_angle[i] - cur_angle[i];
            int16_t next = cur_angle[i];
            if (diff > uart_step_deg) next += uart_step_deg;
            else if (diff < -uart_step_deg) next -= uart_step_deg;
            else next = goal_angle[i];
            (void)pca_write_angle(i, next);
        }
    }
}

static uint8_t is_any_moving(void)
{
    uint8_t i;
    for (i = 0U; i < SERVO_COUNT; ++i) {
        if (goal_angle[i] >= 0 && cur_angle[i] != goal_angle[i]) return 1U;
    }
    return 0U;
}

static void freeze_all_servos(void)
{
    uint8_t i;
    for (i = 0U; i < SERVO_COUNT; ++i) {
        goal_angle[i] = cur_angle[i];
    }
}

/* ---------- PS2 Bit-Banged Controller (PB12..PB15, Sony SPI Mode 3) ---------- */
#define PS2_POLL_NONE     0U
#define PS2_POLL_DIGITAL  1U
#define PS2_POLL_ANALOG   2U

static uint8_t ps2_byte(uint8_t value)
{
    uint8_t bit, received = 0U;
    for (bit = 0U; bit < 8U; ++bit) {
        HAL_GPIO_WritePin(GPIOB, PS2_CLK, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, PS2_CMD, (value & (1U << bit)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        delay_us(PS2_HALF_CLOCK_US);
        if (HAL_GPIO_ReadPin(GPIOB, PS2_DAT) == GPIO_PIN_SET)
            received |= (uint8_t)(1U << bit);
        HAL_GPIO_WritePin(GPIOB, PS2_CLK, GPIO_PIN_SET);
        delay_us(PS2_HALF_CLOCK_US);
    }
    HAL_GPIO_WritePin(GPIOB, PS2_CMD, GPIO_PIN_SET);
    delay_us(PS2_BYTE_GAP_US);
    return received;
}

static void ps2_command(const uint8_t *data, uint8_t length)
{
    uint8_t i;
    HAL_GPIO_WritePin(GPIOB, PS2_ATT, GPIO_PIN_RESET);
    delay_us(PS2_ATT_LEAD_US);
    for (i = 0U; i < length; ++i) (void)ps2_byte(data[i]);
    HAL_GPIO_WritePin(GPIOB, PS2_ATT, GPIO_PIN_SET);
    HAL_Delay(12U);
}

static uint8_t ps2_frame_sane(const uint8_t *f)
{
    /* Reject sleep/glitch packets where all 16 buttons = 0 or all 4 sticks pinned to 0x00 / 0xFF */
    if (f[3] == 0x00U && f[4] == 0x00U) return 0U;
    if ((uint8_t)(f[5] | f[6] | f[7] | f[8]) == 0x00U) return 0U;
    if ((uint8_t)(f[5] & f[6] & f[7] & f[8]) == 0xFFU) return 0U;
    return 1U;
}

static uint8_t ps2_poll(uint8_t *frame)
{
    uint8_t i, length;
    memset(frame, 0xFF, 21U);
    HAL_GPIO_WritePin(GPIOB, PS2_ATT, GPIO_PIN_RESET);
    delay_us(PS2_ATT_LEAD_US);
    frame[0] = ps2_byte(0x01U);
    frame[1] = ps2_byte(0x42U);
    frame[2] = ps2_byte(0x00U);
    length = (uint8_t)(3U + 2U * (frame[1] & 0x0FU));
    if (length > 21U) length = 21U;
    if (length < 5U) length = 5U;
    for (i = 3U; i < length; ++i) frame[i] = ps2_byte(0x00U);
    HAL_GPIO_WritePin(GPIOB, PS2_ATT, GPIO_PIN_SET);
    memcpy(ps2_last_raw, frame, 9U);

    if (frame[2] != 0x5AU) return PS2_POLL_NONE;
    if (frame[1] == 0x41U) {
        /* Digital packet: accept only if not the all-zero sleep glitch (all 16 buttons "pressed") */
        if (frame[3] == 0x00U && frame[4] == 0x00U) return PS2_POLL_NONE;
        return PS2_POLL_DIGITAL;
    }
    if ((frame[1] == 0x73U || frame[1] == 0x79U) && ps2_frame_sane(frame)) return PS2_POLL_ANALOG;
    return PS2_POLL_NONE;
}

static void ps2_configure(void)
{
    static const uint8_t enter[5]  = {0x01U, 0x43U, 0x00U, 0x01U, 0x00U};
    static const uint8_t analog[9] = {0x01U, 0x44U, 0x00U, 0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U};
    static const uint8_t leave[9]  = {0x01U, 0x43U, 0x00U, 0x00U, 0x5AU, 0x5AU, 0x5AU, 0x5AU, 0x5AU};
    uint8_t frame[21];
    (void)ps2_poll(frame);
    HAL_Delay(12U);
    ps2_command(enter, 5U);
    ps2_command(analog, 9U);
    ps2_command(leave, 9U);
}

static int16_t axis_delta_deg(uint8_t raw, int16_t center, int16_t max_step)
{
    int32_t v = (int32_t)raw - (int32_t)center;
    int32_t mag = (v < 0) ? -v : v;
    int32_t span = 127 - AXIS_DEADBAND;
    int32_t step;
    if (mag <= AXIS_DEADBAND) return 0;
    if (mag > 127) mag = 127;
    step = ((mag - AXIS_DEADBAND) * max_step + (span - 1)) / span;
    if (step == 0) step = 1;
    return (int16_t)((v < 0) ? -step : step);
}

static void ps2_handle_frame(const uint8_t *frame, uint8_t state)
{
    uint16_t buttons, pressed;
    int16_t delta[SERVO_COUNT];
    uint8_t i, moved = 0U;
    uint32_t now = HAL_GetTick();

    if (state != PS2_POLL_ANALOG && state != PS2_POLL_DIGITAL) {
        ps2_good_streak = 0U;
        have_prev_btn = 0U;
        if (ps2_ok && (uint32_t)(now - ps2_last_ok_ms) > 500U) {
            ps2_ok = 0U;
        }
        /* Tolerate short 2.4GHz RF hiccups; cleanly disarm only after sustained disconnect */
        if (ps2_armed && (uint32_t)(now - ps2_last_ok_ms) > PS2_LOST_DISARM_MS) {
            ps2_armed = 0U;
        }
        return;
    }

    ps2_digital = (state == PS2_POLL_DIGITAL) ? 1U : 0U;
    ps2_last_ok_ms = now;
    if (ps2_good_streak < 20U) ++ps2_good_streak;
    ps2_ok = 1U;
    if (ps2_good_streak < 3U) {
        /* Wait for 3 clean frames after wake/reconnect before accepting commands */
        prev_buttons = (uint16_t)~((uint16_t)frame[3] | ((uint16_t)frame[4] << 8));
        have_prev_btn = 1U;
        return;
    }

    buttons = (uint16_t)~((uint16_t)frame[3] | ((uint16_t)frame[4] << 8));
    pressed = have_prev_btn ? (uint16_t)(buttons & (uint16_t)~prev_buttons) : 0U;
    prev_buttons = buttons;
    have_prev_btn = 1U;

    if ((pressed & BTN_SELECT) != 0U) {
        all_servos_off();
        return;
    }
    if ((pressed & BTN_START) != 0U) {
        /* ALWAYS arm on START. Capture resting center per axis; a glitched axis (e.g. clone receiver
         * reporting RX/RY = 0xFF) is simply disabled instead of silently refusing to arm. */
        for (i = 0U; i < 4U; ++i) {
            uint8_t raw = frame[5U + i];
            if (ps2_digital || raw < 64U || raw > 192U) {
                ps2_axis_ok[i] = 0U;
                ps2_center[i] = 128;
            } else {
                int16_t c = (int16_t)raw;
                if (c < 96) c = 96;
                if (c > 160) c = 160;
                ps2_center[i] = c;
                ps2_axis_ok[i] = 1U;
            }
        }
        soft_arm_home(1U);
        activity_until = now + 120U;
        return;
    }
    if (!ps2_armed) return;

    for (i = 0U; i < SERVO_COUNT; ++i) delta[i] = 0;

    if (!ps2_digital) {
        /* Analog mode: sticks + D-pad L/R + R1/R2 (original layout) */
        if (ps2_axis_ok[2]) delta[0] = axis_delta_deg(frame[7], ps2_center[2], ps2_max_step[0]);   /* LX: Base */
        if (ps2_axis_ok[3]) delta[1] = -axis_delta_deg(frame[8], ps2_center[3], ps2_max_step[1]);  /* LY: Shoulder */
        if (ps2_axis_ok[1]) delta[2] = -axis_delta_deg(frame[6], ps2_center[1], ps2_max_step[2]);  /* RY: Elbow */
        if (ps2_axis_ok[0]) delta[3] = axis_delta_deg(frame[5], ps2_center[0], ps2_max_step[3]);   /* RX: Wrist Roll */
        delta[4] = ((buttons & BTN_RIGHT) ? ps2_max_step[4] : 0) -
                   ((buttons & BTN_LEFT)  ? ps2_max_step[4] : 0);
    } else {
        /* Digital fallback (receiver refuses Analog mode): every joint still controllable by buttons */
        delta[0] = ((buttons & BTN_RIGHT)    ? 3 : 0) - ((buttons & BTN_LEFT)   ? 3 : 0);  /* J1 */
        delta[1] = ((buttons & BTN_UP)       ? 3 : 0) - ((buttons & BTN_DOWN)   ? 3 : 0);  /* J2 */
        delta[2] = ((buttons & BTN_TRIANGLE) ? 3 : 0) - ((buttons & BTN_CROSS)  ? 3 : 0);  /* J3 */
        delta[3] = ((buttons & BTN_CIRCLE)   ? 3 : 0) - ((buttons & BTN_SQUARE) ? 3 : 0);  /* J4 */
        delta[4] = ((buttons & BTN_L1)       ? 3 : 0) - ((buttons & BTN_L2)     ? 3 : 0);  /* J5 */
    }
    delta[5] = ((buttons & BTN_R1) ? ps2_max_step[5] : 0) -
               ((buttons & BTN_R2) ? ps2_max_step[5] : 0);                                 /* J6 Gripper */

    for (i = 0U; i < SERVO_COUNT; ++i) {
        if (delta[i] != 0) {
            int16_t base_a = (cur_angle[i] < 0) ? 90 : cur_angle[i];
            int16_t next_a = clamp_joint(i, (int16_t)(base_a + delta[i] * ps2_dir[i]));
            goal_angle[i] = next_a;
            moved = 1U;
        }
    }
    if (moved) {
        activity_until = now + 80U;
        last_cmd_tick = now;
    }
}

/* ---------- UART2 (PA2 TX / PA3 RX, 115200 8N1) ---------- */
static void uart_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_AFIO_REMAP_USART2_DISABLE();

    gpio.Pin = GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;
    USART2->BRR = (HAL_RCC_GetPCLK1Freq() + LINK_BAUD / 2U) / LINK_BAUD;
    (void)USART2->SR;
    (void)USART2->DR;
    HAL_NVIC_SetPriority(USART2_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
}

void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    uint8_t data;
    uint16_t next;
    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) == 0U)
        return;
    data = (uint8_t)USART2->DR;
    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        link_rx_error = 1U;
        return;
    }
    next = (uint16_t)((link_head + 1U) & (LINK_RX_SIZE - 1U));
    if (next == link_tail) {
        link_rx_error = 1U;
        return;
    }
    link_rx[link_head] = data;
    link_head = next;
}

static void uart_send(const char *s)
{
    uint32_t start = HAL_GetTick();
    while (*s) {
        while ((USART2->SR & USART_SR_TXE) == 0U) {
            if ((uint32_t)(HAL_GetTick() - start) > 30U) return;
        }
        USART2->DR = (uint8_t)*s++;
    }
}

static uint8_t parse_long(const char *s, long low, long high, long *out)
{
    char *end;
    long v;
    if (!s || !*s) return 0U;
    errno = 0;
    v = strtol(s, &end, 10);
    if (errno || *end || v < low || v > high) return 0U;
    *out = v;
    return 1U;
}

static void handle_line(char *line)
{
    char *argv[8];
    uint8_t argc = 0U, i;
    char *p = line;
    char reply[128];
    long idx, angle, spd, vals[SERVO_COUNT];

    while (*p) {
        while (*p == ' ' || *p == '\t' || *p == ',') ++p;
        if (!*p) break;
        if (argc >= 8U) {
            uart_send("ERR ARGS\n");
            return;
        }
        argv[argc++] = p;
        while (*p && *p != ' ' && *p != '\t' && *p != ',') ++p;
        if (*p) *p++ = '\0';
    }
    if (argc == 0U) return;

    if (argc == 1U && strcmp(argv[0], "PING") == 0) {
        activity_until = HAL_GetTick() + 60U;
        uart_send("OK PONG\n");
        return;
    }
    if (argc == 1U && strcmp(argv[0], "STATUS") == 0) {
        (void)snprintf(reply, sizeof(reply),
                       "OK STATUS pca=%u ps2=%u armed=%u moving=%u spd=%d s1=%d s2=%d s3=%d s4=%d s5=%d s6=%d\n",
                       (unsigned int)pca_ok, (unsigned int)ps2_ok, (unsigned int)ps2_armed,
                       (unsigned int)is_any_moving(), (int)uart_step_deg,
                       (int)cur_angle[0], (int)cur_angle[1], (int)cur_angle[2],
                       (int)cur_angle[3], (int)cur_angle[4], (int)cur_angle[5]);
        uart_send(reply);
        return;
    }
    if (argc == 1U && strcmp(argv[0], "PS2DBG") == 0) {
        (void)snprintf(reply, sizeof(reply),
                       "OK PS2 raw=%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X ok=%u armed=%u dig=%u st=%u ax=%u%u%u%u\n",
                       ps2_last_raw[0], ps2_last_raw[1], ps2_last_raw[2],
                       ps2_last_raw[3], ps2_last_raw[4], ps2_last_raw[5],
                       ps2_last_raw[6], ps2_last_raw[7], ps2_last_raw[8],
                       (unsigned int)ps2_ok, (unsigned int)ps2_armed, (unsigned int)ps2_digital,
                       (unsigned int)ps2_good_streak,
                       (unsigned int)ps2_axis_ok[0], (unsigned int)ps2_axis_ok[1],
                       (unsigned int)ps2_axis_ok[2], (unsigned int)ps2_axis_ok[3]);
        uart_send(reply);
        return;
    }
    if (argc == 1U && strcmp(argv[0], "STOP") == 0) {
        ps2_armed = 0U;
        freeze_all_servos();
        activity_until = HAL_GetTick() + 100U;
        uart_send("OK STOP\n");
        return;
    }
    if (argc == 1U && strcmp(argv[0], "OFF") == 0) {
        all_servos_off();
        uart_send("OK OFF\n");
        return;
    }
    if (argc == 1U && strcmp(argv[0], "HOME") == 0) {
        ps2_armed = 0U;
        soft_arm_home(0U);
        for (i = 0U; i < SERVO_COUNT; ++i) goal_angle[i] = clamp_joint(i, 90);
        activity_until = HAL_GetTick() + 100U;
        last_cmd_tick = HAL_GetTick();
        uart_send("OK HOME\n");
        return;
    }
    if (argc == 2U && strcmp(argv[0], "RELEASE") == 0 && parse_long(argv[1], 1L, (long)SERVO_COUNT, &idx)) {
        goal_angle[idx - 1L] = -1;
        (void)pca_write_angle((uint8_t)(idx - 1L), -1);
        (void)snprintf(reply, sizeof(reply), "OK RELEASE S%ld\n", idx);
        uart_send(reply);
        return;
    }
    if (argc == 1U && strcmp(argv[0], "REINIT") == 0) {
        uint8_t ok = pca_check_and_recover();
        if (!ok) {
            i2c1_bus_recover();
            ok = pca_init();
        }
        uart_send(ok ? "OK REINIT\n" : "ERR PCA\n");
        return;
    }
    if (argc == 2U && strcmp(argv[0], "IDLEOFF") == 0 && parse_long(argv[1], 0L, 600L, &spd)) {
        idle_off_ms = (uint32_t)spd * 1000U;
        last_cmd_tick = HAL_GetTick();
        (void)snprintf(reply, sizeof(reply), "OK IDLEOFF=%lds\n", spd);
        uart_send(reply);
        return;
    }
    if (argc == 4U && strcmp(argv[0], "LIMIT") == 0 &&
        parse_long(argv[1], 1L, (long)SERVO_COUNT, &idx) &&
        parse_long(argv[2], 0L, 175L, &angle) &&
        parse_long(argv[3], 5L, 180L, &spd) &&
        angle < spd) {
        joint_min[idx - 1L] = (int16_t)angle;
        joint_max[idx - 1L] = (int16_t)spd;
        if (goal_angle[idx - 1L] >= 0) {
            goal_angle[idx - 1L] = clamp_joint((uint8_t)(idx - 1L), goal_angle[idx - 1L]);
        }
        (void)snprintf(reply, sizeof(reply), "OK LIMIT S%ld=%ld..%ld\n", idx, angle, spd);
        uart_send(reply);
        return;
    }
    if (argc == 2U && strcmp(argv[0], "SPEED") == 0 && parse_long(argv[1], 1L, 20L, &spd)) {
        uart_step_deg = (int16_t)spd;
        (void)snprintf(reply, sizeof(reply), "OK SPEED=%ld\n", spd);
        uart_send(reply);
        return;
    }
    if (argc == 3U && strcmp(argv[0], "REL") == 0 &&
        parse_long(argv[1], 1L, (long)SERVO_COUNT, &idx) &&
        parse_long(argv[2], -90L, 90L, &angle)) {
        int16_t base_a = (cur_angle[idx - 1L] < 0) ? 90 : cur_angle[idx - 1L];
        int16_t next_a = clamp_joint((uint8_t)(idx - 1L), (int16_t)(base_a + angle));
        ps2_armed = 0U; /* UART takes clean control; press START on PS2 anytime to resume PS2 */
        goal_angle[idx - 1L] = next_a;
        activity_until = HAL_GetTick() + 80U;
        last_cmd_tick = HAL_GetTick();
        (void)snprintf(reply, sizeof(reply), "OK S%ld=%d\n", idx, (int)next_a);
        uart_send(reply);
        return;
    }
    if (argc == 7U && strcmp(argv[0], "ALL") == 0) {
        for (i = 0U; i < SERVO_COUNT; ++i) {
            if (!parse_long(argv[1U + i], 0L, 180L, &vals[i])) {
                uart_send("ERR ANGLE\n");
                return;
            }
        }
        ps2_armed = 0U;
        for (i = 0U; i < SERVO_COUNT; ++i) goal_angle[i] = clamp_joint(i, (int16_t)vals[i]);
        activity_until = HAL_GetTick() + 80U;
        last_cmd_tick = HAL_GetTick();
        uart_send("OK ALL\n");
        return;
    }
    /* Arduino-compatible: "<1..6> <0..180>" (clamped to safe joint limits) */
    if (argc == 2U && parse_long(argv[0], 1L, (long)SERVO_COUNT, &idx) &&
        parse_long(argv[1], 0L, 180L, &angle)) {
        int16_t safe_a = clamp_joint((uint8_t)(idx - 1L), (int16_t)angle);
        ps2_armed = 0U;
        goal_angle[idx - 1L] = safe_a;
        activity_until = HAL_GetTick() + 80U;
        last_cmd_tick = HAL_GetTick();
        (void)snprintf(reply, sizeof(reply), "OK S%ld=%d\n", idx, (int)safe_a);
        uart_send(reply);
        return;
    }

    uart_send("ERR CMD\n");
}

static void uart_service(void)
{
    static char line[LINK_LINE_SIZE];
    static uint16_t used = 0U;
    static uint8_t discard = 0U;
    uint8_t c;
    uint16_t budget = 128U;

    if (link_rx_error) {
        __disable_irq();
        link_tail = link_head;
        link_rx_error = 0U;
        __enable_irq();
        used = 0U;
        discard = 1U;
    }
    while (link_tail != link_head && budget--) {
        c = link_rx[link_tail];
        link_tail = (uint16_t)((link_tail + 1U) & (LINK_RX_SIZE - 1U));
        if (c == '\n') {
            if (!discard && used > 0U) {
                line[used] = '\0';
                handle_line(line);
            }
            used = 0U;
            discard = 0U;
        } else if (c == '\r') {
        } else if (c < 32U || c > 126U || used >= LINK_LINE_SIZE - 1U) {
            discard = 1U;
            used = 0U;
        } else if (!discard) {
            line[used++] = (char)c;
        }
    }
}

static void update_led(void)
{
    /* LED PC13 (active LOW) status codes:
     *  - Nhay rat nhanh (80 ms)          : PCA9685 loi I2C / mat nguon logic
     *  - Chop ngan 1 lan / 1 giay        : KHONG thay tay cam PS2 (receiver chua ket noi / sai day)
     *  - Nhay deu 0.5 s                  : PS2 DA ket noi, CHUA ARM -> bam START tren tay cam
     *  - Sang dung                       : Da ARM (PS2) hoac dang nhan lenh UART tu Pi
     */
    uint32_t now = HAL_GetTick();
    GPIO_PinState on = GPIO_PIN_RESET, off = GPIO_PIN_SET;
    if (!pca_ok) {
        HAL_GPIO_WritePin(GPIOC, LED_PIN, ((now / 80U) & 1U) ? off : on);
    } else if ((int32_t)(activity_until - now) > 0 || ps2_armed) {
        HAL_GPIO_WritePin(GPIOC, LED_PIN, on);
    } else if (!ps2_ok) {
        HAL_GPIO_WritePin(GPIOC, LED_PIN, ((now % 1000U) < 90U) ? on : off);
    } else {
        HAL_GPIO_WritePin(GPIOC, LED_PIN, ((now / 500U) & 1U) ? off : on);
    }
}

int main(void)
{
    uint8_t frame[21], valid;
    uint32_t next_tick = 0U, last_ps2_cfg = 0U, last_pca_retry = 0U;

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    uart_init();

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    (void)pca_init();
    HAL_Delay(200U);
    ps2_configure();
    next_tick = HAL_GetTick();

    while (1) {
        uart_service();
        update_led();

        if ((uint32_t)(HAL_GetTick() - last_pca_retry) >= (pca_ok ? 250U : 600U)) {
            last_pca_retry = HAL_GetTick();
            (void)pca_check_and_recover();
        }
        if ((uint32_t)(HAL_GetTick() - next_tick) < CONTROL_PERIOD_MS) continue;
        next_tick = HAL_GetTick();

        valid = ps2_poll(frame);
        ps2_handle_frame(frame, valid);
        /* Auto-recover Analog mode: retry slowly while stuck in Digital (buttons still work meanwhile) */
        if (valid == PS2_POLL_DIGITAL && (uint32_t)(HAL_GetTick() - last_ps2_cfg) >= 1500U) {
            last_ps2_cfg = HAL_GetTick();
            ps2_configure();
        } else if (valid == PS2_POLL_NONE && (uint32_t)(HAL_GetTick() - last_ps2_cfg) >= 1000U) {
            last_ps2_cfg = HAL_GetTick();
            ps2_configure();
        }
        if (pca_ok) {
            servo_motion_step();
            if (is_any_moving()) {
                last_cmd_tick = HAL_GetTick();
            } else if (idle_off_ms > 0U && any_servo_active() &&
                       (uint32_t)(HAL_GetTick() - last_cmd_tick) >= idle_off_ms) {
                /* Idle safety watchdog: release all servos to prevent overheating */
                all_servos_off();
            }
        }
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clock = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
    clock.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                        RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider = RCC_HCLK_DIV2;
    clock.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000U;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0U;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, PCA_OE | PS2_ATT | PS2_CLK | PS2_CMD, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, LED_PIN, GPIO_PIN_SET);

    gpio.Pin = PCA_OE | PS2_ATT | PS2_CLK | PS2_CMD;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = PS2_DAT;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP; /* Prevents floating PB14 from reading 0x00 noise when PS2 sleeps/unplugged */
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = LED_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);
}

void Error_Handler(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, PCA_OE, GPIO_PIN_SET);
    while (1) {
        HAL_GPIO_TogglePin(GPIOC, LED_PIN);
        HAL_Delay(50U);
    }
}
