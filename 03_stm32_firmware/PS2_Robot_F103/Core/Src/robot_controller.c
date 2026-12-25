/**
 * @file    robot_controller.c
 * @brief   Bo dieu khien 6 khop servo thoi gian thuc (50 Hz), Soft-Start chong sut ap,
 *          gioi han goc an toan, Idle Watchdog va bo giai ma lenh UART2/PS2.
 */
#include "robot_controller.h"
#include "pca9685_driver.h"
#include "ps2_driver.h"
#include "uart_link.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PS2_LOST_DISARM_MS  2500U   /* Tu huy ARM neu mat song PS2 qua 2.5 giay */

/* Anh xa 6 khop (J1..J6) sang 6 kenh PWM tren PCA9685 */
static const uint8_t s_servo_ch[ROBOT_SERVO_COUNT]    = {0U, 1U, 2U, 5U, 10U, 15U};
static const int8_t  s_ps2_dir[ROBOT_SERVO_COUNT]     = {1, 1, 1, 1, 1, 1};
static const int16_t s_ps2_maxstep[ROBOT_SERVO_COUNT] = {5, 4, 4, 5, 5, 5};

/* Gioi han goc an toan tung khop (thay doi linh hoat qua lenh LIMIT) */
static int16_t s_joint_min[ROBOT_SERVO_COUNT]  = {0, 0, 0, 0, 0, 0};
static int16_t s_joint_max[ROBOT_SERVO_COUNT]  = {180, 180, 180, 180, 180, 180};

/* -1 nghia la khop dang tat xung (FULL_OFF) */
static int16_t s_cur_angle[ROBOT_SERVO_COUNT]  = {-1, -1, -1, -1, -1, -1};
static int16_t s_goal_angle[ROBOT_SERVO_COUNT] = {-1, -1, -1, -1, -1, -1};
static int16_t s_uart_step_deg                 = 3;       /* Mac dinh 3 do / 20 ms (150 do/s) */

/* Trang thai tay cam PS2 & he thong bao ve */
static uint8_t  s_ps2_ok           = 0U;
static uint8_t  s_ps2_armed        = 0U;
static uint8_t  s_ps2_digital      = 0U;
static uint8_t  s_have_prev_btn    = 0U;
static uint16_t s_prev_buttons     = 0U;
static uint8_t  s_ps2_good_streak  = 0U;
static uint32_t s_ps2_last_ok_ms   = 0U;
static int16_t  s_ps2_center[4]    = {128, 128, 128, 128};
static uint8_t  s_ps2_axis_ok[4]   = {1U, 1U, 1U, 1U};

static uint32_t s_activity_until   = 0U;
static uint32_t s_last_cmd_tick    = 0U;
static uint32_t s_idle_off_ms      = 180000U; /* Tu tha luc sau 180s khong thao tac */
static uint32_t s_last_pca_check   = 0U;
static uint32_t s_last_ps2_cfg     = 0U;

/* ---- Cac ham tien ich noi bo ---- */

static int16_t clamp_joint(uint8_t idx, int16_t angle)
{
    if (idx >= ROBOT_SERVO_COUNT) return 90;
    if (angle < s_joint_min[idx]) return s_joint_min[idx];
    if (angle > s_joint_max[idx]) return s_joint_max[idx];
    return angle;
}

static uint8_t write_joint_angle(uint8_t idx, int16_t angle)
{
    if (idx >= ROBOT_SERVO_COUNT) return 0U;
    if (angle >= 0) {
        angle = clamp_joint(idx, angle);
    }
    if (PCA9685_WriteChannelAngle(s_servo_ch[idx], angle)) {
        s_cur_angle[idx] = angle;
        return 1U;
    }
    return 0U;
}

static uint8_t is_any_moving(void)
{
    uint8_t i;
    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        if (s_goal_angle[i] >= 0 && s_cur_angle[i] != s_goal_angle[i]) {
            return 1U;
        }
    }
    return 0U;
}

static uint8_t any_servo_active(void)
{
    uint8_t i;
    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        if (s_cur_angle[i] >= 0 || s_goal_angle[i] >= 0) {
            return 1U;
        }
    }
    return 0U;
}

static void all_servos_off(void)
{
    uint8_t i;
    s_ps2_armed = 0U;
    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        s_goal_angle[i] = -1;
        (void)write_joint_angle(i, -1);
    }
}

static void freeze_all_servos(void)
{
    uint8_t i;
    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        s_goal_angle[i] = s_cur_angle[i];
    }
}

/* Khoi dong mem lech pha (80 ms/khop) chong dong dinh lam sut ap nguon */
static void soft_arm_home(uint8_t arm_ps2)
{
    uint8_t i;
    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        if (s_cur_angle[i] < 0) {
            int16_t safe_home = clamp_joint(i, 90);
            s_goal_angle[i] = safe_home;
            (void)write_joint_angle(i, safe_home);
            HAL_Delay(80U);
        } else {
            s_goal_angle[i] = s_cur_angle[i];
        }
    }
    if (arm_ps2) {
        s_ps2_armed = 1U;
    }
    s_last_cmd_tick = HAL_GetTick();
}

static void servo_motion_step(void)
{
    uint8_t i;
    uint8_t armed_one_this_tick = 0U;

    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        if (s_goal_angle[i] < 0) {
            if (s_cur_angle[i] >= 0) {
                (void)write_joint_angle(i, -1);
            }
            continue;
        }

        if (s_cur_angle[i] < 0) {
            /* Bat toi da 1 khop dang OFF trong moi nhip 20 ms de giam dong dinh */
            if (!armed_one_this_tick) {
                (void)write_joint_angle(i, s_goal_angle[i]);
                armed_one_this_tick = 1U;
            }
            continue;
        }

        if (s_cur_angle[i] != s_goal_angle[i]) {
            int16_t diff = s_goal_angle[i] - s_cur_angle[i];
            int16_t next = s_cur_angle[i];
            if (diff > s_uart_step_deg) {
                next += s_uart_step_deg;
            } else if (diff < -s_uart_step_deg) {
                next -= s_uart_step_deg;
            } else {
                next = s_goal_angle[i];
            }
            (void)write_joint_angle(i, next);
        }
    }
}

static void handle_ps2_frame(const uint8_t *frame, uint8_t state)
{
    uint16_t buttons, pressed;
    int16_t delta[ROBOT_SERVO_COUNT];
    uint8_t i, moved = 0U;
    uint32_t now = HAL_GetTick();

    if (state != PS2_POLL_ANALOG && state != PS2_POLL_DIGITAL) {
        s_ps2_good_streak = 0U;
        s_have_prev_btn = 0U;
        if (s_ps2_ok && (uint32_t)(now - s_ps2_last_ok_ms) > 500U) {
            s_ps2_ok = 0U;
        }
        if (s_ps2_armed && (uint32_t)(now - s_ps2_last_ok_ms) > PS2_LOST_DISARM_MS) {
            s_ps2_armed = 0U;
        }
        return;
    }

    s_ps2_digital = (state == PS2_POLL_DIGITAL) ? 1U : 0U;
    s_ps2_last_ok_ms = now;
    if (s_ps2_good_streak < 20U) {
        ++s_ps2_good_streak;
    }
    s_ps2_ok = 1U;

    if (s_ps2_good_streak < 3U) {
        s_prev_buttons = (uint16_t)~((uint16_t)frame[3] | ((uint16_t)frame[4] << 8));
        s_have_prev_btn = 1U;
        return;
    }

    buttons = (uint16_t)~((uint16_t)frame[3] | ((uint16_t)frame[4] << 8));
    pressed = s_have_prev_btn ? (uint16_t)(buttons & (uint16_t)~s_prev_buttons) : 0U;
    s_prev_buttons = buttons;
    s_have_prev_btn = 1U;

    if ((pressed & PS2_BTN_SELECT) != 0U) {
        all_servos_off();
        return;
    }

    if ((pressed & PS2_BTN_START) != 0U) {
        for (i = 0U; i < 4U; ++i) {
            uint8_t raw = frame[5U + i];
            if (s_ps2_digital || raw < 64U || raw > 192U) {
                s_ps2_axis_ok[i] = 0U;
                s_ps2_center[i] = 128;
            } else {
                int16_t c = (int16_t)raw;
                if (c < 96)  c = 96;
                if (c > 160) c = 160;
                s_ps2_center[i] = c;
                s_ps2_axis_ok[i] = 1U;
            }
        }
        soft_arm_home(1U);
        s_activity_until = now + 120U;
        return;
    }

    if (!s_ps2_armed) {
        return;
    }

    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        delta[i] = 0;
    }

    if (!s_ps2_digital) {
        if (s_ps2_axis_ok[2]) delta[0] =  PS2_AxisToStepDeg(frame[7], s_ps2_center[2], s_ps2_maxstep[0]);
        if (s_ps2_axis_ok[3]) delta[1] = -PS2_AxisToStepDeg(frame[8], s_ps2_center[3], s_ps2_maxstep[1]);
        if (s_ps2_axis_ok[1]) delta[2] = -PS2_AxisToStepDeg(frame[6], s_ps2_center[1], s_ps2_maxstep[2]);
        if (s_ps2_axis_ok[0]) delta[3] =  PS2_AxisToStepDeg(frame[5], s_ps2_center[0], s_ps2_maxstep[3]);
        delta[4] = ((buttons & PS2_BTN_RIGHT) ? s_ps2_maxstep[4] : 0) -
                   ((buttons & PS2_BTN_LEFT)  ? s_ps2_maxstep[4] : 0);
    } else {
        delta[0] = ((buttons & PS2_BTN_RIGHT)    ? 3 : 0) - ((buttons & PS2_BTN_LEFT)   ? 3 : 0);
        delta[1] = ((buttons & PS2_BTN_UP)       ? 3 : 0) - ((buttons & PS2_BTN_DOWN)   ? 3 : 0);
        delta[2] = ((buttons & PS2_BTN_TRIANGLE) ? 3 : 0) - ((buttons & PS2_BTN_CROSS)  ? 3 : 0);
        delta[3] = ((buttons & PS2_BTN_CIRCLE)   ? 3 : 0) - ((buttons & PS2_BTN_SQUARE) ? 3 : 0);
        delta[4] = ((buttons & PS2_BTN_L1)       ? 3 : 0) - ((buttons & PS2_BTN_L2)     ? 3 : 0);
    }
    delta[5] = ((buttons & PS2_BTN_R1) ? s_ps2_maxstep[5] : 0) -
               ((buttons & PS2_BTN_R2) ? s_ps2_maxstep[5] : 0);

    for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
        if (delta[i] != 0) {
            int16_t base_a = (s_cur_angle[i] < 0) ? 90 : s_cur_angle[i];
            s_goal_angle[i] = clamp_joint(i, (int16_t)(base_a + delta[i] * s_ps2_dir[i]));
            moved = 1U;
        }
    }
    if (moved) {
        s_activity_until = now + 80U;
        s_last_cmd_tick = now;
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

/* ---- Cac ham API cong khai ---- */

void Robot_Init(I2C_HandleTypeDef *hi2c)
{
    (void)PCA9685_Init(hi2c);
    HAL_Delay(200U);
    PS2_Configure();
    s_last_cmd_tick  = HAL_GetTick();
    s_last_pca_check = HAL_GetTick();
    s_last_ps2_cfg   = HAL_GetTick();
}

void Robot_BackgroundTasks(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t check_interval = PCA9685_IsReady() ? 250U : 600U;

    UARTLink_Service(Robot_HandleUARTLine);
    BSP_UpdateStatusLED(PCA9685_IsReady(), s_ps2_ok, s_ps2_armed, s_activity_until);

    if ((uint32_t)(now - s_last_pca_check) >= check_interval) {
        s_last_pca_check = now;
        (void)PCA9685_CheckAndRecover(s_cur_angle, s_servo_ch, ROBOT_SERVO_COUNT);
    }
}

void Robot_Tick50Hz(void)
{
    uint8_t frame[21];
    uint8_t valid;
    uint32_t now = HAL_GetTick();

    valid = PS2_Poll(frame);
    handle_ps2_frame(frame, valid);

    if (valid == PS2_POLL_DIGITAL && (uint32_t)(now - s_last_ps2_cfg) >= 1500U) {
        s_last_ps2_cfg = now;
        PS2_Configure();
    } else if (valid == PS2_POLL_NONE && (uint32_t)(now - s_last_ps2_cfg) >= 1000U) {
        s_last_ps2_cfg = now;
        PS2_Configure();
    }

    if (PCA9685_IsReady()) {
        servo_motion_step();
        if (is_any_moving()) {
            s_last_cmd_tick = now;
        } else if (s_idle_off_ms > 0U && any_servo_active() &&
                   (uint32_t)(now - s_last_cmd_tick) >= s_idle_off_ms) {
            all_servos_off();
        }
    }
}

void Robot_HandleUARTLine(char *line)
{
    char *argv[8];
    uint8_t argc = 0U, i;
    char *p = line;
    char reply[128];
    long idx, angle, spd, vals[ROBOT_SERVO_COUNT];

    while (*p != '\0') {
        while (*p == ' ' || *p == '\t' || *p == ',') ++p;
        if (*p == '\0') break;
        if (argc >= 8U) {
            UARTLink_Send("ERR ARGS\n");
            return;
        }
        argv[argc++] = p;
        while (*p && *p != ' ' && *p != '\t' && *p != ',') ++p;
        if (*p) *p++ = '\0';
    }
    if (argc == 0U) return;

    if (argc == 1U && strcmp(argv[0], "PING") == 0) {
        s_activity_until = HAL_GetTick() + 60U;
        UARTLink_Send("OK PONG\n");
        return;
    }

    if (argc == 1U && strcmp(argv[0], "STATUS") == 0) {
        (void)snprintf(reply, sizeof(reply),
                       "OK STATUS pca=%u ps2=%u armed=%u moving=%u spd=%d s1=%d s2=%d s3=%d s4=%d s5=%d s6=%d\n",
                       (unsigned int)PCA9685_IsReady(), (unsigned int)s_ps2_ok,
                       (unsigned int)s_ps2_armed, (unsigned int)is_any_moving(),
                       (int)s_uart_step_deg,
                       (int)s_cur_angle[0], (int)s_cur_angle[1], (int)s_cur_angle[2],
                       (int)s_cur_angle[3], (int)s_cur_angle[4], (int)s_cur_angle[5]);
        UARTLink_Send(reply);
        return;
    }

    if (argc == 1U && strcmp(argv[0], "PS2DBG") == 0) {
        const uint8_t *raw = PS2_GetLastRaw();
        (void)snprintf(reply, sizeof(reply),
                       "OK PS2 raw=%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X ok=%u armed=%u dig=%u st=%u ax=%u%u%u%u\n",
                       raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], raw[6], raw[7], raw[8],
                       (unsigned int)s_ps2_ok, (unsigned int)s_ps2_armed, (unsigned int)s_ps2_digital,
                       (unsigned int)s_ps2_good_streak,
                       (unsigned int)s_ps2_axis_ok[0], (unsigned int)s_ps2_axis_ok[1],
                       (unsigned int)s_ps2_axis_ok[2], (unsigned int)s_ps2_axis_ok[3]);
        UARTLink_Send(reply);
        return;
    }

    if (argc == 1U && strcmp(argv[0], "STOP") == 0) {
        s_ps2_armed = 0U;
        freeze_all_servos();
        s_activity_until = HAL_GetTick() + 100U;
        UARTLink_Send("OK STOP\n");
        return;
    }

    if (argc == 1U && strcmp(argv[0], "OFF") == 0) {
        all_servos_off();
        UARTLink_Send("OK OFF\n");
        return;
    }

    if (argc == 1U && strcmp(argv[0], "HOME") == 0) {
        s_ps2_armed = 0U;
        soft_arm_home(0U);
        for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
            s_goal_angle[i] = clamp_joint(i, 90);
        }
        s_activity_until = HAL_GetTick() + 100U;
        s_last_cmd_tick = HAL_GetTick();
        UARTLink_Send("OK HOME\n");
        return;
    }

    if (argc == 2U && strcmp(argv[0], "RELEASE") == 0 && parse_long(argv[1], 1L, (long)ROBOT_SERVO_COUNT, &idx)) {
        s_goal_angle[idx - 1L] = -1;
        (void)write_joint_angle((uint8_t)(idx - 1L), -1);
        (void)snprintf(reply, sizeof(reply), "OK RELEASE S%ld\n", idx);
        UARTLink_Send(reply);
        return;
    }

    if (argc == 1U && strcmp(argv[0], "REINIT") == 0) {
        uint8_t ok = PCA9685_CheckAndRecover(s_cur_angle, s_servo_ch, ROBOT_SERVO_COUNT);
        if (!ok) {
            PCA9685_I2CBusRecover();
            ok = PCA9685_Init(NULL);
        }
        UARTLink_Send(ok ? "OK REINIT\n" : "ERR PCA\n");
        return;
    }

    if (argc == 2U && strcmp(argv[0], "IDLEOFF") == 0 && parse_long(argv[1], 0L, 600L, &spd)) {
        s_idle_off_ms = (uint32_t)spd * 1000U;
        s_last_cmd_tick = HAL_GetTick();
        (void)snprintf(reply, sizeof(reply), "OK IDLEOFF=%lds\n", spd);
        UARTLink_Send(reply);
        return;
    }

    if (argc == 4U && strcmp(argv[0], "LIMIT") == 0 &&
        parse_long(argv[1], 1L, (long)ROBOT_SERVO_COUNT, &idx) &&
        parse_long(argv[2], 0L, 175L, &angle) &&
        parse_long(argv[3], 5L, 180L, &spd) &&
        angle < spd) {
        s_joint_min[idx - 1L] = (int16_t)angle;
        s_joint_max[idx - 1L] = (int16_t)spd;
        if (s_goal_angle[idx - 1L] >= 0) {
            s_goal_angle[idx - 1L] = clamp_joint((uint8_t)(idx - 1L), s_goal_angle[idx - 1L]);
        }
        (void)snprintf(reply, sizeof(reply), "OK LIMIT S%ld=%ld..%ld\n", idx, angle, spd);
        UARTLink_Send(reply);
        return;
    }

    if (argc == 2U && strcmp(argv[0], "SPEED") == 0 && parse_long(argv[1], 1L, 20L, &spd)) {
        s_uart_step_deg = (int16_t)spd;
        (void)snprintf(reply, sizeof(reply), "OK SPEED=%ld\n", spd);
        UARTLink_Send(reply);
        return;
    }

    if (argc == 3U && strcmp(argv[0], "REL") == 0 &&
        parse_long(argv[1], 1L, (long)ROBOT_SERVO_COUNT, &idx) &&
        parse_long(argv[2], -90L, 90L, &angle)) {
        int16_t base_a = (s_cur_angle[idx - 1L] < 0) ? 90 : s_cur_angle[idx - 1L];
        int16_t next_a = clamp_joint((uint8_t)(idx - 1L), (int16_t)(base_a + angle));
        s_ps2_armed = 0U;
        s_goal_angle[idx - 1L] = next_a;
        s_activity_until = HAL_GetTick() + 80U;
        s_last_cmd_tick = HAL_GetTick();
        (void)snprintf(reply, sizeof(reply), "OK S%ld=%d\n", idx, (int)next_a);
        UARTLink_Send(reply);
        return;
    }

    if (argc == 7U && strcmp(argv[0], "ALL") == 0) {
        for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
            if (!parse_long(argv[1U + i], 0L, 180L, &vals[i])) {
                UARTLink_Send("ERR ANGLE\n");
                return;
            }
        }
        s_ps2_armed = 0U;
        for (i = 0U; i < ROBOT_SERVO_COUNT; ++i) {
            s_goal_angle[i] = clamp_joint(i, (int16_t)vals[i]);
        }
        s_activity_until = HAL_GetTick() + 80U;
        s_last_cmd_tick = HAL_GetTick();
        UARTLink_Send("OK ALL\n");
        return;
    }

    if (argc == 2U && parse_long(argv[0], 1L, (long)ROBOT_SERVO_COUNT, &idx) &&
        parse_long(argv[1], 0L, 180L, &angle)) {
        int16_t safe_a = clamp_joint((uint8_t)(idx - 1L), (int16_t)angle);
        s_ps2_armed = 0U;
        s_goal_angle[idx - 1L] = safe_a;
        s_activity_until = HAL_GetTick() + 80U;
        s_last_cmd_tick = HAL_GetTick();
        (void)snprintf(reply, sizeof(reply), "OK S%ld=%d\n", idx, (int)safe_a);
        UARTLink_Send(reply);
        return;
    }

    UARTLink_Send("ERR CMD\n");
}
