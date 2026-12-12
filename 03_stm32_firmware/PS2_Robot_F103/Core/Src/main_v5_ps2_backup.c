/* PI UART FULL v5 (Upgraded from v4 for WristSegNet Vision + 6-DOF Pick-and-Place):
 * - Preserves all v4 features: PS2 bit-banged (PB12..PB15), I2C1 PCA9685 (PB6/PB7),
 *   6 servo channels {0, 1, 2, 5, 10, 15}, USART2 (PA2 TX / PA3 RX, 115200 8N1),
 *   CRC16-CCITT-FALSE, PING, CAPS, STATUS, STOP, MANUAL, AUTO, AUTOFAST, AUTOFASTFULL,
 *   BASE <500..2500>, JOG <1..6> <-100..100>.
 * - NEW in v5: `POSE <j1> <j2> <j3> <j4> <j5> <j6>` (only when AUTOFASTFULL + L1 held),
 *   moves all 6 joints smoothly at REMOTE_POSE_STEP_US (15 us / 20 ms) for pick-and-place.
 * - Safety: No motion on boot (PB0 OE=HIGH). Press START on PS2 to ARM.
 *   Hold L1 (sticks neutral) to authorize Pi UART motion. Release L1 / press SELECT /
 *   >1000ms UART timeout immediately freezes all servos at current PWM.
 */
#include "main.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <ctype.h>

/* 0 = PS2 diagnostic only; 1 = CH0 bench test; 2 = all 6 robot channels. */
#ifndef RUN_MODE
#define RUN_MODE              2
#endif
#define SERVO_COUNT           6U
#define PCA_OUTPUT_COUNT      16U
/* Logical joints 1..6 -> Physical PCA9685 channels:
 * j1(CH0)=Base, j2(CH1)=Shoulder, j3(CH2)=Elbow,
 * j4(CH5)=WristPitch, j5(CH10)=WristRoll, j6(CH15)=Gripper */
static const uint8_t servo_channel[SERVO_COUNT] = {0U,1U,2U,5U,10U,15U};
#define DRIVEN_CHANNEL_MASK   ((1U << SERVO_COUNT) - 1U)
#ifndef ROBOT_CHANNEL_MASK
#define ROBOT_CHANNEL_MASK    0x3FU
#endif
#define PCA_ADDRESS           (0x40U << 1)
#define PCA_PRESCALE          121U
#define PS2_HALF_CLOCK_US     8U
#define CONTROL_PERIOD_MS     20U
#define AXIS_DEADBAND         20
#define I2C_WRITE_ATTEMPTS    3U

static const int8_t direction[SERVO_COUNT]    = {1, 1, 1, 1, 1, 1};
static const uint16_t pulse_min[SERVO_COUNT]  = {500,500,500,500,500,500};
static const uint16_t pulse_max[SERVO_COUNT]  = {2500,2500,2500,2500,2500,2500};
static const uint16_t pulse_home[SERVO_COUNT] = {1500,1500,1500,1500,1500,1500};
static const int32_t step_us[SERVO_COUNT]     = {180,120,120,180,180,180};

#define PS2_ATT GPIO_PIN_12
#define PS2_CLK GPIO_PIN_13
#define PS2_DAT GPIO_PIN_14
#define PS2_CMD GPIO_PIN_15
#define PCA_OE  GPIO_PIN_0
#define LED_PIN GPIO_PIN_13
#define BTN_SELECT 0x0001U
#define BTN_START  0x0008U
#define BTN_RIGHT  0x0020U
#define BTN_LEFT   0x0080U
#define BTN_R2     0x0200U
#define BTN_L1     0x0400U
#define BTN_R1     0x0800U

I2C_HandleTypeDef hi2c1;
typedef enum { WAIT_PS2=0, READY=1, ARMED=2, PAUSED=3, I2C_FAULT=4 } RobotState;
typedef struct {
    uint32_t tick_ms;
    uint32_t good_frames;
    uint32_t bad_frames;
    uint32_t i2c_error;
    uint32_t i2c_write_errors;
    uint32_t i2c_failed_transactions;
    uint16_t buttons;
    uint16_t pulse_us[SERVO_COUNT];
    uint8_t rx[21];
    uint8_t id;
    uint8_t ps2_ok;
    uint8_t pca_ok;
    uint8_t state;
    uint8_t lx,ly,rx_axis,ry;
    uint8_t enabled_mask;
} RobotDebug;
volatile RobotDebug robot_debug;
static RobotState state = WAIT_PS2;
static uint8_t output_started = 0;
static uint8_t have_previous = 0U;
static uint16_t previous_buttons = 0U;
static uint16_t target_us[SERVO_COUNT];

/* UART2: PA2 TX / PA3 RX, 115200 8N1. */
#define LINK_BAUD                115200U
#define LINK_RX_SIZE             256U
#define LINK_LINE_SIZE           112U
#define LINK_REPLY_SIZE          192U
#define REMOTE_TIMEOUT_MS        1000U
#define REMOTE_STEP_US           10U
#define REMOTE_POSE_STEP_US      80U
#define REMOTE_BASE_FAST_STEP_US 300U
#define REMOTE_JOG_MAX_US        100L
#define REMOTE_WINDOW_US         150L
static volatile uint8_t link_rx[LINK_RX_SIZE];
static volatile uint16_t link_head=0U, link_tail=0U;
static volatile uint8_t link_rx_error=0U;
static volatile uint32_t link_overruns=0U;
static uint8_t remote_mode=0U, remote_pending=0U;
static uint8_t remote_fast=0U, remote_full=0U, remote_pose=0U;
static uint16_t remote_goal[SERVO_COUNT], remote_anchor[SERVO_COUNT];
static uint32_t remote_last_ms=0U, ps2_last_ms=0U;
static void link_init(void);
static void link_service(void);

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

static void oe_disable(void)
{
    HAL_GPIO_WritePin(GPIOB, PCA_OE, GPIO_PIN_SET);
}

static uint8_t pca_write(uint8_t reg, uint8_t *data, uint16_t length)
{
    uint8_t attempt;
    for (attempt=0U; attempt<I2C_WRITE_ATTEMPTS; ++attempt) {
        if (HAL_I2C_Mem_Write(&hi2c1, PCA_ADDRESS, reg,
            I2C_MEMADD_SIZE_8BIT, data, length, 10U) == HAL_OK) {
            robot_debug.pca_ok=1U;
            return 1U;
        }
        robot_debug.i2c_error=HAL_I2C_GetError(&hi2c1);
        ++robot_debug.i2c_write_errors;
        robot_debug.pca_ok=0U;
        if (attempt+1U<I2C_WRITE_ATTEMPTS) {
            if (HAL_I2C_DeInit(&hi2c1)!=HAL_OK ||
                HAL_I2C_Init(&hi2c1)!=HAL_OK) break;
            HAL_Delay(1U);
        }
    }
    ++robot_debug.i2c_failed_transactions;
    if (!output_started) {
        state=I2C_FAULT;
        oe_disable();
    }
    return 0U;
}

static uint8_t pca_reg(uint8_t reg, uint8_t value)
{
    return pca_write(reg, &value, 1U);
}

static uint8_t pca_init(void)
{
    uint8_t ch;
    uint8_t off[4] = {0U,0U,0U,0x10U};
    oe_disable();
    if (HAL_I2C_IsDeviceReady(&hi2c1,PCA_ADDRESS,3U,10U) != HAL_OK) {
        robot_debug.i2c_error = HAL_I2C_GetError(&hi2c1);
        state = I2C_FAULT;
        return 0U;
    }
    if (!pca_reg(0x00U,0x30U)) return 0U;
    if (!pca_reg(0xFEU,PCA_PRESCALE)) return 0U;
    if (!pca_reg(0x01U,0x04U)) return 0U;
    if (!pca_reg(0xFAU,0U) || !pca_reg(0xFBU,0U) ||
        !pca_reg(0xFCU,0U) || !pca_reg(0xFDU,0U)) return 0U;
    for (ch=0U; ch<16U; ++ch) {
        if (!pca_write((uint8_t)(0x06U+4U*ch),off,4U)) return 0U;
    }
    if (!pca_reg(0x00U,0x20U)) return 0U;
    HAL_Delay(2U);
    if (!pca_reg(0x00U,0xA0U)) return 0U;
    robot_debug.pca_ok = 1U;
    return 1U;
}

static uint8_t channel_mask(void)
{
#if RUN_MODE == 0
    return 0U;
#elif RUN_MODE == 1
    return 1U;
#else
    return ROBOT_CHANNEL_MASK & DRIVEN_CHANNEL_MASK;
#endif
}

static uint8_t pca_send_targets(void)
{
    uint8_t bytes[4U * PCA_OUTPUT_COUNT];
    uint8_t ch, joint, physical;
    uint8_t mask = channel_mask();
    uint16_t ticks;
    memset(bytes, 0, sizeof(bytes));
    for (ch=0U; ch<PCA_OUTPUT_COUNT; ++ch) {
        bytes[4U*ch+3U] = 0x10U;
    }
    for (joint=0U; joint<SERVO_COUNT; ++joint) {
        if ((mask & (1U<<joint)) == 0U) continue;
        physical = servo_channel[joint];
        ticks = (uint16_t)(((uint32_t)target_us[joint]*25U+61U)/122U);
        bytes[4U*physical+2U] = (uint8_t)(ticks & 0xFFU);
        bytes[4U*physical+3U] = (uint8_t)((ticks>>8)&0x0FU);
    }
    return pca_write(0x06U,bytes,(uint16_t)sizeof(bytes));
}

static uint8_t ps2_byte(uint8_t value)
{
    uint8_t bit,received=0U;
    for (bit=0U; bit<8U; ++bit) {
        HAL_GPIO_WritePin(GPIOB,PS2_CLK,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB,PS2_CMD,
            (value & (1U<<bit)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        delay_us(PS2_HALF_CLOCK_US);
        if (HAL_GPIO_ReadPin(GPIOB,PS2_DAT) == GPIO_PIN_SET)
            received |= (uint8_t)(1U<<bit);
        HAL_GPIO_WritePin(GPIOB,PS2_CLK,GPIO_PIN_SET);
        delay_us(PS2_HALF_CLOCK_US);
    }
    HAL_GPIO_WritePin(GPIOB,PS2_CMD,GPIO_PIN_SET);
    delay_us(20U);
    return received;
}

static void ps2_command(const uint8_t *data, uint8_t length)
{
    uint8_t i;
    HAL_GPIO_WritePin(GPIOB,PS2_ATT,GPIO_PIN_RESET);
    delay_us(20U);
    for (i=0U; i<length; ++i) (void)ps2_byte(data[i]);
    HAL_GPIO_WritePin(GPIOB,PS2_ATT,GPIO_PIN_SET);
    HAL_Delay(10U);
}

static uint8_t ps2_poll(uint8_t *frame)
{
    uint8_t i,length;
    memset(frame,0xFF,21U);
    HAL_GPIO_WritePin(GPIOB,PS2_ATT,GPIO_PIN_RESET);
    delay_us(20U);
    frame[0]=ps2_byte(0x01U);
    frame[1]=ps2_byte(0x42U);
    frame[2]=ps2_byte(0x00U);
    length=(uint8_t)(3U+2U*(frame[1]&0x0FU));
    if (length>21U) length=21U;
    if (length<5U) length=5U;
    for (i=3U;i<length;++i) frame[i]=ps2_byte(0x00U);
    HAL_GPIO_WritePin(GPIOB,PS2_ATT,GPIO_PIN_SET);
    return (uint8_t)((frame[1]==0x73U || frame[1]==0x79U) &&
        frame[2]==0x5AU);
}

static void ps2_configure(void)
{
    static const uint8_t enter[9]={1,0x43,0,1,0,0,0,0,0};
    static const uint8_t analog[9]={1,0x44,0,1,3,0,0,0,0};
    static const uint8_t leave[9]={1,0x43,0,0,0x5A,0x5A,0x5A,0x5A,0x5A};
    uint8_t frame[21];
    (void)ps2_poll(frame);
    HAL_Delay(10U);
    ps2_command(enter,9U);
    ps2_command(analog,9U);
    ps2_command(leave,9U);
}

static int32_t axis_step(uint8_t raw, int32_t maximum)
{
    int32_t value=(int32_t)raw-128;
    int32_t magnitude=(value<0)?-value:value;
    int32_t result;
    if (magnitude<=AXIS_DEADBAND) return 0;
    if (magnitude>127) magnitude=127;
    result=((magnitude-AXIS_DEADBAND)*maximum+106)/107;
    return (value<0)?-result:result;
}

static uint8_t neutral(const uint8_t *frame)
{
    uint8_t i;
    for (i=5U;i<=8U;++i) {
        int32_t value=(int32_t)frame[i]-128;
        if (value < -AXIS_DEADBAND || value > AXIS_DEADBAND) return 0U;
    }
    return 1U;
}

static void update_targets(const uint8_t *frame, uint16_t buttons)
{
    int32_t movement[SERVO_COUNT];
    uint8_t ch;
    movement[0]=axis_step(frame[7],step_us[0]);       /* LX */
    movement[1]=-axis_step(frame[8],step_us[1]);      /* LY */
    movement[2]=-axis_step(frame[6],step_us[2]);      /* RY */
    movement[3]=axis_step(frame[5],step_us[3]);       /* RX */
    movement[4]=((buttons&BTN_RIGHT)?step_us[4]:0)-
                ((buttons&BTN_LEFT)?step_us[4]:0); /* wrist roll */
    movement[5]=((buttons&BTN_R1)?step_us[5]:0)-
                ((buttons&BTN_R2)?step_us[5]:0);  /* gripper */
    for (ch=0U;ch<SERVO_COUNT;++ch) {
        int32_t value;
        if ((channel_mask()&(1U<<ch))==0U) continue;
        value=(int32_t)target_us[ch]+movement[ch]*direction[ch];
        if (value < pulse_min[ch]) value=pulse_min[ch];
        if (value > pulse_max[ch]) value=pulse_max[ch];
        target_us[ch]=(uint16_t)value;
    }
}

static void update_led(void)
{
    uint32_t period;
    if (state==ARMED) {
        if (robot_debug.pca_ok) {
            HAL_GPIO_WritePin(GPIOC,LED_PIN,GPIO_PIN_RESET);
        } else {
            HAL_GPIO_WritePin(GPIOC,LED_PIN,
                ((HAL_GetTick()/50U)&1U)?GPIO_PIN_SET:GPIO_PIN_RESET);
        }
        return;
    }
    period=(state==I2C_FAULT)?50U:(state==PAUSED)?200U:
        (state==READY)?1000U:500U;
    HAL_GPIO_WritePin(GPIOC,LED_PIN,
        ((HAL_GetTick()/period)&1U)?GPIO_PIN_SET:GPIO_PIN_RESET);
}

/* ---------- Pi UART2 (PA2 TX / PA3 RX, 115200 8N1) ---------- */
static uint16_t link_crc16(const char *s)
{
    uint16_t crc=0xFFFFU;
    uint8_t bit;
    while (*s) {
        crc ^= (uint16_t)((uint16_t)(uint8_t)*s++ << 8);
        for (bit=0U;bit<8U;++bit)
            crc=(uint16_t)((crc&0x8000U)?((crc<<1)^0x1021U):(crc<<1));
    }
    return crc;
}

static void link_init(void)
{
    GPIO_InitTypeDef gpio={0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_AFIO_REMAP_USART2_DISABLE();
    gpio.Pin=GPIO_PIN_2;
    gpio.Mode=GPIO_MODE_AF_PP;
    gpio.Speed=GPIO_SPEED_FREQ_HIGH;
    gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA,&gpio);
    gpio.Pin=GPIO_PIN_3;
    gpio.Mode=GPIO_MODE_INPUT;
    gpio.Pull=GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA,&gpio);
    USART2->CR1=0U;
    USART2->CR2=0U;
    USART2->CR3=0U;
    USART2->BRR=(HAL_RCC_GetPCLK1Freq()+LINK_BAUD/2U)/LINK_BAUD;
    (void)USART2->SR;
    (void)USART2->DR;
    HAL_NVIC_SetPriority(USART2_IRQn,2U,0U);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    USART2->CR1=USART_CR1_UE|USART_CR1_TE|USART_CR1_RE|USART_CR1_RXNEIE;
}

void USART2_IRQHandler(void)
{
    uint32_t sr=USART2->SR;
    uint8_t data;
    uint16_t next;
    if ((sr&(USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE))==0U)
        return;
    data=(uint8_t)USART2->DR;
    if ((sr&(USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE))!=0U) {
        ++link_overruns;
        link_rx_error=1U;
        return;
    }
    next=(uint16_t)((link_head+1U)&(LINK_RX_SIZE-1U));
    if (next==link_tail) {
        ++link_overruns;
        link_rx_error=1U;
        return;
    }
    link_rx[link_head]=data;
    link_head=next;
}

static void link_send(const char *payload)
{
    char wire[LINK_REPLY_SIZE+8U];
    uint32_t start;
    unsigned int i;
    int size;
    size=snprintf(wire,sizeof(wire),"%s*%04X\n",payload,
        (unsigned int)link_crc16(payload));
    if (size<0 || (unsigned int)size>=sizeof(wire)) return;
    start=HAL_GetTick();
    for (i=0U;i<(unsigned int)size;++i) {
        while ((USART2->SR&USART_SR_TXE)==0U) {
            if ((uint32_t)(HAL_GetTick()-start)>30U) return;
        }
        USART2->DR=(uint8_t)wire[i];
    }
}

static void remote_cancel(uint8_t pause)
{
    uint8_t j;
    remote_mode=0U;
    remote_pending=0U;
    remote_fast=0U;
    remote_full=0U;
    remote_pose=0U;
    for (j=0U;j<SERVO_COUNT;++j) remote_goal[j]=target_us[j];
    if (pause && output_started && state!=I2C_FAULT) state=PAUSED;
}

static uint8_t remote_gate(void)
{
    return (uint8_t)(state==ARMED && output_started &&
        robot_debug.ps2_ok && robot_debug.pca_ok &&
        (uint32_t)(HAL_GetTick()-ps2_last_ms)<80U &&
        (robot_debug.buttons&BTN_L1)!=0U &&
        (robot_debug.buttons&(BTN_SELECT|BTN_START|BTN_R1|BTN_R2|
            BTN_LEFT|BTN_RIGHT))==0U &&
        neutral((const uint8_t *)robot_debug.rx));
}

static void remote_step(void)
{
    uint8_t j;
    remote_pending=0U;
    for (j=0U;j<SERVO_COUNT;++j) {
        uint16_t limit=REMOTE_STEP_US;
        if (remote_pose) limit=REMOTE_POSE_STEP_US;
        else if (j==0U && remote_fast) limit=REMOTE_BASE_FAST_STEP_US;
        if (target_us[j]<remote_goal[j]) {
            uint16_t d=(uint16_t)(remote_goal[j]-target_us[j]);
            target_us[j]+=(d>limit)?limit:d;
        } else if (target_us[j]>remote_goal[j]) {
            uint16_t d=(uint16_t)(target_us[j]-remote_goal[j]);
            target_us[j]-=(d>limit)?limit:d;
        }
        if (target_us[j]!=remote_goal[j]) remote_pending=1U;
    }
}

static uint8_t link_number(const char *s, long low, long high, long *out)
{
    char *end;
    long v;
    if (!s || !*s) return 0U;
    errno=0;
    v=strtol(s,&end,10);
    if (errno || *end || v<low || v>high) return 0U;
    *out=v;
    return 1U;
}

/* Wire: "<sequence> <command> [args]*<CRC16-CCITT-FALSE>\n". */
static void link_command(char *line)
{
    static uint8_t cached=0U;
    static long last_seq=0L;
    static char last_request[LINK_LINE_SIZE], last_reply[LINK_REPLY_SIZE];
    char request[LINK_LINE_SIZE],reply[LINK_REPLY_SIZE];
    char *star,*p,*end,*argv[10];
    uint8_t argc=0U,j;
    unsigned long received_crc;
    long seq,joint,delta,goal,pose_vals[SERVO_COUNT];
    size_t len;
    star=strchr(line,'*');
    if (!star || strlen(star+1)!=4U) return;
    for (p=star+1;*p;++p) if (!isxdigit((unsigned char)*p)) return;
    received_crc=strtoul(star+1,&end,16);
    if (*end) return;
    *star='\0';
    if (received_crc!=(unsigned long)link_crc16(line)) return;
    len=strlen(line);
    if (!len || len>=sizeof(request)) return;
    memcpy(request,line,len+1U);
    p=line;
    while (*p) {
        while (*p==' ') ++p;
        if (!*p) break;
        if (argc>=10U) return;
        argv[argc++]=p;
        while (*p && *p!=' ') ++p;
        if (*p) *p++='\0';
    }
    if (argc<2U || !link_number(argv[0],0L,65535L,&seq)) return;
    if (cached && seq==last_seq) {
        if (!strcmp(request,last_request)) {
            if (argc==2U && !strcmp(argv[1],"STOP")) remote_cancel(1U);
            link_send(last_reply);
        }
        else {
            (void)snprintf(reply,sizeof(reply),"%ld ERR SEQUENCE",seq);
            link_send(reply);
        }
        return;
    }
    (void)snprintf(reply,sizeof(reply),"%ld ERR COMMAND",seq);
    if (argc==2U && !strcmp(argv[1],"PING")) {
        remote_last_ms=HAL_GetTick();
        (void)snprintf(reply,sizeof(reply),"%ld OK PONG",seq);
    } else if (argc==2U && !strcmp(argv[1],"CAPS")) {
        (void)snprintf(reply,sizeof(reply),
            "%ld OK CAPS fast=1 base_step_us=%u period_ms=%u jog_max_us=%ld window_us=%ld full_base=1 pose=1 pose_step_us=%u",
            seq,(unsigned int)REMOTE_BASE_FAST_STEP_US,(unsigned int)CONTROL_PERIOD_MS,
            REMOTE_JOG_MAX_US,REMOTE_WINDOW_US,(unsigned int)REMOTE_POSE_STEP_US);
    } else if (argc==2U && !strcmp(argv[1],"STATUS")) {
        remote_last_ms=HAL_GetTick();
        (void)snprintf(reply,sizeof(reply),
            "%ld OK STATUS state=%u auto=%u pending=%u ps2=%u pca=%u fast=%u full=%u "
            "j1=%u j2=%u j3=%u j4=%u j5=%u j6=%u uart_errors=%lu",
            seq,(unsigned int)state,(unsigned int)remote_mode,
            (unsigned int)remote_pending,(unsigned int)robot_debug.ps2_ok,
            (unsigned int)robot_debug.pca_ok,(unsigned int)remote_fast,(unsigned int)remote_full,
            (unsigned int)target_us[0],(unsigned int)target_us[1],
            (unsigned int)target_us[2],(unsigned int)target_us[3],
            (unsigned int)target_us[4],(unsigned int)target_us[5],
            (unsigned long)link_overruns);
    } else if (argc==2U && !strcmp(argv[1],"STOP")) {
        remote_cancel(1U);
        (void)snprintf(reply,sizeof(reply),"%ld OK STOP",seq);
    } else if (argc==2U && !strcmp(argv[1],"MANUAL")) {
        remote_cancel(1U);
        (void)snprintf(reply,sizeof(reply),"%ld OK MANUAL",seq);
    } else if (argc==2U && (!strcmp(argv[1],"AUTO") || !strcmp(argv[1],"AUTOFAST") || !strcmp(argv[1],"AUTOFASTFULL"))) {
        if (remote_mode) {
            (void)snprintf(reply,sizeof(reply),"%ld ERR ALREADY_AUTO",seq);
        } else if (!remote_gate() || channel_mask()==0U) {
            (void)snprintf(reply,sizeof(reply),"%ld ERR HOLD_L1_ARM_NEUTRAL",seq);
        } else {
            for (j=0U;j<SERVO_COUNT;++j)
                remote_anchor[j]=remote_goal[j]=target_us[j];
            remote_pending=0U;
            remote_last_ms=HAL_GetTick();
            remote_mode=1U;
            remote_pose=0U;
            remote_full=(uint8_t)(!strcmp(argv[1],"AUTOFASTFULL"));
            remote_fast=(uint8_t)(remote_full || !strcmp(argv[1],"AUTOFAST"));
            (void)snprintf(reply,sizeof(reply),"%ld OK %s",seq,remote_full?"AUTOFASTFULL":(remote_fast?"AUTOFAST":"AUTO"));
        }
    } else if (argc==3U && !strcmp(argv[1],"BASE")) {
        if (!link_number(argv[2],500L,2500L,&goal)) {
            (void)snprintf(reply,sizeof(reply),"%ld ERR ARGUMENT",seq);
        } else if (!remote_mode || !remote_full || !remote_gate()) {
            remote_cancel(1U);
            (void)snprintf(reply,sizeof(reply),"%ld ERR NOT_ENABLED",seq);
        } else if ((uint32_t)(HAL_GetTick()-remote_last_ms)>=REMOTE_TIMEOUT_MS) {
            remote_cancel(1U);
            (void)snprintf(reply,sizeof(reply),"%ld ERR TIMEOUT",seq);
        } else if ((channel_mask()&1U)==0U ||
                   goal<(long)pulse_min[0] || goal>(long)pulse_max[0]) {
            (void)snprintf(reply,sizeof(reply),"%ld ERR LIMIT",seq);
        } else {
            remote_last_ms=HAL_GetTick();
            remote_pose=0U;
            remote_goal[0]=(uint16_t)goal;
            remote_pending=0U;
            for (j=0U;j<SERVO_COUNT;++j)
                if (target_us[j]!=remote_goal[j]) remote_pending=1U;
            (void)snprintf(reply,sizeof(reply),"%ld OK BASE target=%ld",seq,goal);
        }
    } else if (argc==8U && !strcmp(argv[1],"POSE")) {
        /* Smooth 6-joint absolute target (500..2500 us) for calibrated pick-and-place. */
        uint8_t ok_args=1U;
        for (j=0U;j<SERVO_COUNT;++j) {
            if (!link_number(argv[2U+j],(long)pulse_min[j],(long)pulse_max[j],&pose_vals[j])) {
                ok_args=0U;
                break;
            }
        }
        if (!ok_args) {
            (void)snprintf(reply,sizeof(reply),"%ld ERR ARGUMENT",seq);
        } else if (!remote_mode || !remote_full || !remote_gate()) {
            remote_cancel(1U);
            (void)snprintf(reply,sizeof(reply),"%ld ERR NOT_ENABLED",seq);
        } else if ((uint32_t)(HAL_GetTick()-remote_last_ms)>=REMOTE_TIMEOUT_MS) {
            remote_cancel(1U);
            (void)snprintf(reply,sizeof(reply),"%ld ERR TIMEOUT",seq);
        } else {
            remote_last_ms=HAL_GetTick();
            remote_pose=1U;
            remote_pending=0U;
            for (j=0U;j<SERVO_COUNT;++j) {
                if ((channel_mask()&(1U<<j))!=0U)
                    remote_goal[j]=(uint16_t)pose_vals[j];
                if (target_us[j]!=remote_goal[j]) remote_pending=1U;
            }
            (void)snprintf(reply,sizeof(reply),"%ld OK POSE pending=%u",seq,(unsigned int)remote_pending);
        }
    } else if (argc==4U && !strcmp(argv[1],"JOG")) {
        if (!link_number(argv[2],1L,(long)SERVO_COUNT,&joint) ||
            !link_number(argv[3],-REMOTE_JOG_MAX_US,REMOTE_JOG_MAX_US,&delta) ||
            delta==0L) {
            (void)snprintf(reply,sizeof(reply),"%ld ERR ARGUMENT",seq);
        } else if (!remote_mode || !remote_gate()) {
            remote_cancel(1U);
            (void)snprintf(reply,sizeof(reply),"%ld ERR NOT_ENABLED",seq);
        } else if ((uint32_t)(HAL_GetTick()-remote_last_ms)>=REMOTE_TIMEOUT_MS) {
            remote_cancel(1U);
            (void)snprintf(reply,sizeof(reply),"%ld ERR TIMEOUT",seq);
        } else if (remote_pending) {
            (void)snprintf(reply,sizeof(reply),"%ld ERR BUSY",seq);
        } else {
            j=(uint8_t)(joint-1L);
            goal=(long)target_us[j]+delta;
            if ((channel_mask()&(1U<<j))==0U ||
                goal<(long)pulse_min[j] || goal>(long)pulse_max[j] ||
                goal<(long)remote_anchor[j]-REMOTE_WINDOW_US ||
                goal>(long)remote_anchor[j]+REMOTE_WINDOW_US) {
                (void)snprintf(reply,sizeof(reply),"%ld ERR LIMIT",seq);
            } else {
                remote_last_ms=HAL_GetTick();
                remote_pose=0U;
                remote_goal[j]=(uint16_t)goal;
                remote_pending=1U;
                (void)snprintf(reply,sizeof(reply),
                    "%ld OK JOG joint=%ld target=%ld",seq,joint,goal);
            }
        }
    }
    cached=1U;
    last_seq=seq;
    memcpy(last_request,request,len+1U);
    (void)snprintf(last_reply,sizeof(last_reply),"%s",reply);
    link_send(reply);
}

static void link_service(void)
{
    static char line[LINK_LINE_SIZE];
    static uint16_t used=0U;
    static uint8_t discard=0U;
    uint8_t c;
    uint16_t budget=128U;
    if (link_rx_error) {
        __disable_irq();
        link_tail=link_head;
        link_rx_error=0U;
        __enable_irq();
        used=0U;
        discard=1U;
        if (remote_mode) remote_cancel(1U);
    }
    if (remote_mode &&
        (uint32_t)(HAL_GetTick()-remote_last_ms)>=REMOTE_TIMEOUT_MS)
        remote_cancel(1U);
    while (link_tail!=link_head && budget--) {
        c=link_rx[link_tail];
        link_tail=(uint16_t)((link_tail+1U)&(LINK_RX_SIZE-1U));
        if (c=='\n') {
            if (!discard && used) {
                line[used]='\0';
                link_command(line);
            }
            used=0U;
            discard=0U;
        } else if (c=='\r') {
        } else if (c<32U || c>126U || used>=LINK_LINE_SIZE-1U) {
            discard=1U;
            used=0U;
        } else if (!discard) {
            line[used++]=(char)c;
        }
    }
}

static void process_frame(const uint8_t *frame, uint8_t valid)
{
    uint8_t ch;
    uint16_t buttons,pressed;
    uint16_t saved_targets[SERVO_COUNT];
    if (state==I2C_FAULT) return;
    for (ch=0U;ch<21U;++ch) robot_debug.rx[ch]=frame[ch];
    robot_debug.id=frame[1];
    robot_debug.ps2_ok=valid;
    if (!valid) {
        ++robot_debug.bad_frames;
        remote_cancel(0U);
        state=output_started?PAUSED:WAIT_PS2;
        have_previous=0U;
        return;
    }
    ps2_last_ms=HAL_GetTick();
    ++robot_debug.good_frames;
    buttons=(uint16_t)~((uint16_t)frame[3]|((uint16_t)frame[4]<<8));
    robot_debug.buttons=buttons;
    robot_debug.rx_axis=frame[5]; robot_debug.ry=frame[6];
    robot_debug.lx=frame[7]; robot_debug.ly=frame[8];
    pressed=have_previous?(uint16_t)(buttons & (uint16_t)~previous_buttons):0U;
    previous_buttons=buttons;
    have_previous=1U;
    if (state==WAIT_PS2) state=READY;
    if ((buttons&BTN_SELECT)!=0U) {
        remote_cancel(0U);
        state=output_started?PAUSED:READY;
    } else if ((pressed&BTN_START)!=0U && state!=ARMED &&
               neutral(frame) &&
               (buttons&(BTN_L1|BTN_R1|BTN_R2|BTN_LEFT|BTN_RIGHT))==0U) {
        if (channel_mask()!=0U && pca_send_targets()) {
            HAL_GPIO_WritePin(GPIOB,PCA_OE,GPIO_PIN_RESET);
            output_started=1U;
            state=ARMED;
        }
    } else if (state==ARMED) {
        for (ch=0U;ch<SERVO_COUNT;++ch) saved_targets[ch]=target_us[ch];
        if (remote_mode) {
            if (!remote_gate() ||
                (uint32_t)(HAL_GetTick()-remote_last_ms)>=REMOTE_TIMEOUT_MS) {
                remote_cancel(1U);
            } else {
                remote_step();
            }
        } else if ((buttons&BTN_L1)!=0U) update_targets(frame,buttons);
        if (!pca_send_targets()) {
            for (ch=0U;ch<SERVO_COUNT;++ch) target_us[ch]=saved_targets[ch];
            if (remote_mode) remote_cancel(1U);
        }
    }
    for (ch=0U;ch<SERVO_COUNT;++ch) robot_debug.pulse_us[ch]=target_us[ch];
}

int main(void)
{
    uint8_t frame[21],valid,ch;
    uint32_t next_poll,last_config=0U;
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    link_init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    for (ch=0U;ch<SERVO_COUNT;++ch) target_us[ch]=pulse_home[ch];
    robot_debug.enabled_mask=channel_mask();
    if (pca_init()) {
        HAL_Delay(500U);
        ps2_configure();
    }
    next_poll=HAL_GetTick();
    while (1) {
        link_service();
        update_led();
        robot_debug.tick_ms=HAL_GetTick();
        robot_debug.state=(uint8_t)state;
        if (state==I2C_FAULT) { HAL_Delay(1U); continue; }
        if ((uint32_t)(HAL_GetTick()-next_poll)<CONTROL_PERIOD_MS) continue;
        next_poll=HAL_GetTick();
        valid=ps2_poll(frame);
        process_frame(frame,valid);
        if (!valid && (uint32_t)(HAL_GetTick()-last_config)>=1000U) {
            last_config=HAL_GetTick();
            ps2_configure();
        }
    }
}

/* HSI 8 MHz / 2 * 16 = 64 MHz. */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc={0};
    RCC_ClkInitTypeDef clock={0};
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSI;
    osc.HSIState=RCC_HSI_ON;
    osc.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState=RCC_PLL_ON;
    osc.PLL.PLLSource=RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL=RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc)!=HAL_OK) Error_Handler();
    clock.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|
        RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    clock.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider=RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider=RCC_HCLK_DIV2;
    clock.APB2CLKDivider=RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clock,FLASH_LATENCY_2)!=HAL_OK) Error_Handler();
}

static void MX_I2C1_Init(void)
{
    hi2c1.Instance=I2C1;
    hi2c1.Init.ClockSpeed=100000U;
    hi2c1.Init.DutyCycle=I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1=0U;
    hi2c1.Init.AddressingMode=I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode=I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2=0U;
    hi2c1.Init.GeneralCallMode=I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode=I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1)!=HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio={0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB,PCA_OE|PS2_ATT|PS2_CLK|PS2_CMD,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC,LED_PIN,GPIO_PIN_SET);
    gpio.Pin=PCA_OE|PS2_ATT|PS2_CLK|PS2_CMD;
    gpio.Mode=GPIO_MODE_OUTPUT_PP;
    gpio.Pull=GPIO_NOPULL;
    gpio.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB,&gpio);
    gpio.Pin=PS2_DAT;
    gpio.Mode=GPIO_MODE_INPUT;
    gpio.Pull=GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB,&gpio);
    gpio.Pin=LED_PIN;
    gpio.Mode=GPIO_MODE_OUTPUT_PP;
    gpio.Speed=GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC,&gpio);
}

void Error_Handler(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    oe_disable();
    while (1) {
        HAL_GPIO_TogglePin(GPIOC,LED_PIN);
        HAL_Delay(50U);
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line)
{
    (void)file; (void)line;
    Error_Handler();
}
#endif
