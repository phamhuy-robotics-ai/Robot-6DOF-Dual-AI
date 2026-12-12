/*
 * PS2 -> STM32F103C8T6 CONNECTION TEST ONLY.
 * Replace Core/Src/main.c in the existing STM32CubeF1 project.
 * Retain main.h, HAL MSP, IRQ and startup files. No SPI2 initialization.
 *
 * Receiver: ATT PB12, CLK PB13, DATA PB14, CMD PB15.
 * Receiver VCC: its specified 5 V supply, with GND common to STM32.
 * PB14 is input floating; do not enable an internal pull for 5 V DATA.
 * PB0 drives PCA OE HIGH, but physically disconnect servo power for this test.
 *
 * PC13 (active low): solid after 5 consecutive valid ANALOG polls.
 * Digital reply only: 200 ms per LED state. No valid reply: 500 ms per state.
 * LED indicates protocol reception, NOT servo arming or verified radio state.
 *
 * Watch robot_debug:
 *   ps2_ok = recognized digital/analog packet; analog_ok = valid analog packet.
 *   link_status: 0 no reply, 1 digital, 2 analog, 3 config, 4 malformed.
 *   start_held and start_presses test START independently of any robot state.
 *   rx[] is raw data; lx/ly/rx_axis/ry update only on valid analog packets.
 *   data_low_samples=0 over many polls means no low DATA bit was observed.
 *
 * PS2X reference: github.com/madsci1016/Arduino-PS2X (protocol/bit ordering).
 * This file does not enable any servo output or use I2C communication.
 */
#include "main.h"
#include <stdint.h>
#include <string.h>

#define PS2_ATT GPIO_PIN_12
#define PS2_CLK GPIO_PIN_13
#define PS2_DAT GPIO_PIN_14
#define PS2_CMD GPIO_PIN_15
#define PCA_OE  GPIO_PIN_0
#define LED_PIN GPIO_PIN_13

#define POLL_MS 20U
#define RETRY_MS 600U
#define START_MASK 0x0008U
#define STABLE_ANALOG_FRAMES 5U
#define TEST_FIRMWARE_ID 0x50533201U

/* Retained only for compatibility with a project IRQ file declaring hi2c1.
 * I2C is never initialized or used by this diagnostic. */
I2C_HandleTypeDef hi2c1;

typedef struct {
    uint32_t firmware_id;
    uint32_t tick_ms;
    uint32_t polls;
    uint32_t good_frames;
    uint32_t bad_frames;
    uint32_t analog_frames;
    uint32_t start_presses;
    uint32_t config_attempts;
    uint32_t data_low_samples;
    uint32_t data_high_samples;
    uint32_t gpio_crh;
    uint16_t buttons;                  /* pressed = 1 */
    uint8_t rx[21];
    uint8_t id;
    uint8_t ps2_ok;
    uint8_t analog_ok;
    uint8_t link_status;
    uint8_t state;                     /* mirror of link_status, NOT robot state */
    uint8_t start_held;
    uint8_t lx,ly,rx_axis,ry;           /* last VALID analog axes */
    uint8_t analog_streak;
    uint8_t clock_us;                  /* low phase duration */
    uint8_t config_phase;
} Ps2Debug;

volatile Ps2Debug robot_debug;
static uint8_t clock_us=8U;
static uint8_t config_phase=0U;
static uint8_t bad_streak=0U;
static uint8_t have_buttons=0U;
static uint16_t previous_buttons=0U;

void SystemClock_Config(void);
void Error_Handler(void);

static void delay_us(uint32_t us)
{
    uint32_t begin=DWT->CYCCNT;
    uint32_t cycles=us*(SystemCoreClock/1000000U);
    while ((uint32_t)(DWT->CYCCNT-begin)<cycles) { }
}

static void idle_bus(void)
{
    HAL_GPIO_WritePin(GPIOB,PS2_ATT|PS2_CLK|PS2_CMD,GPIO_PIN_SET);
}

static uint8_t transfer_byte(uint8_t command)
{
    uint8_t bit,result=0U;
    for (bit=0U;bit<8U;++bit) {
        /* CMD must already be stable before the falling CLK edge.
         * This matches the order used by the PS2X Uno implementation. */
        HAL_GPIO_WritePin(GPIOB,PS2_CMD,
            (command&(1U<<bit))?GPIO_PIN_SET:GPIO_PIN_RESET);
        delay_us(2U);
        HAL_GPIO_WritePin(GPIOB,PS2_CLK,GPIO_PIN_RESET);
        delay_us(clock_us);
        if (HAL_GPIO_ReadPin(GPIOB,PS2_DAT)==GPIO_PIN_SET) {
            result|=(uint8_t)(1U<<bit);
            ++robot_debug.data_high_samples;
        } else ++robot_debug.data_low_samples;
        HAL_GPIO_WritePin(GPIOB,PS2_CLK,GPIO_PIN_SET);
        delay_us(4U);
    }
    HAL_GPIO_WritePin(GPIOB,PS2_CMD,GPIO_PIN_SET);
    delay_us(20U);
    return result;
}

static void select_bus(void)
{
    idle_bus();
    delay_us(20U);
    HAL_GPIO_WritePin(GPIOB,PS2_ATT,GPIO_PIN_RESET);
    delay_us(20U);
}

static void poll_receiver(uint8_t frame[21])
{
    uint8_t i,length;
    memset(frame,0xFF,21U);
    select_bus();
    frame[0]=transfer_byte(0x01U);
    frame[1]=transfer_byte(0x42U);
    frame[2]=transfer_byte(0U);
    length=(frame[1]==0x79U)?21U:9U;
    for (i=3U;i<length;++i) frame[i]=transfer_byte(0U);
    idle_bus();
}

static void send_config(const uint8_t *bytes,uint8_t count)
{
    uint8_t i;
    select_bus();
    for (i=0U;i<count;++i) (void)transfer_byte(bytes[i]);
    idle_bus();
}

/* Configuration steps are spaced by the 20 ms scheduler.
 * No busy loop waits for a missing controller to connect. */
static void configuration_step(void)
{
    static const uint8_t enter[5]={1U,0x43U,0U,1U,0U};
    static const uint8_t analog[9]={1U,0x44U,0U,1U,3U,0U,0U,0U,0U};
    static const uint8_t leave[9]={1U,0x43U,0U,0U,0x5AU,0x5AU,0x5AU,0x5AU,0x5AU};
    if (config_phase==1U) {
        send_config(enter,5U);
        config_phase=2U;
    } else if (config_phase==2U) {
        send_config(analog,9U);
        config_phase=3U;
    } else if (config_phase==3U) {
        send_config(leave,9U);
        config_phase=0U;
        bad_streak=0U;
    }
}

static void process_packet(const uint8_t frame[21])
{
    uint8_t i,status;
    uint16_t buttons;
    ++robot_debug.polls;
    for (i=0U;i<21U;++i) robot_debug.rx[i]=frame[i];
    robot_debug.id=frame[1];
    if (frame[2]==0x5AU && (frame[1]==0x73U || frame[1]==0x79U)) status=2U;
    else if (frame[2]==0x5AU && (frame[1]==0x41U || frame[1]==0x42U)) status=1U;
    else if (frame[2]==0x5AU && frame[1]==0xF3U) status=3U;
    else if (frame[1]==0xFFU && frame[2]==0xFFU) status=0U;
    else status=4U;
    robot_debug.link_status=status;
    robot_debug.state=status;
    robot_debug.ps2_ok=(uint8_t)(status==1U || status==2U);
    robot_debug.analog_ok=(uint8_t)(status==2U);
    if (status==2U) {
        ++robot_debug.analog_frames;
        if (robot_debug.analog_streak<STABLE_ANALOG_FRAMES)
            ++robot_debug.analog_streak;
        robot_debug.rx_axis=frame[5];
        robot_debug.ry=frame[6];
        robot_debug.lx=frame[7];
        robot_debug.ly=frame[8];
        bad_streak=0U;
    } else {
        robot_debug.analog_streak=0U;
        if (bad_streak<255U) ++bad_streak;
    }
    if (robot_debug.ps2_ok) {
        ++robot_debug.good_frames;
        buttons=(uint16_t)~((uint16_t)frame[3]|((uint16_t)frame[4]<<8));
        robot_debug.buttons=buttons;
        robot_debug.start_held=(uint8_t)((buttons&START_MASK)!=0U);
        if (have_buttons && (buttons&START_MASK)!=0U &&
            (previous_buttons&START_MASK)==0U) ++robot_debug.start_presses;
        previous_buttons=buttons;
        have_buttons=1U;
    } else {
        ++robot_debug.bad_frames;
        robot_debug.buttons=0U;
        robot_debug.start_held=0U;
        have_buttons=0U;
    }
}

static void update_led(void)
{
    uint32_t period;
    if (robot_debug.analog_ok &&
        robot_debug.analog_streak>=STABLE_ANALOG_FRAMES) {
        HAL_GPIO_WritePin(GPIOC,LED_PIN,GPIO_PIN_RESET);
        return;
    }
    period=(robot_debug.link_status==1U)?200U:500U;
    HAL_GPIO_WritePin(GPIOC,LED_PIN,
        ((HAL_GetTick()/period)&1U)?GPIO_PIN_SET:GPIO_PIN_RESET);
}

static void gpio_init(void)
{
    GPIO_InitTypeDef gpio={0};
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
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
    HAL_GPIO_Init(GPIOC,&gpio);
}

int main(void)
{
    uint8_t frame[21];
    uint32_t next_poll,last_config=0U;
    static const uint8_t clocks[3]={8U,12U,20U};
    HAL_Init();
    SystemClock_Config();
    gpio_init();
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0U;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    robot_debug.firmware_id=TEST_FIRMWARE_ID;
    robot_debug.id=0xFFU;
    memset((void *)robot_debug.rx,0xFF,sizeof(robot_debug.rx));
    robot_debug.lx=128U; robot_debug.ly=128U;
    robot_debug.rx_axis=128U; robot_debug.ry=128U;
    HAL_Delay(1000U);
    next_poll=HAL_GetTick();
    for (;;) {
        robot_debug.tick_ms=HAL_GetTick();
        robot_debug.gpio_crh=GPIOB->CRH;
        robot_debug.clock_us=clock_us;
        robot_debug.config_phase=config_phase;
        update_led();
        if ((uint32_t)(HAL_GetTick()-next_poll)<POLL_MS) continue;
        next_poll=HAL_GetTick();
        if (config_phase!=0U) {
            configuration_step();
            continue;
        }
        poll_receiver(frame);
        process_packet(frame);
        if (!robot_debug.analog_ok && bad_streak>=3U &&
            (uint32_t)(HAL_GetTick()-last_config)>=RETRY_MS) {
            last_config=HAL_GetTick();
            clock_us=clocks[robot_debug.config_attempts%3U];
            ++robot_debug.config_attempts;
            config_phase=1U;
            have_buttons=0U;
        }
    }
}

/* Same 64 MHz internal HSI clock as the user's existing firmware. */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc={0};
    RCC_ClkInitTypeDef clk={0};
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSI;
    osc.HSIState=RCC_HSI_ON;
    osc.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState=RCC_PLL_ON;
    osc.PLL.PLLSource=RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL=RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc)!=HAL_OK) Error_Handler();
    clk.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|
                  RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider=RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider=RCC_HCLK_DIV2;
    clk.APB2CLKDivider=RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_2)!=HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    gpio_init();
    for (;;) {
        HAL_GPIO_TogglePin(GPIOC,LED_PIN);
        HAL_Delay(50U);
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line)
{
    (void)file;
    (void)line;
    Error_Handler();
}
#endif

