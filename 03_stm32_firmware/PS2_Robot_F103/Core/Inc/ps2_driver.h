/**
 * @file    ps2_driver.h
 * @brief   Thu vien giao tiep tay cam khong day PS2 bang giao thuc SPI mem (Sony Mode 3, ~31 kHz).
 */
#ifndef PS2_DRIVER_H
#define PS2_DRIVER_H

#include "bsp_board.h"

/* Trang thai goi tin tra ve cua ham PS2_Poll */
#define PS2_POLL_NONE      0U
#define PS2_POLL_DIGITAL   1U
#define PS2_POLL_ANALOG    2U

#define PS2_AXIS_DEADBAND  26

/* Ma bit cua 16 nut bam tren tay cam PS2 */
#define PS2_BTN_SELECT     0x0001U
#define PS2_BTN_START      0x0008U
#define PS2_BTN_UP         0x0010U
#define PS2_BTN_RIGHT      0x0020U
#define PS2_BTN_DOWN       0x0040U
#define PS2_BTN_LEFT       0x0080U
#define PS2_BTN_L2         0x0100U
#define PS2_BTN_R2         0x0200U
#define PS2_BTN_L1         0x0400U
#define PS2_BTN_R1         0x0800U
#define PS2_BTN_TRIANGLE   0x1000U
#define PS2_BTN_CIRCLE     0x2000U
#define PS2_BTN_CROSS      0x4000U
#define PS2_BTN_SQUARE     0x8000U

/* Cau hinh tay cam PS2 vao che do Analog (0x73) */
void PS2_Configure(void);

/* Doc 1 khung du lieu 21 byte tu tay cam; tra ve PS2_POLL_NONE / DIGITAL / ANALOG */
uint8_t PS2_Poll(uint8_t *frame);

/* Chuyen gia tri can analog [0..255] sang buoc goc xoay [-max_step..+max_step] co vung chet */
int16_t PS2_AxisToStepDeg(uint8_t raw, int16_t center, int16_t max_step);

/* Lay 9 byte tho gan nhat de phuc vu lenh chan doan PS2DBG */
const uint8_t *PS2_GetLastRaw(void);

#endif /* PS2_DRIVER_H */
