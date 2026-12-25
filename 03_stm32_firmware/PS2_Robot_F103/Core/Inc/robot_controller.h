/**
 * @file    robot_controller.h
 * @brief   Tang dieu khien chuyen dong 6-DOF, bao ve an toan va giai ma giao thuc lenh UART2/PS2.
 */
#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

#include "bsp_board.h"

/* Khoi tao toan bo tang dieu khien Robot (PCA9685 + PS2 + trang thai 6 khop) */
void Robot_Init(I2C_HandleTypeDef *hi2c);

/* Cap nhat LED trang thai PC13 & kiem tra dinh ky PCA9685 (tu phuc hoi khi sut ap) */
void Robot_BackgroundTasks(void);

/* Chu ky dieu khien thoi gian thuc 50 Hz (20 ms): doc PS2, noi suy goc muot, watchdog an toan */
void Robot_Tick50Hz(void);

/* Giai ma va thuc thi 1 dong lenh ASCII nhan tu Pi 5 qua UART2 */
void Robot_HandleUARTLine(char *line);

#endif /* ROBOT_CONTROLLER_H */
