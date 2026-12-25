/**
 * @file    uart_link.h
 * @brief   Thu vien giao tiep UART2 (PA2 TX / PA3 RX, 115200 8N1) dung ngat RX + Ring Buffer 256 byte.
 *          Ket noi truc tiep voi Raspberry Pi 5 (/dev/ttyAMA0).
 */
#ifndef UART_LINK_H
#define UART_LINK_H

#include "bsp_board.h"

#define UART_LINK_BAUD       115200U
#define UART_LINK_RX_SIZE    256U     /* Bat buoc la luy thua cua 2 cho Ring Buffer */
#define UART_LINK_LINE_SIZE  96U

typedef void (*UARTLink_LineCallback_t)(char *line);

/* Khoi tao GPIO PA2/PA3, thanh ghi USART2 115200 8N1 va ngat nhan RXNE */
void UARTLink_Init(void);

/* Gui chuoi ASCII ra UART2 (co timeout chong treo) */
void UARTLink_Send(const char *str);

/* Rut du lieu tu Ring Buffer, ghep thanh tung dong '\n' va goi ham xu ly callback */
void UARTLink_Service(UARTLink_LineCallback_t on_line);

#endif /* UART_LINK_H */
