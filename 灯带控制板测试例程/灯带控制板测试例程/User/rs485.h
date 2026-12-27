#ifndef __RS485_H
#define __RS485_H

#include "stm32f10x.h"

/* 485 硬件连接（见原理图）：
 *   PA2 / USART2_TX  -> MAX3485 DI  (485_DI)
 *   PA3 / USART2_RX  <- MAX3485 RO  (485_RO)
 *   PB10             -> MAX3485 DE & /RE 短接 (485_DE_RE)
 *      PB10 = 0 : 接收使能（默认）
 *      PB10 = 1 : 发送使能
 */

#define RS485_DEFAULT_BAUD   460800u

void    RS485_Init(uint32_t baud);
void    RS485_Send(const uint8_t *buf, uint16_t len);
uint8_t RS485_GetByte(uint8_t *b);   /* 返回 1=取到一字节，0=无数据 */
uint32_t RS485_RxCount(void);        /* 累计收到的字节数（诊断用，ISR 里自增） */

#endif
