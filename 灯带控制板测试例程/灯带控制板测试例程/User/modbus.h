#ifndef __MODBUS_H
#define __MODBUS_H

#include "stm32f10x.h"

/* Modbus RTU 从机（跑在 RS485 / USART2 上，波特率由 rs485 决定）
 *
 * 保持寄存器映射（地址从 0 开始；Modbus Poll 里 40001 = 地址 0）：
 *   地址  名称    R/W  说明
 *    0    颜色    RW   1~64（1红 2绿 3蓝 4白 5冰蓝，6~64为扩展色板）
 *    1    亮度    RW   0 ~ 100
 *    2    灯数    RW   1 ~ WS2812_MAX_LEDS
 *    3    呼吸    RW   0 关 / 1 开（开呼吸强制冰蓝色）
 *    4    版本    RO   固定 0x0200
 *    5    地址    RO   本机 485 地址（拨码 + 1）
 *
 * 支持功能码：0x03 读保持寄存器、0x06 写单个、0x10 写多个；广播地址 0 写生效但不回应。
 * 从机地址 = 拨码值 + 1（1~32），可在运行时用 Modbus_SetSlaveAddr 改。
 */

#define MB_COLOR_MAX    64u
#define MB_REG_COLOR    0
#define MB_REG_BRIGHT   1
#define MB_REG_LEDS     2
#define MB_REG_BREATH   3
#define MB_REG_VERSION  4
#define MB_REG_ADDR     5
#define MB_REG_COUNT    6

/* 写寄存器回调：寄存器被主机改写时调用（含广播写入），main 里用它同步灯效 */
typedef void (*MB_WriteHook)(uint16_t reg, uint16_t value);

void     Modbus_Init(uint8_t slave_addr, MB_WriteHook hook);
void     Modbus_SetSlaveAddr(uint8_t addr);
void     Modbus_Process(void);          /* 主循环反复调用，非阻塞 */
uint16_t Modbus_GetReg(uint16_t reg);   /* 读当前寄存器值（越界返回 0） */
uint8_t  Modbus_SetReg(uint16_t reg, uint16_t value); /* 本地写寄存器，1=成功，0=地址或值非法 */

#endif
