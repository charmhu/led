#ifndef __WS2812_H
#define __WS2812_H

#include "stm32f10x.h"

/* 单帧最多驱动的灯数（每灯 24bit，RAM 占用 = 灯数*24*2 字节 + 复位槽）
 * 100 灯时 DMA 缓冲约 4.9KB，STM32F103C8 的 20KB RAM 足够 */
#define WS2812_MAX_LEDS     100

/* 时基：72MHz / (PSC+1=1) / (ARR+1=90) = 800kHz，位周期 1.25us
 * CCR = 25  -> 高电平 25/90 * 1.25us = 0.35us  编码 0
 * CCR = 50  -> 高电平 50/90 * 1.25us = 0.69us  编码 1
 * 两个值都在 WS2812B 手册容差内（T0H 0.4±0.15us，T1H 0.8±0.15us） */
#define WS2812_CCR_ZERO     25u
#define WS2812_CCR_ONE      50u

/* 帧尾复位低电平：120 个周期 * 1.25us = 150us，满足 >50us 要求 */
#define WS2812_RESET_SLOTS  120u

void    WS2812_Init(void);
uint8_t WS2812_Send(const uint8_t *grb, uint16_t leds);

#endif
