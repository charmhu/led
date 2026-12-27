#include "modbus.h"
#include "rs485.h"
#include "ws2812.h"

/* ------------------------------ 微秒时基（TIM3，1us/tick） ------------------------------ */

static void us_timer_init(void)
{
	TIM_TimeBaseInitTypeDef tb;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	/* APB1=36MHz，但 TIM3 时钟 = APB1 x 2 = 72MHz；/72 -> 1MHz = 1us */
	tb.TIM_Prescaler         = 72 - 1;
	tb.TIM_CounterMode       = TIM_CounterMode_Up;
	tb.TIM_Period            = 0xFFFF;
	tb.TIM_ClockDivision     = TIM_CKD_DIV1;
	tb.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM3, &tb);
	TIM_Cmd(TIM3, ENABLE);
}

static uint16_t us_now(void)
{
	return TIM_GetCounter(TIM3);   /* 16 位自然回绕，差值运算正确 */
}

/* ------------------------------ CRC16 (Modbus) ------------------------------ */
/* 多项式 0x8005（反转后 0xA001），初值 0xFFFF，结果低字节在前发送 */
uint16_t MB_CRC16(const uint8_t *data, uint16_t len)
{
	uint16_t crc = 0xFFFF;
	uint16_t i;
	uint8_t  b;

	for (i = 0; i < len; i++)
	{
		crc ^= data[i];
		for (b = 0; b < 8u; b++)
		{
			if (crc & 0x0001u) { crc = (crc >> 1) ^ 0xA001u; }
			else               { crc = crc >> 1; }
		}
	}
	return crc;
}

/* ------------------------------ 寄存器 ------------------------------ */

static uint16_t     s_regs[MB_REG_COUNT] = { 5u, 100u, 100u, 1u, 0x0200u, 1u };
static uint8_t      s_addr = 1;
static MB_WriteHook s_hook = 0;

uint16_t Modbus_GetReg(uint16_t reg)
{
	return (reg < MB_REG_COUNT) ? s_regs[reg] : 0u;
}

void Modbus_SetSlaveAddr(uint8_t addr)
{
	s_addr = addr;
	s_regs[MB_REG_ADDR] = addr;
}

void Modbus_Init(uint8_t slave_addr, MB_WriteHook hook)
{
	s_hook = hook;
	Modbus_SetSlaveAddr(slave_addr);
	us_timer_init();
}

/* ------------------------------ 帧缓冲 ------------------------------ */

#define MB_BUF_SIZE   256u
/* 460800 下 3.5 字符约 84us，适当放宽以兼容 USB-485 模块的字节间隔 */
#define MB_FRAME_GAP_US   500u

static uint8_t  s_buf[MB_BUF_SIZE];
static uint16_t s_len = 0;
static uint16_t s_last_us = 0;

static void mb_reset(void) { s_len = 0; }

static void mb_send(const uint8_t *data, uint8_t len)
{
	RS485_Send(data, len);
}

/* ------------------------------ 异常响应 ------------------------------ */

static void mb_exception(uint8_t func, uint8_t code)
{
	uint8_t r[5];
	uint16_t crc;
	r[0] = s_addr;
	r[1] = (uint8_t)(func | 0x80);
	r[2] = code;
	crc = MB_CRC16(r, 3);
	r[3] = (uint8_t)(crc & 0xFF);
	r[4] = (uint8_t)(crc >> 8);
	mb_send(r, 5);
}

/* ------------------------------ 功能码 0x03 读保持寄存器 ------------------------------ */

static void mb_read_holding(uint8_t broadcast)
{
	uint16_t start, qty, i;
	uint8_t  r[64];
	uint8_t  n = 0;
	uint16_t crc;

	if (broadcast) { return; }            /* 广播不支持读 */
	if (s_len != 8) { mb_exception(0x03, 0x03); return; }   /* 非法数据值 */

	start = ((uint16_t)s_buf[2] << 8) | s_buf[3];
	qty   = ((uint16_t)s_buf[4] << 8) | s_buf[5];

	if (qty < 1u || qty > 125u) { mb_exception(0x03, 0x03); return; }
	if ((uint32_t)start + (uint32_t)qty > MB_REG_COUNT) { mb_exception(0x03, 0x02); return; }  /* 非法地址 */

	r[n++] = s_addr;
	r[n++] = 0x03;
	r[n++] = (uint8_t)(qty * 2u);
	for (i = 0; i < qty; i++)
	{
		uint16_t v = s_regs[start + i];
		r[n++] = (uint8_t)(v >> 8);
		r[n++] = (uint8_t)(v & 0xFF);
	}
	crc = MB_CRC16(r, n);
	r[n++] = (uint8_t)(crc & 0xFF);
	r[n++] = (uint8_t)(crc >> 8);
	mb_send(r, n);
}

/* ------------------------------ 寄存器写入与校验 ------------------------------ */

static uint8_t mb_write_error(uint16_t reg, uint16_t val)
{
	if (reg >= MB_REG_COUNT || reg == MB_REG_VERSION || reg == MB_REG_ADDR)
	{
		return 0x02u;   /* 非法地址或只读寄存器 */
	}

	switch (reg)
	{
		case MB_REG_COLOR:  return (val >= 1u && val <= MB_COLOR_MAX) ? 0u : 0x03u;
		case MB_REG_BRIGHT: return (val <= 100u) ? 0u : 0x03u;
		case MB_REG_LEDS:   return (val >= 1u && val <= WS2812_MAX_LEDS) ? 0u : 0x03u;
		case MB_REG_BREATH: return (val <= 1u) ? 0u : 0x03u;
		default:            return 0x02u;
	}
}

static void mb_do_write(uint16_t reg, uint16_t val)
{
	s_regs[reg] = val;

	/* 颜色和亮度写入会关闭呼吸；开启呼吸会强制冰蓝，保持寄存器与灯效一致 */
	if (reg == MB_REG_COLOR || reg == MB_REG_BRIGHT) { s_regs[MB_REG_BREATH] = 0u; }
	else if (reg == MB_REG_BREATH && val != 0u)      { s_regs[MB_REG_COLOR] = 5u; }

	if (s_hook) { s_hook(reg, val); }
}

uint8_t Modbus_SetReg(uint16_t reg, uint16_t val)
{
	if (mb_write_error(reg, val) != 0u) { return 0u; }
	mb_do_write(reg, val);
	return 1u;
}

/* ------------------------------ 功能码 0x06 写单个寄存器 ------------------------------ */

static void mb_write_single(uint8_t broadcast)
{
	uint16_t reg, val;
	uint16_t crc;
	uint8_t  err;

	if (s_len != 8) { if (!broadcast) mb_exception(0x06, 0x03); return; }

	reg = ((uint16_t)s_buf[2] << 8) | s_buf[3];
	val = ((uint16_t)s_buf[4] << 8) | s_buf[5];
	err = mb_write_error(reg, val);

	if (err != 0u)
	{
		if (!broadcast) mb_exception(0x06, err);
		return;
	}

	mb_do_write(reg, val);

	if (broadcast) { return; }
	/* 正常响应 = 回显请求（前 6 字节）+ 新 CRC */
	crc = MB_CRC16(s_buf, 6);
	s_buf[6] = (uint8_t)(crc & 0xFF);
	s_buf[7] = (uint8_t)(crc >> 8);
	mb_send(s_buf, 8);
}

/* ------------------------------ 功能码 0x10 写多个寄存器 ------------------------------ */

static void mb_write_multiple(uint8_t broadcast)
{
	uint16_t start, qty, i;
	uint8_t  byte_count;
	uint8_t  err;
	uint16_t crc;

	if (s_len < 9) { if (!broadcast) mb_exception(0x10, 0x03); return; }

	start      = ((uint16_t)s_buf[2] << 8) | s_buf[3];
	qty        = ((uint16_t)s_buf[4] << 8) | s_buf[5];
	byte_count = s_buf[6];

	if (qty < 1u || qty > 123u || byte_count != (uint8_t)(qty * 2u) ||
	    s_len != (uint16_t)(9u + byte_count))
	{
		if (!broadcast) mb_exception(0x10, 0x03);
		return;
	}
	if ((uint32_t)start + (uint32_t)qty > MB_REG_COUNT)
	{
		if (!broadcast) mb_exception(0x10, 0x02);
		return;
	}

	/* 先校验整帧，避免写到一半才发现后续寄存器非法 */
	for (i = 0; i < qty; i++)
	{
		uint16_t v = ((uint16_t)s_buf[7 + i * 2u] << 8) | s_buf[8 + i * 2u];
		err = mb_write_error((uint16_t)(start + i), v);
		if (err != 0u)
		{
			if (!broadcast) mb_exception(0x10, err);
			return;
		}
	}

	for (i = 0; i < qty; i++)
	{
		uint16_t v = ((uint16_t)s_buf[7 + i * 2u] << 8) | s_buf[8 + i * 2u];
		mb_do_write((uint16_t)(start + i), v);
	}

	if (broadcast) { return; }
	/* 响应：addr func start(2) qty(2) + crc */
	{
		uint8_t r[8];
		r[0] = s_addr; r[1] = 0x10;
		r[2] = s_buf[2]; r[3] = s_buf[3];
		r[4] = s_buf[4]; r[5] = s_buf[5];
		crc = MB_CRC16(r, 6);
		r[6] = (uint8_t)(crc & 0xFF);
		r[7] = (uint8_t)(crc >> 8);
		mb_send(r, 8);
	}
}

/* ------------------------------ 帧分发 ------------------------------ */

static void mb_handle(void)
{
	uint16_t crc_rcv, crc_calc;
	uint8_t  addr, func;
	uint8_t  broadcast;

	if (s_len < 4u) { return; }

	addr = s_buf[0];
	func = s_buf[1];

	crc_rcv  = (uint16_t)s_buf[s_len - 2u] | ((uint16_t)s_buf[s_len - 1u] << 8);
	crc_calc = MB_CRC16(s_buf, (uint16_t)(s_len - 2u));
	if (crc_rcv != crc_calc) { return; }

	if (addr != 0u && addr != s_addr) { return; }   /* 不是给我的 */
	broadcast = (addr == 0u);

	/* 广播仅写功能有意义 */
	if (broadcast && func != 0x05 && func != 0x06 && func != 0x0F && func != 0x10) { return; }

	switch (func)
	{
		case 0x03: mb_read_holding(broadcast);   break;
		case 0x06: mb_write_single(broadcast);   break;
		case 0x10: mb_write_multiple(broadcast); break;
		default:
			if (!broadcast) { mb_exception(func, 0x01); }   /* 非法功能码 */
			break;
	}
}

/* ------------------------------ 主循环入口 ------------------------------ */

void Modbus_Process(void)
{
	uint8_t  b;
	uint16_t now;

	while (RS485_GetByte(&b))
	{
		if (s_len < MB_BUF_SIZE) { s_buf[s_len++] = b; }
		else                     { mb_reset(); s_buf[s_len++] = b; }   /* 溢出丢弃重来 */
		s_last_us = us_now();
	}

	/* 有数据且空闲超过 3.5 字符 -> 一帧结束 */
	if (s_len > 0u)
	{
		now = us_now();
		if ((uint16_t)(now - s_last_us) >= MB_FRAME_GAP_US)
		{
			mb_handle();
			mb_reset();
		}
	}
}
