/**
  ******************************************************************************
  * 灯带控制板 · Modbus RTU 控色固件  V2.1
  *
  * 功能：
  *   1. 上电默认输出「冰蓝色呼吸灯」。
  *   2. 通过 Modbus RTU（RS485 / USART2，460800-8-N-1）读写保持寄存器控制颜色与亮度。
  *   3. 颜色切换带渐变过渡；亮度 0~100 可调；呼吸可开关。
  *   4. 5 位拨码开关决定本机 Modbus 从机地址（拨码值 + 1，范围 1~32）。
  *   5. UART1（PA9/PA10，115200）保留为调试口。
  *
  * 硬件链路：
  *   PA8 (TIM1_CH1) -> 74AHCT1G125(3.3->5V) -> LED_DIN  (WS2812, GRB)
  *   PA2 (USART2_TX) -> MAX3485 DI ; PA3 (USART2_RX) <- MAX3485 RO
  *   PB10 -> MAX3485 DE & /RE  (0=收, 1=发)
  *
  * Modbus 保持寄存器（地址从 0 起；Modbus Poll 中 40001 = 地址 0）：
  *   0  颜色  RW  1~64（1红 2绿 3蓝 4白 5冰蓝，6~64为扩展色板）
  *   1  亮度  RW  0~100
  *   2  灯数  RW  1~100
  *   3  呼吸  RW  0关 1开（开呼吸强制冰蓝）
  *   4  版本  RO  0x0200
  *   5  地址  RO  本机地址（拨码+1）
  *   功能码：0x03 读、0x06 写单、0x10 写多；从机地址 0 为广播（写生效不回应）。
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "ws2812.h"
#include "rs485.h"
#include "modbus.h"

/* ------------------------------ 颜色表 ------------------------------ */

#define COL_RED     1u
#define COL_GREEN   2u
#define COL_BLUE    3u
#define COL_WHITE   4u
#define COL_ICE     5u

static const uint8_t COLOR_TABLE[MB_COLOR_MAX + 1u][3] =
{
	{ 0,   0,   0   },   /* 0 = 黑（占位） */
	{ 255, 0,   0   },   /* 1 红 */
	{ 0,   255, 0   },   /* 2 绿 */
	{ 0,   0,   255 },   /* 3 蓝 */
	{ 255, 255, 255 },   /* 4 白 */
	{ 0,   180, 255 },   /* 5 冰蓝 */
	{   0,   0,  85 },   /* 6 */
	{   0,   0, 170 },   /* 7 */
	{   0,  85,   0 },   /* 8 */
	{   0,  85,  85 },   /* 9 */
	{   0,  85, 170 },   /* 10 */
	{   0,  85, 255 },   /* 11 */
	{   0, 170,   0 },   /* 12 */
	{   0, 170,  85 },   /* 13 */
	{   0, 170, 170 },   /* 14 */
	{   0, 170, 255 },   /* 15 */
	{   0, 255,  85 },   /* 16 */
	{   0, 255, 170 },   /* 17 */
	{   0, 255, 255 },   /* 18 */
	{  85,   0,   0 },   /* 19 */
	{  85,   0,  85 },   /* 20 */
	{  85,   0, 170 },   /* 21 */
	{  85,   0, 255 },   /* 22 */
	{  85,  85,   0 },   /* 23 */
	{  85,  85,  85 },   /* 24 */
	{  85,  85, 170 },   /* 25 */
	{  85,  85, 255 },   /* 26 */
	{  85, 170,   0 },   /* 27 */
	{  85, 170,  85 },   /* 28 */
	{  85, 170, 170 },   /* 29 */
	{  85, 170, 255 },   /* 30 */
	{  85, 255,   0 },   /* 31 */
	{  85, 255,  85 },   /* 32 */
	{  85, 255, 170 },   /* 33 */
	{  85, 255, 255 },   /* 34 */
	{ 170,   0,   0 },   /* 35 */
	{ 170,   0,  85 },   /* 36 */
	{ 170,   0, 170 },   /* 37 */
	{ 170,   0, 255 },   /* 38 */
	{ 170,  85,   0 },   /* 39 */
	{ 170,  85,  85 },   /* 40 */
	{ 170,  85, 170 },   /* 41 */
	{ 170,  85, 255 },   /* 42 */
	{ 170, 170,   0 },   /* 43 */
	{ 170, 170,  85 },   /* 44 */
	{ 170, 170, 170 },   /* 45 */
	{ 170, 170, 255 },   /* 46 */
	{ 170, 255,   0 },   /* 47 */
	{ 170, 255,  85 },   /* 48 */
	{ 170, 255, 170 },   /* 49 */
	{ 170, 255, 255 },   /* 50 */
	{ 255,   0,  85 },   /* 51 */
	{ 255,   0, 170 },   /* 52 */
	{ 255,   0, 255 },   /* 53 */
	{ 255,  85,   0 },   /* 54 */
	{ 255,  85,  85 },   /* 55 */
	{ 255,  85, 170 },   /* 56 */
	{ 255,  85, 255 },   /* 57 */
	{ 255, 170,   0 },   /* 58 */
	{ 255, 170,  85 },   /* 59 */
	{ 255, 170, 170 },   /* 60 */
	{ 255, 170, 255 },   /* 61 */
	{ 255, 255,   0 },   /* 62 */
	{ 255, 255,  85 },   /* 63 */
	{ 255, 255, 170 },   /* 64 */
};

/* 200 点余弦 S 曲线 + 伽马校正，20ms 一步，完整周期约 4 秒。 */
#define BREATH_STEPS 200u
static const uint8_t BREATH_LUT[BREATH_STEPS] =
{
      0,   0,   0,   0,   0,   0,   0,   0,   1,   1,
      1,   1,   2,   2,   3,   3,   4,   5,   6,   6,
      8,   9,  10,  11,  13,  14,  16,  18,  20,  22,
     24,  26,  29,  31,  34,  36,  39,  42,  45,  48,
     52,  55,  59,  62,  66,  70,  74,  78,  82,  86,
     90,  94,  99, 103, 108, 112, 117, 121, 126, 130,
    135, 140, 144, 149, 153, 158, 163, 167, 172, 176,
    180, 185, 189, 193, 197, 201, 205, 209, 212, 216,
    219, 223, 226, 229, 232, 234, 237, 239, 242, 244,
    246, 247, 249, 250, 252, 253, 253, 254, 255, 255,
    255, 255, 255, 254, 253, 253, 252, 250, 249, 247,
    246, 244, 242, 239, 237, 234, 232, 229, 226, 223,
    219, 216, 212, 209, 205, 201, 197, 193, 189, 185,
    180, 176, 172, 167, 163, 158, 153, 149, 144, 140,
    135, 130, 126, 121, 117, 112, 108, 103,  99,  94,
     90,  86,  82,  78,  74,  70,  66,  62,  59,  55,
     52,  48,  45,  42,  39,  36,  34,  31,  29,  26,
     24,  22,  20,  18,  16,  14,  13,  11,  10,   9,
      8,   6,   6,   5,   4,   3,   3,   2,   2,   1,
      1,   1,   1,   0,   0,   0,   0,   0,   0,   0,
};

/* ------------------------------ 全局状态 ------------------------------ */

static uint8_t  g_frame[WS2812_MAX_LEDS * 3];
static uint16_t g_leds   = 100;
static uint8_t  g_addr   = 1;          /* 拨码 + 1，1~32 */
static uint8_t  g_cur[3]    = {0, 180, 255};
static uint8_t  g_target[3] = {0, 180, 255};
static uint8_t  g_bright    = 100;
static uint8_t  g_color_idx = COL_ICE;
static uint8_t  g_breath    = 1;        /* 上电默认呼吸 */
static uint8_t  g_breath_phase = 0;

/* ------------------------------ 时基 ------------------------------ */

static volatile uint32_t g_ms = 0;

static void Tick_Init(void)
{
	SysTick->LOAD = SystemCoreClock / 1000 - 1;
	SysTick->VAL  = 0;
	SysTick->CTRL = 0x00000007;   /* 使用内核时钟，使能 1ms 中断 */
}

void Tick_Inc(void)
{
	g_ms++;
}

static uint32_t Millis(void)
{
	return g_ms;
}
static void Delay_ms(uint32_t ms)
{
	uint32_t t = Millis();
	while ((Millis() - t) < ms) { }
}

/* ------------------------------ UART1 调试口 ------------------------------ */

static void UART1_Init(uint32_t baud)
{
	GPIO_InitTypeDef  gpio;
	USART_InitTypeDef us;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

	gpio.GPIO_Pin   = GPIO_Pin_9;
	gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &gpio);

	/* 上拉输入：悬空时不会拾取噪声，避免误触发调试命令 */
	gpio.GPIO_Pin  = GPIO_Pin_10;
	gpio.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOA, &gpio);

	us.USART_BaudRate            = baud;
	us.USART_WordLength          = USART_WordLength_8b;
	us.USART_StopBits            = USART_StopBits_1;
	us.USART_Parity              = USART_Parity_No;
	us.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	us.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
	USART_Init(USART1, &us);
	USART_Cmd(USART1, ENABLE);
}

static void uart_putc(char c)
{
	while ((USART1->SR & USART_FLAG_TXE) == 0) { }
	USART1->DR = (uint8_t)c;
}
static void uart_puts(const char *s) { while (*s) { uart_putc(*s++); } }
static void uart_putu(uint32_t v)
{
	char b[11]; int i = 0;
	if (v == 0) { uart_putc('0'); return; }
	while (v) { b[i++] = (char)('0' + (v % 10)); v /= 10; }
	while (i--) { uart_putc(b[i]); }
}
static void uart_putx(uint8_t v)
{
	static const char hx[] = "0123456789ABCDEF";
	uart_putc(hx[(v >> 4) & 0x0F]);
	uart_putc(hx[v & 0x0F]);
}

/* ------------------------------ 拨码地址 ------------------------------ */

static void DIP_Init(void)
{
	GPIO_InitTypeDef gpio;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	gpio.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6;
	gpio.GPIO_Mode  = GPIO_Mode_IPU;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &gpio);
}
static uint8_t DIP_Read(void)
{
	uint16_t idr = GPIOA->IDR;
	uint8_t  code = 0;
	if ((idr & GPIO_Pin_0) == 0) code |= 0x01;
	if ((idr & GPIO_Pin_1) == 0) code |= 0x02;
	if ((idr & GPIO_Pin_4) == 0) code |= 0x04;
	if ((idr & GPIO_Pin_5) == 0) code |= 0x08;
	if ((idr & GPIO_Pin_6) == 0) code |= 0x10;
	return code;
}

/* ------------------------------ 颜色 / 亮度 / 渐变 ------------------------------ */

static void set_color(uint8_t idx)
{
	if (idx < 1u || idx > MB_COLOR_MAX) { return; }
	g_color_idx = idx;
	g_breath = 0;
	g_target[0] = COLOR_TABLE[idx][0];
	g_target[1] = COLOR_TABLE[idx][1];
	g_target[2] = COLOR_TABLE[idx][2];
}

static void set_bright(uint8_t b)
{
	if (b > 100u) { b = 100u; }
	g_breath = 0;
	g_bright = b;
}

static void set_breath(uint8_t on)
{
	if (on)
	{
		g_breath = 1;
		g_color_idx = COL_ICE;
		g_target[0] = 0; g_target[1] = 180; g_target[2] = 255;
	}
	else
	{
		g_breath = 0;
	}
}

static void approach(uint8_t *cur, uint8_t tgt)
{
	int d = (int)tgt - (int)(*cur);
	if (d > 4)       { *cur = (uint8_t)(*cur + (uint8_t)(d / 4)); }
	else if (d < -4) { *cur = (uint8_t)(*cur + (uint8_t)(d / 4)); }
	else             { *cur = tgt; }
}

static void apply_color(uint16_t leds, uint8_t level)
{
	uint16_t i;
	uint8_t *p = g_frame;

	if (leds > WS2812_MAX_LEDS) { leds = WS2812_MAX_LEDS; }
	for (i = 0; i < leds; i++)
	{
		p[0] = (uint8_t)((uint16_t)g_cur[1] * level / 255u);   /* G */
		p[1] = (uint8_t)((uint16_t)g_cur[0] * level / 255u);   /* R */
		p[2] = (uint8_t)((uint16_t)g_cur[2] * level / 255u);   /* B */
		p += 3;
	}
	WS2812_Send(g_frame, leds);
}

/* ------------------------------ Modbus 写回调（主机写寄存器后同步灯效） ------------------------------ */

static void mb_write_hook(uint16_t reg, uint16_t val)
{
	switch (reg)
	{
		case MB_REG_COLOR:  set_color((uint8_t)val);            break;
		case MB_REG_BRIGHT: set_bright((uint8_t)val);           break;
		case MB_REG_LEDS:
			if (val >= 1u && val <= WS2812_MAX_LEDS) { g_leds = (uint16_t)val; }
			break;
		case MB_REG_BREATH: set_breath(val ? 1u : 0u);         break;
		default: break;
	}
}

/* ------------------------------ UART1 调试命令 ------------------------------ */

static void Help(void)
{
	uart_puts("\r\n---- LED strip board V2.1 (Modbus RTU color control) ----\r\n");
	uart_puts(" 1:red 2:green 3:blue 4:white 5:ice   b:toggle breath\r\n");
	uart_puts(" +/-:led count   a:print addr   p:print status   ?:help\r\n");
	uart_puts(" Modbus RTU: "); uart_putu(RS485_DEFAULT_BAUD);
	uart_puts("-8-N-1, slave addr = DIP+1\r\n");
	uart_puts(" Regs: 0=color(1..64) 1=bright 2=leds 3=breath 4=ver 5=addr\r\n");
	uart_puts(" Func: 03 read / 06 write single / 10 write multiple\r\n");
	uart_puts("--------------------------------------------------------\r\n");
}

static void PrintStatus(void)
{
	uart_puts("addr="); uart_putu(g_addr);
	uart_puts(" color="); uart_putu(g_color_idx);
	uart_puts(" bright="); uart_putu(g_bright);
	uart_puts(" breath="); uart_putu(g_breath);
	uart_puts(" leds="); uart_putu(g_leds);
	uart_puts(" cur(RGB)="); uart_putx(g_cur[0]); uart_putx(g_cur[1]); uart_putx(g_cur[2]);
	uart_puts("\r\n");
}

static void RunCmd(char *s)
{
	switch (s[0])
	{
		case '0': Modbus_SetReg(MB_REG_BRIGHT, 0u); break;
		case '1': Modbus_SetReg(MB_REG_COLOR, COL_RED);   break;
		case '2': Modbus_SetReg(MB_REG_COLOR, COL_GREEN); break;
		case '3': Modbus_SetReg(MB_REG_COLOR, COL_BLUE);  break;
		case '4': Modbus_SetReg(MB_REG_COLOR, COL_WHITE); break;
		case '5': Modbus_SetReg(MB_REG_COLOR, COL_ICE);   break;
		case 'b': case 'B': Modbus_SetReg(MB_REG_BREATH, (uint16_t)!g_breath); break;
		case '+': if (g_leds < WS2812_MAX_LEDS) { Modbus_SetReg(MB_REG_LEDS, (uint16_t)(g_leds + 1u)); } break;
		case '-': if (g_leds > 1u) { Modbus_SetReg(MB_REG_LEDS, (uint16_t)(g_leds - 1u)); } break;
		case 'a': case 'A':
			uart_puts("modbus addr="); uart_putu(g_addr);
			uart_puts("  (DIP="); uart_putu(g_addr - 1); uart_puts(")\r\n");
			return;
		case 'p': case 'P': PrintStatus(); return;
		case '?': case 'h': case 'H': Help(); return;
		default: uart_puts("unknown cmd, send ? for help\r\n"); return;
	}
	PrintStatus();
}

/* ------------------------------ 主函数 ------------------------------ */

int main(void)
{
	char     cmd[24];
	uint8_t  clen = 0;
	uint32_t t_refresh;
	uint8_t  i;

	Tick_Init();
	UART1_Init(115200);
	RS485_Init(RS485_DEFAULT_BAUD);
	Delay_ms(100);

	DIP_Init();
	g_addr = (uint8_t)(DIP_Read() + 1u);

	WS2812_Init();
	Delay_ms(2);

	/* Modbus 从机：地址 = 拨码 + 1，写寄存器回调同步灯效 */
	Modbus_Init(g_addr, mb_write_hook);

	/* 上电默认：冰蓝呼吸 */
	g_color_idx = COL_ICE;
	g_breath = 1;
	g_cur[0]=0; g_cur[1]=180; g_cur[2]=255;
	g_target[0]=0; g_target[1]=180; g_target[2]=255;
	g_breath_phase = 0;

	uart_puts("\r\n\r\nLED strip board V2.1  Modbus RTU color control\r\n");
	uart_puts("SYSCLK="); uart_putu(SystemCoreClock / 1000000);
	uart_puts("MHz  485 baud="); uart_putu(RS485_DEFAULT_BAUD);
	uart_puts("  modbus addr="); uart_putu(g_addr);
	uart_puts("  (DIP="); uart_putu(g_addr - 1); uart_puts(")\r\n");
	Help();

	t_refresh = Millis();

	while (1)
	{
		/* ---- Modbus RTU：接收、判帧、解析并应答 ---- */
		Modbus_Process();

		/* ---- UART1 调试命令 ---- */
		while ((USART1->SR & USART_FLAG_RXNE) != 0)
		{
			char c = (char)(USART1->DR & 0xFF);
			if (c == '\r' || c == '\n')
			{
				if (clen > 0) { cmd[clen] = 0; clen = 0; RunCmd(cmd); }
			}
			else if (clen < (uint8_t)(sizeof(cmd) - 1))
			{
				cmd[clen++] = c;
			}
		}

		/* ---- 20ms 刷一帧：呼吸曲线与灯带输出同步 ---- */
		if ((Millis() - t_refresh) >= 20u)
		{
			t_refresh = Millis();
			for (i = 0; i < 3u; i++) { approach(&g_cur[i], g_target[i]); }

			if (g_breath)
			{
				apply_color(g_leds, BREATH_LUT[g_breath_phase]);
				g_breath_phase++;
				if (g_breath_phase >= BREATH_STEPS) { g_breath_phase = 0; }
			}
			else
			{
				apply_color(g_leds, (uint8_t)((uint16_t)g_bright * 255u / 100u));
			}
		}
	}
}
