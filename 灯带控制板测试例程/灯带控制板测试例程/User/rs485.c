#include "rs485.h"

/* 接收环形缓冲（485 中断 -> 主循环取） */
#define RX_BUF_SIZE   256u
static uint8_t s_rx_buf[RX_BUF_SIZE];
static volatile uint16_t s_rx_head = 0;   /* 中断写入位置 */
static volatile uint16_t s_rx_tail = 0;   /* 主循环读取位置 */
static volatile uint32_t s_rx_count = 0;  /* 累计收到字节数（诊断） */

/* 方向脚：PB10，0=收 / 1=发
 * 依据原理图 SCH_灯带驱动板V2.0：485_DE_RE 接 PB10（不是 PB2）。 */
#define RS485_DE_PORT   GPIOB
#define RS485_DE_PIN    GPIO_Pin_10

static void RS485_DirTx(void)
{
	GPIO_SetBits(RS485_DE_PORT, RS485_DE_PIN);
	/* 切换到发送后留约 1us 余量，72MHz 下约 72 个 cycle */
	{
		volatile uint32_t i;
		for (i = 0; i < 72u; i++) { __NOP(); }
	}
}

static void RS485_DirRx(void)
{
	/* 最后一字节移位完成（TC）后再切回接收，避免截断尾巴 */
	GPIO_ResetBits(RS485_DE_PORT, RS485_DE_PIN);
}

void RS485_Init(uint32_t baud)
{
	GPIO_InitTypeDef  gpio;
	USART_InitTypeDef us;
	NVIC_InitTypeDef  nvic;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

	/* PA2 = USART2_TX 复用推挽 */
	gpio.GPIO_Pin   = GPIO_Pin_2;
	gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &gpio);

	/* PA3 = USART2_RX 浮空输入 */
	gpio.GPIO_Pin  = GPIO_Pin_3;
	gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOA, &gpio);

	/* PB10 = 方向控制，默认接收（低） */
	gpio.GPIO_Pin   = RS485_DE_PIN;
	gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(RS485_DE_PORT, &gpio);
	GPIO_ResetBits(RS485_DE_PORT, RS485_DE_PIN);

	us.USART_BaudRate            = baud;
	us.USART_WordLength          = USART_WordLength_8b;
	us.USART_StopBits            = USART_StopBits_1;
	us.USART_Parity              = USART_Parity_No;
	us.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	us.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
	USART_Init(USART2, &us);

	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
	USART_Cmd(USART2, ENABLE);

	nvic.NVIC_IRQChannel                   = USART2_IRQn;
	nvic.NVIC_IRQChannelPreemptionPriority = 1;
	nvic.NVIC_IRQChannelSubPriority        = 0;
	nvic.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&nvic);
}

void RS485_Send(const uint8_t *buf, uint16_t len)
{
	uint16_t i;

	if (buf == 0 || len == 0) { return; }

	RS485_DirTx();
	for (i = 0; i < len; i++)
	{
		while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET) { }
		USART_SendData(USART2, buf[i]);
	}
	/* 等最后一字节真正从移位寄存器发完 */
	while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET) { }
	RS485_DirRx();
}

uint8_t RS485_GetByte(uint8_t *b)
{
	if (s_rx_head == s_rx_tail) { return 0; }
	*b = s_rx_buf[s_rx_tail];
	s_rx_tail = (uint16_t)((s_rx_tail + 1u) % RX_BUF_SIZE);
	return 1;
}

uint32_t RS485_RxCount(void)
{
	return s_rx_count;
}

/* USART2 接收中断：把字节放进环形缓冲。
 * 启动文件里 USART2_IRQHandler 是 [WEAK]，这里覆盖。 */
void USART2_IRQHandler(void)
{
	uint8_t d;
	uint16_t nxt;

	if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
	{
		d = (uint8_t)(USART_ReceiveData(USART2) & 0xFF);   /* 读 DR 自动清 RXNE */
		s_rx_count++;                                      /* 诊断：每收一字节自增 */
		nxt = (uint16_t)((s_rx_head + 1u) % RX_BUF_SIZE);
		if (nxt != s_rx_tail)          /* 缓冲未满才存，满了丢最新字节 */
		{
			s_rx_buf[s_rx_head] = d;
			s_rx_head = nxt;
		}
	}
}
