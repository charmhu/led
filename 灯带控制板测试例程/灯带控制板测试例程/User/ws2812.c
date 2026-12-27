#include "ws2812.h"

/* DMA 搬运表：每个元素 = 一个 PWM 周期要写入 CCR1 的值
 * 前 leds*24 个元素是数据位，后面是复位低电平槽 */
static uint16_t s_dma_buf[WS2812_MAX_LEDS * 24 + WS2812_RESET_SLOTS];

/**
  * @brief  TIM1_CH1(PA8) + DMA1_Channel5(TIM1_UP) 初始化
  * @note   三条硬性要求，漏一条就没有波形：
  *         1. PA8 必须配成 AF_PP（复用推挽），否则脚上只有普通 GPIO 电平；
  *         2. 高级定时器必须 TIM_CtrlPWMOutputs(TIM1, ENABLE) 打开 BDTR.MOE；
  *         3. DMA 方向是"内存 -> 外设"，外设地址 &TIM1->CCR1，半字宽度。
  */
void WS2812_Init(void)
{
	GPIO_InitTypeDef        gpio;
	TIM_TimeBaseInitTypeDef tb;
	TIM_OCInitTypeDef       oc;
	DMA_InitTypeDef         dma;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_TIM1, ENABLE);
	RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

	/* PA8 -> TIM1_CH1 */
	gpio.GPIO_Pin   = GPIO_Pin_8;
	gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &gpio);

	/* 72MHz / 90 = 800kHz */
	tb.TIM_Prescaler         = 0;
	tb.TIM_CounterMode       = TIM_CounterMode_Up;
	tb.TIM_Period            = 90 - 1;
	tb.TIM_ClockDivision     = TIM_CKD_DIV1;
	tb.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM1, &tb);

	oc.TIM_OCMode      = TIM_OCMode_PWM1;
	oc.TIM_OutputState = TIM_OutputState_Enable;
	oc.TIM_OutputNState = TIM_OutputNState_Disable;
	oc.TIM_Pulse       = 0;
	oc.TIM_OCPolarity  = TIM_OCPolarity_High;
	oc.TIM_OCNPolarity = TIM_OCNPolarity_High;
	oc.TIM_OCIdleState = TIM_OCIdleState_Reset;
	oc.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
	TIM_OC1Init(TIM1, &oc);

	TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
	TIM_ARRPreloadConfig(TIM1, ENABLE);
	TIM_CtrlPWMOutputs(TIM1, ENABLE);          /* BDTR.MOE = 1，高级定时器必须 */
	TIM_DMACmd(TIM1, TIM_DMA_Update, ENABLE);  /* 更新事件触发 DMA，定时器由每帧发送按需启动 */

	/* TIM1_UP 固定映射到 DMA1_Channel5 */
	DMA_DeInit(DMA1_Channel5);
	dma.DMA_PeripheralBaseAddr = (uint32_t)&TIM1->CCR1;
	dma.DMA_MemoryBaseAddr     = (uint32_t)s_dma_buf;
	dma.DMA_DIR                = DMA_DIR_PeripheralDST;
	dma.DMA_BufferSize         = WS2812_RESET_SLOTS;
	dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
	dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
	dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
	dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
	dma.DMA_Mode               = DMA_Mode_Normal;
	dma.DMA_Priority           = DMA_Priority_High;
	dma.DMA_M2M                = DMA_M2M_Disable;
	DMA_Init(DMA1_Channel5, &dma);
	/* 这里不使能通道，每次发送前按帧长重新装载 */
}

/**
  * @brief  发送一帧（GRB 顺序，高位在前）
  * @param  grb  长度 = leds*3 的缓冲区，[G,R,B][G,R,B]...
  * @param  leds 灯数，超过 WS2812_MAX_LEDS 会被截断
  * @retval 1 = 正常发完，0 = DMA 超时（硬件没配好）
  */
uint8_t WS2812_Send(const uint8_t *grb, uint16_t leds)
{
	uint16_t n = 0;
	uint16_t i, total;
	uint8_t  ch, mask, v;
	uint32_t timeout = 2000000;

	if (leds > WS2812_MAX_LEDS) leds = WS2812_MAX_LEDS;

	for (i = 0; i < leds; i++)
	{
		for (ch = 0; ch < 3; ch++)
		{
			v = grb[i * 3 + ch];
			for (mask = 0x80; mask != 0; mask >>= 1)
			{
				s_dma_buf[n++] = (v & mask) ? WS2812_CCR_ONE : WS2812_CCR_ZERO;
			}
		}
	}
	for (i = 0; i < WS2812_RESET_SLOTS; i++)
	{
		s_dma_buf[n++] = 0;          /* 0% 占空比 = 持续低电平 */
	}
	total = n;

	/* 每帧从确定相位启动，避免自由运行的更新事件与 DMA 使能竞争。 */
	TIM_Cmd(TIM1, DISABLE);
	DMA_Cmd(DMA1_Channel5, DISABLE);
	TIM1->CNT = 0;
	TIM1->SR = 0;
	TIM1->CCR1 = 0;
	DMA_SetCurrDataCounter(DMA1_Channel5, total);
	DMA_ClearFlag(DMA1_FLAG_TC5);
	DMA_Cmd(DMA1_Channel5, ENABLE);
	TIM_Cmd(TIM1, ENABLE);

	while (DMA_GetFlagStatus(DMA1_FLAG_TC5) == RESET)
	{
		if (--timeout == 0)
		{
			TIM_Cmd(TIM1, DISABLE);
			DMA_Cmd(DMA1_Channel5, DISABLE);
			return 0;
		}
	}
	DMA_ClearFlag(DMA1_FLAG_TC5);
	TIM_Cmd(TIM1, DISABLE);
	DMA_Cmd(DMA1_Channel5, DISABLE);
	TIM1->CCR1 = 0;                  /* 帧尾保持低电平，等灯带锁存 */
	return 1;
}
