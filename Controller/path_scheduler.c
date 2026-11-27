#include "path_scheduler.h"

/**
 * @file path_scheduler.c
 * @brief 使用 TIM7 产生 50 Hz 固定控制节拍。
 */

static volatile uint8_t s_tick_pending = 0;

void PathScheduler_Init(void)
{
    TIM_TimeBaseInitTypeDef time_base;
    NVIC_InitTypeDef nvic;

    /* TIM7 时钟为 84 MHz，分频后每 20 ms 产生一次更新中断。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);
    TIM_InternalClockConfig(TIM7);

    time_base.TIM_ClockDivision = TIM_CKD_DIV1;
    time_base.TIM_CounterMode = TIM_CounterMode_Up;
    time_base.TIM_Prescaler = 8400 - 1;
    time_base.TIM_Period = 200 - 1;
    time_base.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM7, &time_base);

    TIM_ClearFlag(TIM7, TIM_FLAG_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic.NVIC_IRQChannel = TIM7_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
}
// /正式启动 TIM7 的 20 ms 周期节拍，让路径播放器每隔 20 ms 执行一次控制。
void PathScheduler_Start(void)
{
    /* 启动前清空旧节拍，避免主循环刚进入就消费过期事件。 */
    s_tick_pending = 0;
    TIM_SetCounter(TIM7, 0);
    TIM_ClearFlag(TIM7, TIM_FLAG_Update);
    TIM_Cmd(TIM7, ENABLE);
}

void PathScheduler_Stop(void)
{
    TIM_Cmd(TIM7, DISABLE);
    s_tick_pending = 0;
}

uint8_t PathScheduler_TakeTick(void)
{
    uint8_t pending;

    /* 临界区保证读取和清零节拍标志的原子性。 */
    __disable_irq();
    pending = s_tick_pending;
    s_tick_pending = 0;
    __enable_irq();

    return pending;
}

void TIM7_IRQHandler(void)//20ms中断
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        /* 中断中只置位，不在中断内执行 CAN、浮点运算或控制算法。 */
        s_tick_pending = 1;
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}
