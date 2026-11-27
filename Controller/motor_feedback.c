#include "motor_feedback.h"
#include "can.h"
#include "Emm_V5.h"

/**
 * @file motor_feedback.c
 * @brief ZDT 位置读取和 CAN 应答解析。
 */

/* 最近一次保存的四轮位置，以及每个地址的未更新周期计数。 */
static int32_t s_positions[MOTOR_FEEDBACK_COUNT];
static uint8_t s_valid_mask = 0;
static uint8_t s_age[MOTOR_FEEDBACK_COUNT];

/**
 * @brief 读取 32 位大端有符号整数。
 */
static int32_t MotorFeedback_ReadInt32BE(const uint8_t *data)
{
    return (int32_t)(
        ((uint32_t)data[0] << 24)
        | ((uint32_t)data[1] << 16)
        | ((uint32_t)data[2] << 8)
        | (uint32_t)data[3]
    );
}

void MotorFeedback_Init(void)
{
    /* 清空 CAN 接收队列，并清空所有电机反馈状态。 */
    uint8_t i;

    CAN_ResetRxQueue();
    for (i = 0; i < MOTOR_FEEDBACK_COUNT; i++)
    {
        s_positions[i] = 0;
        s_age[i] = 0xFFU;
    }
    s_valid_mask = 0;
    MotorFeedback_RequestAll();
}

void MotorFeedback_RequestAll(void)
{
    uint8_t address;

    for (address = 1; address <= MOTOR_FEEDBACK_COUNT; address++)
    {
        /* 每次请求先增加未应答计数，收到应答后再清零。 */
        if (s_age[address - 1U] < 0xFFU)
        {
            s_age[address - 1U]++;
        }
        Emm_V5_Read_Sys_Params(address, S_CPOS);//位置读取
    }
}

uint8_t MotorFeedback_Process(void)
{
    CAN_RxFrame_t frame;
    uint8_t parsed = 0;

    /* 一次处理完队列中已有的 CAN 帧。 */
    while (CAN_TryReceiveFrame(&frame))
    {
        uint8_t address = (uint8_t)((frame.ext_id >> 8) & 0xFFU);
        uint8_t offset = 0;
        uint8_t sign = 0;
        int32_t value;

        /* 兼容不同 ZDT 固件的扩展帧地址排布。 */
        if (address == 0U)
        {
            address = (uint8_t)(frame.ext_id & 0xFFU);
        }
        if (address < 1U || address > MOTOR_FEEDBACK_COUNT)
        {
            continue;
        }

        /* 兼容“地址在扩展 ID 中”和“地址在数据首字节”两种应答格式。 */
        if (frame.dlc == 7U && frame.data[0] == 0x36U)
        {
            offset = 0;
        }
        else if (frame.dlc >= 8U
              && frame.data[0] == address
              && frame.data[1] == 0x36U)
        {
            offset = 1;
        }
        else
        {
            continue;
        }

        /* 0x6B 为 ZDT 协议校验结束字节。 */
        if (frame.data[offset + 6U] != 0x6BU)
        {
            continue;
        }

        sign = frame.data[offset + 1U];
        value = MotorFeedback_ReadInt32BE(&frame.data[offset + 2U]);
        if (sign != 0U)
        {
            value = -value;
        }

        s_positions[address - 1U] = value;
        s_age[address - 1U] = 0;
        s_valid_mask |= (uint8_t)(1U << (address - 1U));
        parsed++;
    }

    return parsed;
}

uint8_t MotorFeedback_GetPositions(int32_t positions[MOTOR_FEEDBACK_COUNT])
{
    uint8_t i;

    if (positions == 0)
    {
        return 0;
    }
    /* 复制一份位置，避免调用者直接修改模块内部状态。 */
    for (i = 0; i < MOTOR_FEEDBACK_COUNT; i++)
    {
        positions[i] = s_positions[i];
    }
    return s_valid_mask == 0x0FU;
}

uint8_t MotorFeedback_IsFresh(void)
{
    uint8_t i;

    if (s_valid_mask != 0x0FU)
    {
        return 0;
    }
    /* 任意一个电机超过最大未更新周期数，就认为整组位置不再新鲜。 */
    for (i = 0; i < MOTOR_FEEDBACK_COUNT; i++)
    {
        if (s_age[i] > MOTOR_FEEDBACK_MAX_AGE)
        {
            return 0;
        }
    }
    return 1;
}

void MotorFeedback_GetDebug(uint8_t *valid_mask, uint8_t ages[MOTOR_FEEDBACK_COUNT])
{
    uint8_t i;

    if (valid_mask != 0)
    {
        *valid_mask = s_valid_mask;
    }
    if (ages != 0)
    {
        for (i = 0; i < MOTOR_FEEDBACK_COUNT; i++)
        {
            ages[i] = s_age[i];
        }
    }
}
