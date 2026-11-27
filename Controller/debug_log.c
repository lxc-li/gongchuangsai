#include "debug_log.h"
#include "Serial.h"
#include "motor_feedback.h"
#include "path_player.h"
#include "imu.h"
#include "stm32f4xx_flash.h"

/*
 * Flash 日志：Sector 8~11（0x08080000~0x080FFFFF）。
 * 记录期间只做 Word 编程，擦除只在 DebugLog_Clear() 里进行。
 */

#define DEBUG_LOG_MAGIC       0x474C4F47U   /* 'GLOG' */
#define DEBUG_LOG_END_MAGIC   0x454E4421U   /* 'END!' */
#define DEBUG_LOG_VERSION     0x00010014U   /* v1, record size 20 */

static uint32_t s_write_addr = DEBUG_LOG_DATA_BASE;
static uint32_t s_count = 0U;
static uint32_t s_time_ms = 0U;
static uint32_t s_last_sample_ms = 0U;
static uint8_t s_running = 0U;
static uint8_t s_last_valid = 0U;
static int32_t s_last_pos[MOTOR_FEEDBACK_COUNT];

static int16_t DebugLog_Clamp16(int32_t value)
{
    if (value > 32767L)
    {
        return 32767;
    }
    if (value < -32768L)
    {
        return -32768;
    }
    return (int16_t)value;
}

static void DebugLog_ClearFlags(void)
{
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR
                  | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
}

/*
 * 擦除 4 个 128 KB 扇区需要数秒。期间 IMU 会持续往 USART2 发数据，
 * 如果 RXNE 中断一直抢 CPU，主循环会卡在擦除等待里。
 * 擦除前临时关掉 USART2 RXNEIE，擦除后清掉 ORE/RXNE 再恢复。
 */
static uint32_t DebugLog_DisableImuIrq(void)
{
    uint32_t cr1 = USART2->CR1;
    USART2->CR1 = cr1 & ~USART_CR1_RXNEIE;
    return cr1;
}

static void DebugLog_RestoreImuIrq(uint32_t cr1)
{
    volatile uint32_t tmp;

    tmp = USART2->SR;
    tmp = USART2->DR;
    (void)tmp;
    USART2->CR1 = cr1;
}

static uint8_t DebugLog_ProgramRecord(uint32_t address, const uint32_t words[5])
{
    FLASH_Status status;
    uint8_t i;

    FLASH_Unlock();
    DebugLog_ClearFlags();
    for (i = 0U; i < 5U; i++)
    {
        status = FLASH_ProgramWord(address + (uint32_t)i * 4U, words[i]);
        if (status != FLASH_COMPLETE)
        {
            FLASH_Lock();
            return 0U;
        }
    }
    FLASH_Lock();
    return 1U;
}

void DebugLog_Clear(void)
{
    const uint16_t sectors[4] = {
        FLASH_Sector_8, FLASH_Sector_9, FLASH_Sector_10, FLASH_Sector_11
    };
    FLASH_Status status = FLASH_COMPLETE;
    uint32_t header[5];
    uint32_t imu_cr1;
    uint8_t i;

    s_running = 0U;
    s_count = 0U;
    s_time_ms = 0U;
    s_last_sample_ms = 0U;
    s_last_valid = 0U;
    s_write_addr = DEBUG_LOG_DATA_BASE;

    Serial_DebugPrintf("FLASH LOG: erasing 512 KB, wait...\r\n");
    imu_cr1 = DebugLog_DisableImuIrq();

    FLASH_Unlock();
    DebugLog_ClearFlags();
    for (i = 0U; i < 4U; i++)
    {
        status = FLASH_EraseSector(sectors[i], VoltageRange_3);
        if (status != FLASH_COMPLETE)
        {
            break;
        }
    }
    FLASH_Lock();

    if (status != FLASH_COMPLETE)
    {
        DebugLog_RestoreImuIrq(imu_cr1);
        Serial_DebugPrintf("ERR flash erase failed\r\n");
        return;
    }

    header[0] = DEBUG_LOG_MAGIC;
    header[1] = DEBUG_LOG_VERSION;
    header[2] = DEBUG_LOG_RATE_HZ;
    header[3] = 0xFFFFFFFFU;
    header[4] = 0xFFFFFFFFU;
    if (!DebugLog_ProgramRecord(DEBUG_LOG_FLASH_BASE, header))
    {
        DebugLog_RestoreImuIrq(imu_cr1);
        Serial_DebugPrintf("ERR flash header write failed\r\n");
        return;
    }

    DebugLog_RestoreImuIrq(imu_cr1);
    Serial_DebugPrintf("FLASH LOG CLEARED, capacity=%lu @ %u Hz\r\n",
        (unsigned long)DEBUG_LOG_CAPACITY,
        (unsigned)DEBUG_LOG_RATE_HZ);
}

void DebugLog_Start(void)
{
    uint32_t magic = *(volatile uint32_t *)DEBUG_LOG_FLASH_BASE;

    if (magic != DEBUG_LOG_MAGIC)
    {
        Serial_DebugPrintf("ERR no log header, run 'log clear'\r\n");
        return;
    }

    s_write_addr = DEBUG_LOG_DATA_BASE;
    s_count = 0U;
    s_time_ms = 0U;
    s_last_sample_ms = 0U;
    s_last_valid = 0U;
    s_running = 1U;
    Serial_DebugPrintf("FLASH LOG START, %u Hz, capacity=%lu\r\n",
        (unsigned)DEBUG_LOG_RATE_HZ,
        (unsigned long)DEBUG_LOG_CAPACITY);
}

void DebugLog_Stop(void)
{
    uint32_t end_words[5];

    if (s_running == 0U)
    {
        return;
    }

    end_words[0] = 0xFFFFFFFFU;
    end_words[1] = DEBUG_LOG_END_MAGIC;
    end_words[2] = s_count;
    end_words[3] = s_time_ms;
    end_words[4] = 0xFFFFFFFFU;
    (void)DebugLog_ProgramRecord(s_write_addr, end_words);
    s_running = 0U;

    Serial_DebugPrintf("FLASH LOG STOP, samples=%lu, ms=%lu\r\n",
        (unsigned long)s_count,
        (unsigned long)s_time_ms);
}

void DebugLog_Service(void)
{
    int32_t positions[MOTOR_FEEDBACK_COUNT];
    int16_t delta[MOTOR_FEEDBACK_COUNT];
    int16_t x_mm;
    int16_t y_mm;
    int16_t yaw10;
    uint8_t valid;
    uint8_t i;
    uint32_t words[5];

    if (s_running == 0U)
    {
        return;
    }

    /* 主循环约 25 ms 调一次；按 50 ms 采样，约 20 Hz。 */
    s_time_ms += 25U;
    if ((uint32_t)(s_time_ms - s_last_sample_ms) < DEBUG_LOG_PERIOD_MS)
    {
        return;
    }
    s_last_sample_ms = s_time_ms;

    if (s_count >= DEBUG_LOG_CAPACITY)
    {
        Serial_DebugPrintf("FLASH LOG FULL\r\n");
        DebugLog_Stop();
        return;
    }

    valid = MotorFeedback_GetPositions(positions);
    if (valid)
    {
        if (s_last_valid == 0U)
        {
            for (i = 0U; i < MOTOR_FEEDBACK_COUNT; i++)
            {
                s_last_pos[i] = positions[i];
                delta[i] = 0;
            }
            s_last_valid = 1U;
        }
        else
        {
            for (i = 0U; i < MOTOR_FEEDBACK_COUNT; i++)
            {
                delta[i] = DebugLog_Clamp16(positions[i] - s_last_pos[i]);
                s_last_pos[i] = positions[i];
            }
        }
    }
    else
    {
        for (i = 0U; i < MOTOR_FEEDBACK_COUNT; i++)
        {
            delta[i] = 0;
        }
    }

    x_mm = DebugLog_Clamp16((int32_t)g_odom_x_mm);
    y_mm = DebugLog_Clamp16((int32_t)g_odom_y_mm);
    yaw10 = DebugLog_Clamp16((int32_t)(imu_get_yaw_deg() * 10.0f));

    words[0] = s_time_ms;
    words[1] = ((uint32_t)(uint16_t)x_mm) | ((uint32_t)(uint16_t)y_mm << 16);
    words[2] = ((uint32_t)(uint16_t)yaw10) | ((uint32_t)(uint16_t)delta[0] << 16);
    words[3] = ((uint32_t)(uint16_t)delta[1]) | ((uint32_t)(uint16_t)delta[2] << 16);
    words[4] = ((uint32_t)(uint16_t)delta[3]) | 0xFFFF0000U;

    if (!DebugLog_ProgramRecord(s_write_addr, words))
    {
        Serial_DebugPrintf("ERR flash write failed at %08lX\r\n",
            (unsigned long)s_write_addr);
        s_running = 0U;
        return;
    }

    s_write_addr += DEBUG_LOG_RECORD_SIZE;
    s_count++;
}

void DebugLog_Dump(uint16_t stride)
{
    uint32_t address;
    uint32_t total = 0U;
    uint32_t printed = 0U;
    uint32_t w0;
    uint32_t w1;
    uint32_t w2;
    uint32_t w3;
    uint32_t w4;
    int16_t x_mm;
    int16_t y_mm;
    int16_t yaw10;
    int16_t d1;
    int16_t d2;
    int16_t d3;
    int16_t d4;

    if (s_running)
    {
        Serial_DebugPrintf("ERR log running, 'log stop' first\r\n");
        return;
    }
    if (*(volatile uint32_t *)DEBUG_LOG_FLASH_BASE != DEBUG_LOG_MAGIC)
    {
        Serial_DebugPrintf("ERR no log data, run 'log clear/start'\r\n");
        return;
    }
    if (stride == 0U)
    {
        stride = 1U;
    }

    Serial_DebugPrintf("LOG i,t_ms,x_mm,y_mm,yaw10,d1,d2,d3,d4\r\n");
    address = DEBUG_LOG_DATA_BASE;
    while ((address + DEBUG_LOG_RECORD_SIZE) <= (DEBUG_LOG_FLASH_BASE + DEBUG_LOG_FLASH_SIZE))
    {
        w0 = *(volatile uint32_t *)(address + 0U);
        if (w0 == 0xFFFFFFFFU)
        {
            break;
        }
        w1 = *(volatile uint32_t *)(address + 4U);
        w2 = *(volatile uint32_t *)(address + 8U);
        w3 = *(volatile uint32_t *)(address + 12U);
        w4 = *(volatile uint32_t *)(address + 16U);

        x_mm = (int16_t)(w1 & 0xFFFFU);
        y_mm = (int16_t)(w1 >> 16);
        yaw10 = (int16_t)(w2 & 0xFFFFU);
        d1 = (int16_t)(w2 >> 16);
        d2 = (int16_t)(w3 & 0xFFFFU);
        d3 = (int16_t)(w3 >> 16);
        d4 = (int16_t)(w4 & 0xFFFFU);

        if ((total % stride) == 0U)
        {
            Serial_DebugPrintf("%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
                (unsigned long)total,
                (unsigned long)w0,
                (long)x_mm,
                (long)y_mm,
                (long)yaw10,
                (long)d1,
                (long)d2,
                (long)d3,
                (long)d4);
            printed++;
        }

        total++;
        address += DEBUG_LOG_RECORD_SIZE;
    }

    Serial_DebugPrintf("LOG DUMP DONE total=%lu printed=%lu\r\n",
        (unsigned long)total,
        (unsigned long)printed);
}

void DebugLog_Info(void)
{
    Serial_DebugPrintf("LOG BASE=%08lX CAP=%lu COUNT=%lu RUN=%u RATE=%u Hz\r\n",
        (unsigned long)DEBUG_LOG_FLASH_BASE,
        (unsigned long)DEBUG_LOG_CAPACITY,
        (unsigned long)s_count,
        (unsigned)s_running,
        (unsigned)DEBUG_LOG_RATE_HZ);
}

uint8_t DebugLog_IsRunning(void)
{
    return s_running;
}
