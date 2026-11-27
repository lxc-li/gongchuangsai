#ifndef __DEBUG_LOG_H
#define __DEBUG_LOG_H

#include "stm32f4xx.h"
#include "stm32f4xx_flash.h"

/*
 * Flash 日志区：最后 512 KB，Sector 8~11，0x08080000~0x080FFFFF。
 * 当前固件约 190 KB，不会与日志区重叠。
 */
#define DEBUG_LOG_FLASH_BASE      0x08080000U
#define DEBUG_LOG_FLASH_SIZE      (512U * 1024U)
#define DEBUG_LOG_SECTOR_FIRST    FLASH_Sector_8
#define DEBUG_LOG_SECTOR_LAST     FLASH_Sector_11

/* 20 字节/条：t_ms(4) + x(2) + y(2) + yaw0.1(2) + d1..d4(2*4)。 */
#define DEBUG_LOG_RECORD_SIZE     20U
#define DEBUG_LOG_HEADER_SIZE     20U
#define DEBUG_LOG_DATA_BASE       (DEBUG_LOG_FLASH_BASE + DEBUG_LOG_HEADER_SIZE)
#define DEBUG_LOG_CAPACITY        ((DEBUG_LOG_FLASH_SIZE - 2U * DEBUG_LOG_RECORD_SIZE) / DEBUG_LOG_RECORD_SIZE)
#define DEBUG_LOG_RATE_HZ         20U
#define DEBUG_LOG_PERIOD_MS       (1000U / DEBUG_LOG_RATE_HZ)

void DebugLog_Clear(void);
void DebugLog_Start(void);
void DebugLog_Stop(void);
void DebugLog_Service(void);
void DebugLog_Dump(uint16_t stride);
void DebugLog_Info(void);
uint8_t DebugLog_IsRunning(void);

#endif
