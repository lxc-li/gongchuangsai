#ifndef __USART5_H
#define __USART5_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 

/**
 * @file usart5.h
 * @brief UART5 蓝牙/HMI 通信接口。
 */

void uart5_init(u32 bound);
void UART5_SendString(char *str);
void UART5_SendArray(uint8_t *data, uint16_t len);

/* 发送固定任务码的旧版测试接口。 */
void fasong_task_code(void);

#endif
