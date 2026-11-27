#ifndef __OLED_H
#define __OLED_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 

/**
 * @file OLED.h
 * @brief 软件 I2C OLED 显示接口。
 *
 * 当前路径工程未调用 OLED，保留供状态显示和调试扩展使用。
 */

void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

#endif


