#ifndef __LED_H
#define __LED_H

/**
 * @file LED.h
 * @brief 状态灯和板载 LED 控制接口。
 */

void LED_Init(void);
void LED_Toggle0(void);
void LED_Toggle1(void);
void LED_Toggle(void);
void LED_Toggle2(void);

#endif
