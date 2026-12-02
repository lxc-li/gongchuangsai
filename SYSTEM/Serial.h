#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>

extern uint8_t Serial_TxPacket[];
extern uint8_t Serial_RxPacket[];
extern int code1[3];
extern int code2[3];
extern uint8_t Serial_RxFlag;	

/**
 * @file Serial.h
 * @brief USART1 简单收发和 9 字节数据包接口。
 */

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);
void set_Rxstate(uint8_t i);

void Serial_SendPacket(void);
uint8_t Serial_GetRxFlag(void);

/* UART5 调试控制台：115200 8N1，PC12=TX，PD2=RX，供 DebugConsole 使用。 */
void Serial_InitDebug(uint32_t baud);
void Serial_DebugFeedByte(uint8_t byte);
uint8_t Serial_DebugReadLine(char *line, uint16_t max_len);
void Serial_DebugSendString(const char *str);
void Serial_DebugPrintf(const char *fmt, ...);
uint32_t Serial_DebugGetMs(void);

#endif
