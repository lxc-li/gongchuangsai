#include "stm32f4xx.h"                  // Device header
#include <stdio.h>
#include <stdarg.h>
#include <string.h>


uint8_t Serial_TxPacket[9];				//定义发送数据包数组，数据包格式：FF 01 02 03 04 05 06 07 08 09 FE
uint8_t Serial_RxPacket[9];				//定义接收数据包数组,接受九个数据
uint8_t Serial_RxFlag;					//定义接收数据包标志位
int code1[3] = {0,0,0};
int code2[3] = {0,0,0};

/* 调试控制台行缓冲：中断写入，主循环读取。 */
#define SERIAL_DEBUG_LINE_MAX 80U
static char s_debug_rx_line[SERIAL_DEBUG_LINE_MAX];
static volatile uint8_t s_debug_rx_len = 0U;
static char s_debug_ready_line[SERIAL_DEBUG_LINE_MAX];
static volatile uint8_t s_debug_ready = 0U;

/**
  * 函    数：USART1 端口初始化
  * 参    数：baud 波特率
  * 返 回 值：无
  */
static void Serial_InitPort(uint32_t baud)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);	//开启USART1的时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);	//开启GPIOA的时钟（对于F407，GPIO使用AHB1时钟）

	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;

	/* 配置PA9为USART1的TX (复用推挽输出) */
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);  // 将PA9配置为USART1的复用功能
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;                 // 选择PA9引脚
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;              // 设置为复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;         // 速度选择50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;            // 推挽输出
	GPIO_Init(GPIOA, &GPIO_InitStructure);                    // 初始化PA9

	/* 配置PA10为USART1的RX (上拉输入) */
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);  // 将PA10配置为USART1的复用功能
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;                // 选择PA10引脚
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;              // 设置为复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;         // 速度选择50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;            // 推挽输出（对于输入引脚，此设置不会生效，但可以保持一致）
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;              // 上拉输入
	GPIO_Init(GPIOA, &GPIO_InitStructure);                    // 初始化PA10
	
	/*USART初始化*/
	USART_InitTypeDef USART_InitStructure;					//定义结构体变量
	USART_InitStructure.USART_BaudRate = baud;				//波特率
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;	//硬件流控制，不需要
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	//模式，发送模式和接收模式均选择
	USART_InitStructure.USART_Parity = USART_Parity_No;		//奇偶校验，不需要
	USART_InitStructure.USART_StopBits = USART_StopBits_1;	//停止位，选择1位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;		//字长，选择8位
	USART_Init(USART1, &USART_InitStructure);				//将结构体变量交给USART_Init，配置USART1
	
	/*中断输出配置*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);			//开启串口接收数据的中断
	
	/*NVIC中断分组*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);			//配置NVIC为分组2
	
	/*NVIC配置*/
	NVIC_InitTypeDef NVIC_InitStructure;					//定义结构体变量
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;		//选择配置NVIC的USART1线
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//指定NVIC线路使能
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;		//指定NVIC线路的抢占优先级为0
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		//指定NVIC线路的响应优先级为0
	NVIC_Init(&NVIC_InitStructure);							//将结构体变量交给NVIC_Init，配置NVIC外设
	
	/*USART使能*/
	USART_Cmd(USART1, ENABLE);								//使能USART1，串口开始运行
}

void Serial_Init(void)
{
	Serial_InitPort(9600U);
}

void Serial_InitDebug(uint32_t baud)
{
	Serial_InitPort(baud);

	/* 用 DWT 周期计数器提供毫秒时基，不占用 SysTick/TIM。 */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0U;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t Serial_DebugGetMs(void)
{
	return DWT->CYCCNT / (SystemCoreClock / 1000U);
}

void Serial_DebugFeedByte(uint8_t byte)
{
	if ((byte == '\r') || (byte == '\n'))
	{
		if (s_debug_rx_len > 0U)
		{
			s_debug_rx_line[s_debug_rx_len] = '\0';
			memcpy(s_debug_ready_line, s_debug_rx_line, s_debug_rx_len + 1U);
			s_debug_ready = 1U;
			s_debug_rx_len = 0U;
		}
	}
	else if ((byte >= 0x20U) && (byte < 0x7FU))
	{
		if (s_debug_rx_len < (SERIAL_DEBUG_LINE_MAX - 1U))
		{
			s_debug_rx_line[s_debug_rx_len] = (char)byte;
			s_debug_rx_len++;
		}
		else
		{
			/* 超长行直接丢弃，避免缓冲区回绕。 */
			s_debug_rx_len = 0U;
		}
	}
}

uint8_t Serial_DebugReadLine(char *line, uint16_t max_len)
{
	uint32_t primask;
	uint8_t available = 0U;

	if ((line == 0) || (max_len == 0U))
	{
		return 0U;
	}

	primask = __get_PRIMASK();
	__disable_irq();
	if (s_debug_ready)
	{
		strncpy(line, s_debug_ready_line, max_len - 1U);
		line[max_len - 1U] = '\0';
		s_debug_ready = 0U;
		available = 1U;
	}
	__set_PRIMASK(primask);

	return available;
}

void Serial_DebugSendByte(uint8_t byte)
{
	USART_SendData(USART1, byte);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

void Serial_DebugSendString(const char *str)
{
	if (str == 0)
	{
		return;
	}
	while (*str != '\0')
	{
		Serial_DebugSendByte((uint8_t)*str);
		str++;
	}
}

void Serial_DebugPrintf(const char *fmt, ...)
{
	char buffer[192];
	va_list args;

	if (fmt == 0)
	{
		return;
	}

	va_start(args, fmt);
	(void)vsnprintf(buffer, sizeof(buffer), fmt, args);
	va_end(args);
	Serial_DebugSendString(buffer);
}


/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);		//将字节数据写入数据寄存器，写入后USART自动生成时序波形
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//等待发送完成
	/*下次写入数据寄存器会自动清除发送完成标志位，故此循环后，无需清除标志位*/
}


/**
  * 函    数：串口发送一个数组
  * 参    数：Array 要发送数组的首地址
  * 参    数：Length 要发送数组的长度
  * 返 回 值：无
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)		//遍历数组
	{
		Serial_SendByte(Array[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
	{
		Serial_SendByte(String[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：串口发送数据包
  * 参    数：无
  * 返 回 值：无
  * 说    明：调用此函数后，Serial_TxPacket数组的内容将加上包头（FF）包尾（FE）后，作为数据包发送出去
  */
void Serial_SendPacket(void)
{
	Serial_SendByte(0xFF);
	Serial_SendArray(Serial_TxPacket, 7);
	Serial_SendByte(0xFE);
}

/**
  * 函    数：获取串口接收数据包标志位
  * 参    数：无
  * 返 回 值：串口接收数据包标志位，范围：0~1，接收到数据包后，标志位置1，读取后标志位自动清零
  */
uint8_t Serial_GetRxFlag(void)
{
	if (Serial_RxFlag == 1)			//如果标志位为1
	{
		Serial_RxFlag = 0;
		return 1;					//则返回1，并自动清零标志位
	}
	return 0;						//如果标志位为0，则返回0
}

static uint8_t RxState = 0;		//定义表示当前状态机状态的静态变量

void set_Rxstate(uint8_t i)
{
	RxState = i;
}

/**
  * 函    数：USART1中断函数
  * 参    数：无
  * 返 回 值：无
  * 注意事项：此函数为中断函数，无需调用，中断触发后自动执行
  *           函数名为预留的指定名称，可以从启动文件复制
  *           请确保函数名正确，不能有任何差异，否则中断函数将不能进入
  */
void USART1_IRQHandler(void)
{
	static uint8_t pRxPacket = 0;	//定义表示当前接收数据位置的静态变量
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)		//判断是否是USART1的接收事件触发的中断
	{
		uint8_t RxData = USART_ReceiveData(USART1);				//读取数据寄存器，存放在接收的数据变量
		
		/* 同一路 USART1 同时喂给调试控制台行缓冲。 */
		Serial_DebugFeedByte(RxData);
		
		/*使用状态机的思路，依次处理数据包的不同部分*/
		
		/*当前状态为0，接收数据包包头*/
		if (RxState == 0)
		{
			if (RxData == 0xFF)			//如果数据确实是包头
			{
				RxState = 1;			//置下一个状态
				pRxPacket = 0;			//数据包的位置归零
			}
		}
		/*当前状态为1，接收数据包数据*/
		else if (RxState == 1)
		{
			Serial_RxPacket[pRxPacket] = RxData;	//将数据存入数据包数组的指定位置
			pRxPacket ++;				//数据包的位置自增
			if (pRxPacket >= 9)			//如果收够9个数据
			{
				RxState = 2;			//置下一个状态
			}
		}
		/*当前状态为2，接收数据包包尾*/
		else if (RxState == 2)
		{
			if (RxData == 0xFE)			//如果数据确实是包尾部
			{
				RxState = 0;			//状态归0
				Serial_RxFlag = 1;		//接收数据包标志位置1，成功接收一个数据包
			}
		}
		USART_ClearITPendingBit(USART1, USART_IT_RXNE);		//清除标志位
	}
}


