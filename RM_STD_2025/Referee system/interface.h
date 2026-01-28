#ifndef __interface_H
#define __interface_H

#include "main.h"
#include "referee_usart.h"
#include <stdio.h>
typedef struct
{
	uint8_t robot_colour; // 0X00: 红色 0X01：蓝色
	uint8_t robot_corps;  // 己方兵种 0X00: 步兵 0X01：英雄
	uint16_t remain_HP;	  // 当前血量

} referee_unpack_robot_type;

typedef struct
{
	uint16_t shooter_cooling_heat;	// 枪口当前热量
	uint16_t shooter_cooling_limit; // 枪口热量限制
	uint16_t shooter_speed_limit;	// 枪口速度限制
	uint16_t shooter_cooling_rate;	// 枪口当前速度

} referee_unpack_shooter;

typedef struct
{
	uint8_t chassis_power; // 底盘当前功率

	uint8_t chassis_power_buffer; // 底盘缓冲功率
	uint16_t chassis_power_limit; // 底盘功率限制
	uint8_t power_chassis_output; // 底盘供电状态  1 为有 24V 输出，0 为无 24v 输出

} referee_unpack_chassis;

/* 串口接收缓冲区 */
extern uint8_t rx_buffer[2][USART_RX_BUF_LENGHT];

void ADC_Mean(void);
void ADC_Start(void);

void referee_unpack_shooter_chassis_f(void);
extern uint16_t ADC_Mean_Buff[];
extern referee_unpack_shooter referee_unpack_shooter_data;
extern referee_unpack_chassis referee_unpack_chassis_data;
extern referee_unpack_robot_type referee_unpack_robot_data;
void FDCAN1_Config(void);

#endif /*__interface_H */
