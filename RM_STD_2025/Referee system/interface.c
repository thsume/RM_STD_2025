/* *
 ******************************************************************************
 * @file       interface.c
 * @version    v1.1.0
 * @data       2021-02-25
 * @brief      实现CobeMX生成代码与个人代码的连接
 * @hardware   电容管理V1.2
 * @software   MDK-ARM Version 5.33
 ******************************************************************************
 */
#include "interface.h"
#include "referee.h"
#include "usart.h"
#include "gpio.h"
#include "fdcan.h"
#include "math.h"

FDCAN_RxHeaderTypeDef hRxHeader;
uint8_t RxData[8];

referee_unpack_robot_type referee_unpack_robot_data;
referee_unpack_shooter referee_unpack_shooter_data;
referee_unpack_chassis referee_unpack_chassis_data;

void referee_unpack_shooter_chassis_f(void)
{

	switch (robot_status.robot_id)
	{
	case 1:
		referee_unpack_robot_data.robot_corps = 1;	// 英雄
		referee_unpack_robot_data.robot_colour = 0; // 红方
		break;

	case 3:
	case 4:
	case 5:
		referee_unpack_robot_data.robot_corps = 0;	// 步兵
		referee_unpack_robot_data.robot_colour = 0; // 红方
		break;

	case 101:
		referee_unpack_robot_data.robot_corps = 1;	// 英雄
		referee_unpack_robot_data.robot_colour = 1; // 蓝方
		break;
	case 103:
	case 104:
	case 105:
		referee_unpack_robot_data.robot_corps = 0;	// 步兵
		referee_unpack_robot_data.robot_colour = 1; // 蓝方
		break;
	}
	if (referee_unpack_robot_data.robot_corps)
	{
		referee_unpack_shooter_data.shooter_cooling_heat = robot_status.shooter_barrel_cooling_value;
		referee_unpack_shooter_data.shooter_cooling_limit = robot_status.shooter_barrel_heat_limit;
		// referee_unpack_shooter_data.shooter_speed_limit = robot_status->shooter_id1_42mm_speed_limit;
	}
	else
	{
		referee_unpack_shooter_data.shooter_cooling_heat = robot_status.shooter_barrel_cooling_value;
		referee_unpack_shooter_data.shooter_cooling_limit = robot_status.shooter_barrel_heat_limit;
		// referee_unpack_shooter_data.shooter_speed_limit = robot_status->shooter_id1_17mm_speed_limit;
	}

	//	referee_unpack_shooter_data.shooter_speed_limit=referee.shoot_data_t ->bullet_speed;
	referee_unpack_robot_data.remain_HP = robot_status.current_HP;
	referee_unpack_shooter_data.shooter_cooling_rate = (uint16_t)(robot_status.shooter_barrel_cooling_value);

	referee_unpack_chassis_data.chassis_power = power_heat_data.chassis_power;
	referee_unpack_chassis_data.chassis_power_buffer = power_heat_data.buffer_energy;
	referee_unpack_chassis_data.power_chassis_output = power_heat_data.chassis_power;
	referee_unpack_chassis_data.chassis_power_limit = 0;
	if ((robot_status.chassis_power_limit) <= 120)
		referee_unpack_chassis_data.chassis_power_limit = robot_status.chassis_power_limit;
}

/************************************GPIO部分***********************************/

/************************************串口Debug部分***********************************/
int fputc(int ch, FILE *f)
{
	HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
	return ch;
}
/************************************FD-CAN部分***********************************/
