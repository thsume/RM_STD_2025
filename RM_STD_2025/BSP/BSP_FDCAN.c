/**
  ******************************************************************************
  * @file       BSP_FDCAN.c/h
  * @brief      CAN文件,负责CAN通信结构体,接收,发送,解包
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Oct-17-2025     BaKa						完成BSP_FDCAN.c的编写
  *
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
	*******************************************************************************
  */

#include "BSP_FDCAN.h"

#define _double 0
#define Offline_Max 5
#define Host_computer_Angle_Setting 3.14f
#define Host_computer_Speed_Setting 30.0f
#define Host_computer_Torque_Setting 10.0f

#define get_motor_measure_DJI(ptr, data)                               \
	{                                                                  \
		(ptr)->last_ecd = (ptr)->ecd;                                  \
		(ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);           \
		(ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);     \
		(ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]); \
		(ptr)->temperate = (data)[6];                                  \
		(ptr)->ERR = (data)[7];                                        \
	}

#define get_motor_measure_DM(ptr, data)                                                                                                                      \
	{                                                                                                                                                        \
		(ptr)->ID = data[0] & 0x0F;                                                                                                                          \
		(ptr)->ERR = (data[0] >> 4) & 0x0F;                                                                                                                  \
		(ptr)->DM_ecd = (uint16_t)((uint16_t)data[1] << 8 | (uint16_t)data[2]) / 65536.0f * Host_computer_Angle_Setting * 2.f - Host_computer_Angle_Setting; \
		(ptr)->DM_speed_rpm = ((uint16_t)data[3] << 4 | (uint16_t)data[4] >> 4) / 4096.0f * Host_computer_Speed_Setting * 2.f - Host_computer_Speed_Setting; \
		(ptr)->Torque = ((uint16_t)(data[4] & 0x0F) << 8 | (uint16_t)data[5]) / 4096.0f * Host_computer_Torque_Setting * 2 - Host_computer_Torque_Setting;   \
		(ptr)->T_MOS = data[6];                                                                                                                              \
		(ptr)->T_Rotor = data[7];                                                                                                                            \
	}

#define Cir_calc(last_ecd, now_ecd, half_ecd, flag) \
	{                                               \
		if (now_ecd - last_ecd < -half_ecd)         \
			flag++;                                 \
		if (now_ecd - last_ecd > half_ecd)          \
			flag--;                                 \
	}

//SupCap_measure_t SupCap_measure;
static uint8_t Send_Message[8];
FDCAN_TxHeaderTypeDef hTxHeader;

power_manager_t power_manager = {
	.k1 = 4.91932e-8f,
	.k2 = 2.83e-7f,
	.k3 = 0.75f,
	.kr1 = 1.533e-7f,
	.kr2 = 2.02e-5f,
	.kr3 = 0.80f,
	//.energy_used = 0.0f
	.heart_beat = &power_manager_heart_beat,
	.clear_cnt = &power_manager_clear_cnt,
	.offline_max_cnt = Offline_Max,
};

motor_measure_t can1_motor[10] = {
	[0] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[1] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[2] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[3] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[4] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[5] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[6] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[7] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[8] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[9] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
};
motor_measure_t can2_motor[8] = {
	[0] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[1] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[2] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[3] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[4] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[5] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[6] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[7] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
};
static motor_measure_t can3_motor[8] = {
	[0] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[1] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[2] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[3] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[4] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[5] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[6] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
	[7] = {
		.heart_beat = &motor_heart_beat,
		.clear_cnt = &motor_clear_cnt,
		.offline_max_cnt = Offline_Max,
	},
};

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
	/* Converts a float to an unsigned int, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}

void CAN_TX_init(FDCAN_TxHeaderTypeDef *hTxHeader)
{
	hTxHeader->IdType = FDCAN_STANDARD_ID;
	hTxHeader->TxFrameType = FDCAN_DATA_FRAME;
	hTxHeader->DataLength = 0x08;
	hTxHeader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	hTxHeader->BitRateSwitch = FDCAN_BRS_OFF;
	hTxHeader->FDFormat = FDCAN_CLASSIC_CAN;
	hTxHeader->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	hTxHeader->MessageMarker = 0;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef hRxHeader;
	uint8_t rx_data[8];
	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hRxHeader, rx_data);

	if (hfdcan == &hfdcan1)
	{
		switch (hRxHeader.Identifier)
		{
		case 0x201:
			get_motor_measure_DJI(&can1_motor[0], rx_data);
			can1_motor[0].clear_cnt(&can1_motor[0]);
			break;
		case 0x202:
			get_motor_measure_DJI(&can1_motor[1], rx_data);
			can1_motor[1].clear_cnt(&can1_motor[1]);
			break;
		case 0x203:
			get_motor_measure_DJI(&can1_motor[2], rx_data);
			can1_motor[2].clear_cnt(&can1_motor[2]);
			break;
		case 0x204:
			get_motor_measure_DJI(&can1_motor[3], rx_data);
			can1_motor[3].clear_cnt(&can1_motor[3]);
			break;
		case 0x205:	//spin
			get_motor_measure_DJI(&can1_motor[4], rx_data);
			can1_motor[4].clear_cnt(&can1_motor[4]);
			break;
		#if _double
			static bool yaw_init_flag = 0;
			Cir_calc(can1_motor[4].last_ecd, can1_motor[4].ecd, 4096, can1_motor[4].flag);

     			if (yaw_init_flag == 0)
			{
				yaw_init_flag = 1;
				can1_motor[4].flag = 0;
			}

			if (can1_motor[4].flag > 1)
				can1_motor[4].flag -= 2;
			if (can1_motor[4].flag < 0)
				can1_motor[4].flag += 2;

			can1_motor[4].flag_ecd = can1_motor[4].flag * 8192 + can1_motor[4].ecd;
#else
			can1_motor[4].flag_ecd = can1_motor[4].ecd;
#endif
		case 0x206:	//rudder1
			get_motor_measure_DJI(&can1_motor[5], rx_data);
			can1_motor[5].clear_cnt(&can1_motor[5]);
			break;
		case 0x207:	//rudder2
			get_motor_measure_DJI(&can1_motor[6], rx_data);
			can1_motor[6].clear_cnt(&can1_motor[6]);
			break;
		case 0x208:	//rudder3
			get_motor_measure_DJI(&can1_motor[7], rx_data);
			can1_motor[7].clear_cnt(&can1_motor[7]);
			break;
		case 0x209: //rudder4
			get_motor_measure_DJI(&can1_motor[8], rx_data);
			can1_motor[8].clear_cnt(&can1_motor[8]);
			break;		
		case 0x210: //yaw
			get_motor_measure_DJI(&can1_motor[9], rx_data);
			can1_motor[9].clear_cnt(&can1_motor[9]);
			break;		
		case 0x102:
			// SupCap_measure.cap_out = (uint8_t)rx_data[0];
			// SupCap_measure.p_out = (uint8_t)rx_data[1]; // 输出功率
			// SupCap_measure.p_in = (uint8_t)rx_data[2];	// 输入功率
			// SupCap_measure.c_out = (uint8_t)rx_data[3]; // 输出电流
			// SupCap_measure.c_in = (uint8_t)rx_data[4];	// 输入电流
			power_manager.cap_out = (uint8_t)rx_data[0];
			power_manager.p_out = (uint8_t)rx_data[1]; // 输出功率
			power_manager.p_in = (uint8_t)rx_data[2];	// 输入功率
			power_manager.c_out = (uint8_t)rx_data[3]; // 输出电流
			power_manager.c_in = (uint8_t)rx_data[4];	//
			break;
		}
	}
	else if (hfdcan == &hfdcan2)
	{
		switch (hRxHeader.Identifier)
		{
		case 0x011:
			get_motor_measure_DM(&can2_motor[0], rx_data);
			can2_motor[0].clear_cnt(&can2_motor[0]);
			break;
		}
	}
	else if (hfdcan == &hfdcan3)
	{
		switch (hRxHeader.Identifier)
		{
		case 0x201:
			get_motor_measure_DJI(&can3_motor[0], rx_data);
			can3_motor[0].clear_cnt(&can3_motor[0]);
			break;
		case 0x202:
			get_motor_measure_DJI(&can3_motor[1], rx_data);
			can3_motor[1].clear_cnt(&can3_motor[1]);
			break;
		}
	}
}

void CAN_cmd_wheel(FDCAN_HandleTypeDef hfdcan, uint16_t wheel1, uint16_t wheel2, uint16_t wheel3, uint16_t wheel4)
{
	hTxHeader.Identifier = 0x200;

	Send_Message[0] = wheel1 >> 8;
	Send_Message[1] = wheel1;
	Send_Message[2] = wheel2 >> 8;
	Send_Message[3] = wheel2;
	Send_Message[4] = wheel3 >> 8;
	Send_Message[5] = wheel3;
	Send_Message[6] = wheel4 >> 8;
	Send_Message[7] = wheel4;

	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hTxHeader, Send_Message);
}

void CAN_cmd_rudder(FDCAN_HandleTypeDef hfdcan, int16_t rudder1, int16_t rudder2)
{
	hTxHeader.Identifier = 0x200;
  Send_Message[0] = rudder1 >> 8;
	Send_Message[1] = rudder1;
	Send_Message[2] = rudder2 >> 8;
	Send_Message[3] = rudder2;
	Send_Message[4] = 0;
	Send_Message[5] = 0;
	Send_Message[6] = 0;
	Send_Message[7] = 0;	

	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hTxHeader, Send_Message);
}

void CAN_cmd_Pitch(FDCAN_HandleTypeDef hfdcan, float pitch)
{
	static uint16_t Torque;
	Torque = float_to_uint(pitch, -10.f, 10.f, 12);

	hTxHeader.Identifier = 0x001;

	Send_Message[0] = 0;
	Send_Message[1] = 0;
	Send_Message[2] = 0;
	Send_Message[3] = 0;
	Send_Message[4] = 0;
	Send_Message[5] = 0;
	Send_Message[6] = (Torque >> 8) & 0x0F;
	Send_Message[7] = Torque;

	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hTxHeader, Send_Message);
}

void CAN_cmd_Yaw_Spin(FDCAN_HandleTypeDef hfdcan, uint16_t Yaw, uint16_t Spin)
{
	hTxHeader.Identifier = 0x1FF;

	Send_Message[0] = Yaw >> 8;
	Send_Message[1] = Yaw;
	Send_Message[2] = Spin >> 8;
	Send_Message[3] = Spin;
	Send_Message[4] = 0;
	Send_Message[5] = 0;
	Send_Message[6] = 0;
	Send_Message[7] = 0;

	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hTxHeader, Send_Message);
}

void CAN_cmd_Shooter(FDCAN_HandleTypeDef hfdcan, uint16_t fric_left, uint16_t fric_right)
{
	hTxHeader.Identifier = 0x200;

	Send_Message[0] = fric_left >> 8;
	Send_Message[1] = fric_left;
	Send_Message[2] = fric_right >> 8;
	Send_Message[3] = fric_right;
	Send_Message[4] = 0;
	Send_Message[5] = 0;
	Send_Message[6] = 0;
	Send_Message[7] = 0;

	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hTxHeader, Send_Message);
}

void CAN_cmd_SupCap(FDCAN_HandleTypeDef hfdcan, uint16_t Chassis_power_limit)
{
	hTxHeader.Identifier = 0x501;

	Send_Message[0] = Chassis_power_limit;
	Send_Message[1] = 0;
	Send_Message[2] = 0;
	Send_Message[3] = 0;
	Send_Message[4] = 0;
	Send_Message[5] = 0;
	Send_Message[6] = 0;
	Send_Message[7] = 0;

	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hTxHeader, Send_Message);
}

void CAN_cmd_Enable(FDCAN_HandleTypeDef hfdcan)
{
		hTxHeader.Identifier = 0x1;

		Send_Message[0] = 0xFF;
		Send_Message[1] = 0xFF;
		Send_Message[2] = 0xFF;
		Send_Message[3] = 0xFF;
		Send_Message[4] = 0xFF;
		Send_Message[5] = 0xFF;
		Send_Message[6] = 0xFF;
		Send_Message[7] = 0xFC;
	
		HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan, &hTxHeader, Send_Message);
}

static void motor_heart_beat(motor_measure_t *motor)
{
	motor->offline_cnt++; // 正常连接时会在can中断中清零
	if (motor->offline_cnt > motor->offline_max_cnt)
	{
		motor->offline_cnt = motor->offline_max_cnt;
		motor->init_flag = 1;
	}
}

static void motor_clear_cnt(motor_measure_t *motor)
{
	motor->offline_cnt = 0;
	motor->init_flag = 0;
}

static void power_manager_heart_beat(power_manager_t *power_manager_p)
{
	power_manager_p->offline_cnt++; // 正常连接时会在can中断中清零
	if (power_manager_p->offline_cnt > power_manager_p->offline_max_cnt)
	{
		power_manager_p->offline_cnt = power_manager_p->offline_max_cnt;
		power_manager_p->init_flag = 1;
	}
}

static void power_manager_clear_cnt(power_manager_t *power_manager_p)
{
	power_manager_p->offline_cnt = 0;
	power_manager_p->init_flag = 0;
}


motor_measure_t *get_Gimbal_Yaw_motor_measure_point(void) { return &can1_motor[4]; }
motor_measure_t *get_Gimbal_Pitch_motor_measure_point(void) { return &can2_motor[0]; }
motor_measure_t *get_shooter_left_motor_measure_point(void) { return &can3_motor[0]; }
motor_measure_t *get_shooter_right_motor_measure_point(void) { return &can3_motor[1]; }
motor_measure_t *get_shooter_spin_motor_measure_point(void) { return &can1_motor[5]; }
motor_measure_t *get_chassis_wheel_motor_measure_point(uint8_t i) { return &can1_motor[i - 1]; }
motor_measure_t *get_chassis_rudder_motor_measure_point(uint8_t i)   { return &can2_motor[i+4];  }
