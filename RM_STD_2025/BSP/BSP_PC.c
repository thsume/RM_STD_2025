/**
  *****************************************************************************
  * @file       BSP_PC.c/h
  * @brief      PC通信，包括初始化，发送,接收
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Oct-20-2025	    BaKa       			完成PC通信部分的移植
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ******************************************************************************
  */

#include "BSP_PC.h"
#include "usbd_cdc_if.h"

static bool last_AI_State;
static uint8_t AI_Cnt;

// static member_Armor_ID_enum member_Aromr_ID;

PC_data_t PC_data = {
	.heart_beat = &pc_heart_beat,
	.clear_cnt = &pc_clear_cnt,
	.offline_max_cnt = PC_Offline_Max,

}; /*妙算返回数据*/

static void PC_Parsing_Data(uint8_t *pc_data_buf, PC_data_t *pc_data)
{
	if (pc_data_buf == NULL || pc_data == NULL)
	{
		return;
	}
	if (pc_data_buf[0] == 0xAA)
	{
		last_AI_State = Complete_State.AI_State;
		//			switch(pc_data_buf[7]%10)
		//			{
		//				case 0:member_Aromr_ID=	No_0_Null		;break;	//未识别
		//				case 1:member_Aromr_ID=	No_1_Hero		;break;	//英雄
		//				case 2:member_Aromr_ID=	No_2_Engineer	;break;	//工程
		//				case 3:member_Aromr_ID=	No_3_Infantry	;break;	//步兵3
		//				case 4:member_Aromr_ID=	No_4_Infantry	;break;	//步兵4
		//				case 5:member_Aromr_ID=	No_5_Infantry	;break;	//步兵5
		//				case 6:member_Aromr_ID=	No_6_BuffRune	;break;	//打符
		//				case 7:member_Aromr_ID=	No_7_Sentry		;break;	//哨兵
		//				case 8:member_Aromr_ID=	No_8_Outpost	;break;	//前哨站
		//				case 9:member_Aromr_ID=	No_9_Base		;break;	//基地
		//			}
		if ((fabsf(pc_data_buf[4] + pc_data_buf[5] * 0.01f - 90.0f) < 45) && (pc_data_buf[7] % 10 != 0))
		{
			Complete_State.AI_State = 1;
			AI_Cnt = 0;

			{
				pc_data->PC_AI[1] = pc_data_buf[1] * 100 + pc_data_buf[2] + pc_data_buf[3] * 0.01f; // yaw轴角度差
				pc_data->PC_AI[2] = pc_data_buf[4] + pc_data_buf[5] * 0.01f - 90;					// pitch轴角度差
				pc_data->PC_AI[3] = (float)(pc_data_buf[6] * 10.0f);								// 距离
				pc_data->PC_AI[4] = (float)pc_data_buf[7];
				pc_data->PC_AI[5] = (int16_t)pc_data_buf[7] % 1000 / 100;
			}
		}
		else
		{
			Complete_State.AI_State = 0;
		}

		if (last_AI_State == 1 && Complete_State.AI_State == 0)
		{
			AI_Cnt++;
		}

		if (Complete_State.AI_Mode == 2)
		{
			if (AI_Cnt < 66)
				Complete_State.AI_State = 1;
			else
				Complete_State.AI_State = 0;
		}
	}
}

/**
 * @brief          视觉发送数据
 * @param[in]      none
 * @retval         none
 */
void SendData_PC(void)
{
	uint8_t Robot_to_PC[10];

	static uint8_t BulletSpeed = 23.0f; // AAA
	static bool pvp_colour;

	if (Complete_State.colour == 1)
		pvp_colour = (uint8_t)(0); // 红0蓝1
	else if (Complete_State.colour == 0)
		pvp_colour = (uint8_t)(1);
	//
	Robot_to_PC[0] = 0xAA; // 帧头
	Robot_to_PC[9] = 0xAF; // 帧尾
	//
	//	Robot_to_PC[1] = (uint8_t)(mpu_data.USE_GYRO_YAW/100);  //自瞄 yaw角度
	//	Robot_to_PC[2] = (uint8_t)(mpu_data.USE_GYRO_YAW-((uint8_t)(mpu_data.USE_GYRO_YAW/100))*100);
	//	Robot_to_PC[3] = (uint8_t)(mpu_data.USE_GYRO_YAW*100-((uint8_t) mpu_data.USE_GYRO_YAW     )*100);   //自瞄  距离 高八位
	//
	//	Robot_to_PC[4] = (uint8_t)(mpu_data.INS_angle[2]+ 90);   //  低八位
	//	Robot_to_PC[5] = (uint8_t)(fabsf((mpu_data.INS_angle[2]-((int8_t)mpu_data.INS_angle[2]))*100.0f));

	Robot_to_PC[6] = pvp_colour + Complete_State.AI_Mode * 10;
	Robot_to_PC[7] = BulletSpeed * 10; // 自瞄  射速 高八位
	Robot_to_PC[8] = Robot_to_PC[1] + Robot_to_PC[2] + Robot_to_PC[3] + Robot_to_PC[4] + Robot_to_PC[5] + Robot_to_PC[6] + Robot_to_PC[7];

	CDC_Transmit_HS(Robot_to_PC, sizeof(*Robot_to_PC));
}

void PC_Recvive_Data(uint8_t *Buff, const uint32_t *Len)
{
	PC_Parsing_Data(Buff, &PC_data);
}

/**
 * @brief          妙算心跳包
 * @param[in]      none
 * @retval         none
 */
static void pc_heart_beat(PC_data_t *pc_data)
{
	pc_data->offline_cnt++; // 正常连接时会在can中断中清零
	if (pc_data->offline_cnt > pc_data->offline_max_cnt)
	{
		pc_data->offline_cnt = pc_data->offline_max_cnt;
		pc_data->init_flag = 1;
	}

	if (pc_data->offline_cnt == pc_data->offline_max_cnt)
		Complete_State.AI_State = 0;
}

static void pc_clear_cnt(PC_data_t *pc_data)
{
	pc_data->offline_cnt = 0;
	pc_data->init_flag = 0;
}
/**
 * @brief          返回妙算指针
 * @param[in]      none
 * @retval         none
 */
const PC_data_t *get_PC_point(void)
{
	return &PC_data;
}
