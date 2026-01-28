/**
  ***************************COPYRIGHT 2023 Architect***************************
  * @file       GimbalTask.c/h
  * @brief      云台控制，包括初始化，PID计算函数，CAN发送
  * @note       该程序为1:1 Yaw轴解算
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Sep-27-2024                     1. 完成云台任务的移植?重构?
  *	 V1.0.1			Jan-19-2025			BaKa						2. 完成云台任务的优化
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ***************************COPYRIGHT 2023 Architect***************************
	********************************************嘻嘻******************************
  */

#include "GimbalTask.h"

#define middle_chassis_ecd 4714 // 618//4714

fp32 yaw_angle_error;
fp32 Pitch_angle_error;
fp32 Chassis_Yaw_angle;
fp32 MIDIA_RANGE = middle_chassis_ecd;

Gimbal_control_struct Gimbal_Control;

chassis_follow_control_t chassis_follow_control;
static fp32 chassis_yaw_angle;
bool Gyro_direction;
bool Gyro_direction_flag;
extern uint8_t Sideways_flag;
extern bool power_flag;

void Gimbal_Task(void const *argument)
{
	const TickType_t xDelay2ms = pdMS_TO_TICKS(2UL);
	TickType_t xLastWakeTime;
	xLastWakeTime = xTaskGetTickCount();
	Gimbal_pid_init(&Gimbal_Control);
	chassis_follow_pid_init();
	for (;;)
	{
		Chassis_velocity_calc();
		Chassis_Mode_control(&Main_Control);
		keystroke_gimbal();
		angle_err_calc(&Gimbal_Control);
		Gimbal_Pid_calc_and_cmd(&Gimbal_Control, &Main_Control);
		vTaskDelayUntil(&xLastWakeTime, xDelay2ms);
	}
}

void Gimbal_init(Gimbal_control_struct *Gimbal_control)
{

	Gimbal_control->Gimbal_pitch_motor.gimbal_motor_measure = get_Gimbal_Pitch_motor_measure_point();
	Gimbal_control->Gimbal_yaw_motor.gimbal_motor_measure = get_Gimbal_Yaw_motor_measure_point();
}

void angle_err_calc(Gimbal_control_struct *Gimbal_control)
{
	if (Main_Control.Gimbal_Mode == Normal_Mode || Complete_State.AI_State == 0)
	{
		//		yaw_angle_error 	 = mpu_data.USE_GYRO_YAW - Main_Control.Gimbal_Value.Gimbal_Yaw_Angle_Set;
		//		Pitch_angle_error  = mpu_data.INS_angle[2] - Main_Control.Gimbal_Value.Gimbal_Pitch_Angle_Set;
	}
	else if (Main_Control.Gimbal_Mode == AI_Aim && Complete_State.AI_State == 1)
	{
		//		yaw_angle_error		= mpu_data.USE_GYRO_YAW - PC_data.PC_AI[1];
		//		Pitch_angle_error = mpu_data.INS_angle[2] - PC_data.PC_AI[2];

		//		Main_Control.Gimbal_Value.Gimbal_Yaw_Angle_Set 		= mpu_data.USE_GYRO_YAW;
		//		Main_Control.Gimbal_Value.Gimbal_Pitch_Angle_Set 	= mpu_data.INS_angle[2];
	}

	if (yaw_angle_error > 180)
		yaw_angle_error -= 360;
	if (yaw_angle_error < -180)
		yaw_angle_error += 360;
}

void Gimbal_pid_init(Gimbal_control_struct *Gimbal_control)
{
	PID_init(&Gimbal_control->Gimbal_yaw_motor.gimbal_motor_angle_pid, PID_POSITION, Yaw_angle_pid, Yaw_angle_pid[3], Yaw_angle_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_yaw_motor.gimbal_motor_speed_pid, PID_POSITION, Yaw_speed_pid, Yaw_speed_pid[3], Yaw_speed_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_pitch_motor.gimbal_motor_angle_pid, PID_POSITION, pitch_angle_pid, pitch_angle_pid[3], pitch_angle_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_pitch_motor.gimbal_motor_speed_pid, PID_POSITION, pitch_speed_pid, pitch_speed_pid[3], pitch_speed_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_yaw_motor.AI_angle_pid, PID_POSITION, Yaw_AI_angle_pid, Yaw_AI_angle_pid[3], Yaw_AI_angle_pid[4], 160, 12.5, 1.0);
	PID_init(&Gimbal_control->Gimbal_yaw_motor.AI_speed_pid, PID_POSITION, Yaw_AI_speed_pid, Yaw_AI_speed_pid[3], Yaw_AI_speed_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_pitch_motor.AI_angle_pid, PID_POSITION, pitch_AI_angle_pid, pitch_AI_angle_pid[3], pitch_AI_angle_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_pitch_motor.AI_speed_pid, PID_POSITION, pitch_AI_speed_pid, pitch_AI_speed_pid[3], pitch_AI_speed_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_yaw_motor.rune_angle_pid, PID_POSITION, Yaw_rune_angle_pid, Yaw_rune_angle_pid[3], Yaw_rune_angle_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_yaw_motor.rune_speed_pid, PID_POSITION, Yaw_rune_speed_pid, Yaw_rune_speed_pid[3], Yaw_rune_speed_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_pitch_motor.rune_angle_pid, PID_POSITION, pitch_rune_angle_pid, pitch_rune_angle_pid[3], pitch_rune_angle_pid[4], 0, 0, 0);
	PID_init(&Gimbal_control->Gimbal_pitch_motor.rune_speed_pid, PID_POSITION, pitch_rune_speed_pid, pitch_rune_speed_pid[3], pitch_rune_speed_pid[4], 0, 0, 0);

	PID_init(&Gimbal_Control.Chassis_Follow_pid, PID_D_separate, chassis_follow_pid_param, chassis_follow_pid_param[3], chassis_follow_pid_param[4], 0, 0, 80);
}

void keystroke_gimbal(void)
{
	if (Complete_State.Gimbal_Reverse_flag_flag)
	{
		Main_Control.Gimbal_Value.Gimbal_Yaw_Angle_Set += 180;

		if (Main_Control.Gimbal_Value.Gimbal_Yaw_Angle_Set > 360)
			Main_Control.Gimbal_Value.Gimbal_Yaw_Angle_Set -= 360;
		else if (Main_Control.Gimbal_Value.Gimbal_Yaw_Angle_Set < 0)
			Main_Control.Gimbal_Value.Gimbal_Yaw_Angle_Set += 360;

		Complete_State.Gimbal_Reverse_flag_flag = 0;
		Complete_State.Keep_Unfollow = 1;
	}
}

void Chassis_Velocity_calc(void)
{
	fp32 cos_yaw, sin_yaw;

	Chassis_Yaw_angle = Gimbal_Control.Gimbal_yaw_motor.gimbal_motor_measure->ecd - MIDIA_RANGE;
	if (Chassis_Yaw_angle > 4096)
		Chassis_Yaw_angle -= 8192;
	if (Chassis_Yaw_angle < -4096)
		Chassis_Yaw_angle += 8192;
	cos_yaw = (fp32)arm_cos_f32((Chassis_Yaw_angle) / HALF_ECD_RANGE * 3.14f);
	sin_yaw = (fp32)arm_sin_f32((Chassis_Yaw_angle) / HALF_ECD_RANGE * 3.14f);

	Main_Control.Chassis_Value.Chassis_Vx = (Main_Control.Chassis_Value.Gimbal_Vx * cos_yaw - Main_Control.Chassis_Value.Gimbal_Vy * sin_yaw) * (2 * Complete_State.Gimbal_Reverse_flag - 1) * (2 * Complete_State.Chassis_reverse_flag - 1);
	Main_Control.Chassis_Value.Chassis_Vy = (Main_Control.Chassis_Value.Gimbal_Vx * sin_yaw + Main_Control.Chassis_Value.Gimbal_Vy * cos_yaw) * (2 * Complete_State.Gimbal_Reverse_flag - 1) * (2 * Complete_State.Chassis_reverse_flag - 1);
}

void Gimbal_Pid_calc_and_cmd(Gimbal_control_struct *Gimbal_control, Main_Control_t *Main_Control)
{
	Main_Control->Chassis_Value.Chassis_Follow_Gimbal = PID_calc(&Gimbal_Control.Chassis_Follow_pid, Chassis_Yaw_angle, 0);
	if (Main_Control->Gimbal_Mode == Normal_Mode || Complete_State.AI_State == 0)
	{
		PID_calc(&Gimbal_control->Gimbal_yaw_motor.gimbal_motor_angle_pid, yaw_angle_error, 0);
		PID_calc(&Gimbal_control->Gimbal_pitch_motor.gimbal_motor_angle_pid, Pitch_angle_error, 0);
		//		PID_calc(&Gimbal_control->Gimbal_yaw_motor.gimbal_motor_speed_pid		,mpu_data.INS_gyro[0]	,Gimbal_control->Gimbal_yaw_motor.gimbal_motor_angle_pid.out);
		//		PID_calc(&Gimbal_control->Gimbal_pitch_motor.gimbal_motor_speed_pid	,mpu_data.INS_gyro[2]	,Gimbal_control->Gimbal_pitch_motor.gimbal_motor_angle_pid.out);
	}
	else if (Main_Control->Gimbal_Mode == AI_Aim && Complete_State.AI_State == 1 && Complete_State.AI_Mode == 0)
	{
		PID_calc(&Gimbal_control->Gimbal_yaw_motor.AI_angle_pid, yaw_angle_error, 0);
		PID_calc(&Gimbal_control->Gimbal_pitch_motor.AI_angle_pid, Pitch_angle_error, 0);
		//		PID_calc(&Gimbal_control->Gimbal_yaw_motor.AI_speed_pid		,mpu_data.INS_gyro[0]	,Gimbal_control->Gimbal_yaw_motor.AI_angle_pid.out);
		//		PID_calc(&Gimbal_control->Gimbal_pitch_motor.AI_speed_pid	,mpu_data.INS_gyro[2]	,Gimbal_control->Gimbal_pitch_motor.AI_angle_pid.out);
	}
	else if (Main_Control->Gimbal_Mode == AI_Aim && Complete_State.AI_State == 1)
	{
		PID_calc(&Gimbal_control->Gimbal_yaw_motor.rune_angle_pid, yaw_angle_error, 0);
		PID_calc(&Gimbal_control->Gimbal_pitch_motor.rune_angle_pid, Pitch_angle_error, 0);
		//		PID_calc(&Gimbal_control->Gimbal_yaw_motor.rune_speed_pid		,mpu_data.INS_gyro[0]	,Gimbal_control->Gimbal_yaw_motor.rune_angle_pid.out);
		//		PID_calc(&Gimbal_control->Gimbal_pitch_motor.rune_speed_pid	,mpu_data.INS_gyro[2]	,Gimbal_control->Gimbal_pitch_motor.rune_angle_pid.out);
	}
#ifdef damiao
	if (Gimbal_control->Gimbal_pitch_motor.gimbal_motor_measure->ERR > 1)
	{
		CAN_cmd_Disable(hcan1);
		CAN_cmd_Clear_Error(hcan1);
		osDelay(1);
	}

	if (Gimbal_control->Gimbal_pitch_motor.gimbal_motor_measure->ERR == 0 && Main_Control->Control_type != Security_Control_Mode)
	{
		CAN_cmd_Enable(hcan1);
	}

	if (Main_Control->Control_type == Security_Control_Mode)
	{
		CAN_cmd_Disable(hcan1);
		CAN_cmd_yaw(hcan2, 0);
	}
	else if (Main_Control->Gimbal_mode == Normal_Mode || BTB_Message.AI_state == 0)
	{
	}
	else if (Main_Control->Gimbal_mode == AI_aim && BTB_Message.AI_state == 1 && BTB_Message.AI_Mode == 0)
	{
	}
	else if (Main_Control->Gimbal_mode == AI_aim && BTB_Message.AI_state == 1)
	{
	}
#else
	if (Main_Control->Control_Mode == Security_Control_Mode)
	{
	}
	else if (Main_Control->Gimbal_Mode == Normal_Mode || Complete_State.AI_State == 0)
	{
	}
	else if (Main_Control->Gimbal_Mode == AI_Aim && Complete_State.AI_State == 1 && Complete_State.AI_Mode == 0)
	{
	}
	else if (Main_Control->Gimbal_Mode == AI_Aim && Complete_State.AI_State == 1)
	{
	}
#endif
}

void chassis_follow_pid_init(void)
{
	PID_init(&chassis_follow_control.chassis_follow_pid,PID_POSITION,chassis_follow_pid_param,chassis_follow_pid_param[3],chassis_follow_pid_param[4],0,0,80);
	PID_init(&chassis_follow_control.chassis_follow_speed_pid,PID_POSITION,chassis_follow_speed_pid_param,chassis_follow_speed_pid_param[3],chassis_follow_speed_pid_param[4],0,0,0);
}

void Chassis_velocity_calc(void)
{
	fp32 cos_yaw,sin_yaw;
	
	chassis_yaw_angle = Gimbal_Control.Gimbal_yaw_motor.gimbal_motor_measure->ecd - MIDIA_RANGE;
	if(chassis_yaw_angle > 4096)	chassis_yaw_angle -= 8192;
	if(chassis_yaw_angle <-4096)	chassis_yaw_angle += 8192;
	cos_yaw = (fp32)arm_cos_f32((chassis_yaw_angle)/HALF_ECD_RANGE*3.14f);
	sin_yaw = (fp32)arm_sin_f32((chassis_yaw_angle)/HALF_ECD_RANGE*3.14f);
	
	Main_Control.Chassis_Value.Chassis_Vx = (Main_Control.Chassis_Value.Gimbal_Vx*cos_yaw - Main_Control.Chassis_Value.Gimbal_Vy*sin_yaw)*(2*Complete_State.Gimbal_Reverse_flag-1)*(2*Complete_State.Chassis_reverse_flag-1);
	Main_Control.Chassis_Value.Chassis_Vy = (Main_Control.Chassis_Value.Gimbal_Vx*sin_yaw + Main_Control.Chassis_Value.Gimbal_Vy*cos_yaw)*(2*Complete_State.Gimbal_Reverse_flag-1)*(2*Complete_State.Chassis_reverse_flag-1);
}


void Chassis_Mode_control(Main_Control_t*mode_control)
{
	if(mode_control->Chassis_Mode == Chassis_Follow)
	{
		Main_Control.Chassis_Value.Chassis_Vz = PID_calc(&chassis_follow_control.chassis_follow_pid,chassis_yaw_angle,0); 
//		PID_calc(&Chassis_control.Chassis_Follow_Speed_PID,Gimbal_control.Gimbal_yaw_motor.gimbal_motor_measure->speed_rpm,Chassis_control.Chassis_Follow_PID.out);
		
		if(Gyro_direction_flag == 1)	{ Gyro_direction = 1 - Gyro_direction ; Gyro_direction_flag = 0; }
	}
	if(mode_control->Chassis_Mode == Chassis_Unfollow)
	{
		Main_Control.Chassis_Value.Chassis_Vz = 0;
	}
	if(mode_control->Chassis_Mode == Chassis_Gyro)
	{
		if(Gyro_direction == 0)	{Main_Control.Chassis_Value.Chassis_Vz = 5000; Gyro_direction_flag = 1;}
		else 										{Main_Control.Chassis_Value.Chassis_Vz =-5000; Gyro_direction_flag = 1;}
	}
	if(Complete_State.chassis_angle_keep_flag )             Main_Control.Chassis_Value.Chassis_Vz = 0;
}

void keystroke_chassis(void)
{
	/* Q,E,R,V */
	if(Sideways_flag == 1)	MIDIA_RANGE = middle_chassis_ecd + Complete_State.Gimbal_Reverse_flag*4096 - Complete_State.Chassis_reverse_flag*4096 + 1024;
	if(Sideways_flag == 2)	MIDIA_RANGE = middle_chassis_ecd + Complete_State.Gimbal_Reverse_flag*4096 - Complete_State.Chassis_reverse_flag*4096 - 1024;
	if(Sideways_flag == 0)	MIDIA_RANGE = middle_chassis_ecd + Complete_State.Gimbal_Reverse_flag*4096 - Complete_State.Chassis_reverse_flag*4096;
	
	if(MIDIA_RANGE > 8191)		MIDIA_RANGE -=8192;
	else if(MIDIA_RANGE < 0)	MIDIA_RANGE +=8192;
	
	if(power_flag)			  					Complete_State.drift = 1;
	else 										Complete_State.drift = 0;
}
