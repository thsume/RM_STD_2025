/**
  *****************************************************************************
  * @file       ChassisTask.c/h
  * @brief      底盘任务
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Oct-24-2025     BaKa            完成底盘任务的移植
  *
  *
  @verbatim
  ==============================================================================
  ==============================================================================
  @endverbatim
  ******************************************************************************
  */

#include "ChassisTask.h"

extern pid_type_def Buffer_Control_Pid;
/*********************************宏定义***************************************/
#define middle_ecd 4867
#define rudder_zero_angle1 4541 // 5502
#define rudder_zero_angle2 111	// 1309
#define pi 3.1415926535f

/*********************************全局变量*************************************/
bool last_climb_flag;
//fp32 MIDIA_RANGE = middle_ecd;
fp32 wheel_speed[4]; // 轮子速度
fp32 target_angle[2];
fp32 last_target_angle[2];
fp32 rudder_error[2];
fp32 vz_gyro_speed = 5000;
fp32 power_wheel_speed[4];
int8_t direction_flag[2] = {1, 1};
uint8_t cap_state = 0;
uint16_t power_limit;
uint8_t HP_state_flag_flag;
bool HP_state_flag = 1;
bool Last_HP_state;
bool HP_flag;
uint16_t HP_cnt;
bool START;

//bool forward_torque_flag = 0;
//   const uint16_t forward_torque_para[4] = { 6979, 7304, 6979, 4859 };
chassis_control_t chassis_control;

void Chassis_Task(void const * argument)
{
  const TickType_t xDelay4ms = pdMS_TO_TICKS( 4UL );
	TickType_t xLastWakeTime;
	xLastWakeTime = xTaskGetTickCount();
	chassis_pid_init(&chassis_control);
  for(;;)
  {
		HP_state_judge();
		velocity_clc(&chassis_control);
		climb_control(&chassis_control);
		can_transmit(wheel_speed, target_angle);
		Chassis_buffer_control();
		Buffer_Control_init();
		vTaskDelayUntil(&xLastWakeTime, xDelay4ms);  
	}
}

void HP_state_judge(void)
{
	Last_HP_state = HP_state_flag;
	for (int i = 0; i < 6; i++)
	{
		if (can2_motor[i].init_flag == 1)
			HP_state_flag_flag += 1;
	}
	if (HP_state_flag_flag == 6)
		HP_state_flag = 1;
	else
		HP_state_flag = 0;

	HP_state_flag_flag = 0;

	if (Last_HP_state == 1 && HP_state_flag == 0)
		HP_flag = 1;
	if (HP_flag)
		HP_cnt++;

	if (HP_cnt == 250)
	{
		START = 1;
		HP_flag = 0;
		HP_cnt = 0;
	}
}

void chassis_init(chassis_control_t *self)  
{
	self->wheel_motor[0] = get_chassis_wheel_motor_measure_point(0);
	self->wheel_motor[1] = get_chassis_wheel_motor_measure_point(1); 
	self->wheel_motor[2] = get_chassis_wheel_motor_measure_point(2);
	self->wheel_motor[3] = get_chassis_wheel_motor_measure_point(3); 
	self->rudder_motor[0] = get_chassis_rudder_motor_measure_point(0);
	self->rudder_motor[1] = get_chassis_rudder_motor_measure_point(1); 
}

void chassis_pid_init(chassis_control_t *self)
{
	for (uint8_t x = 0; x < 2; x++)
	{
		PID_init(&self->rudder_angle_pid[x], PID_POSITION, rudder_angle_pid_param, rudder_angle_pid_param[3], rudder_angle_pid_param[4], 0, 0, 0);
		PID_init(&self->rudder_speed_pid[x], PID_POSITION, rudder_speed_pid_param, rudder_speed_pid_param[3], rudder_speed_pid_param[4], 0, 0, 0);
	}
	PID_init(&self->wheel_speed_pid[0], PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
	PID_init(&self->wheel_speed_pid[1], PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
	PID_init(&self->wheel_speed_pid[2], PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
	PID_init(&self->wheel_speed_pid[3], PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
}

void climb_control(chassis_control_t *self)
{
	if (Complete_State.climb_flag == 1 && last_climb_flag == 0 && Complete_State.climb_angle)
	{
		for (uint8_t x = 0; x < 2; x++)
		{
			PID_init(&self->rudder_angle_pid[x], PID_POSITION, rudder_angle_pid_param, rudder_angle_pid_param[3], rudder_angle_pid_param[4], 0, 0, 0);
			PID_init(&self->rudder_speed_pid[x], PID_POSITION, rudder_speed_pid_param, rudder_speed_pid_param[3], rudder_speed_pid_param[4], 0, 0, 0);
		}

		PID_init(&self->wheel_speed_pid[0],PID_POSITION, wheel_pid_param, 16000.f, wheel_pid_param[4], 0, 0, 0); // 7000
		PID_init(&self->wheel_speed_pid[1],PID_POSITION, wheel_pid_param, 16000.f, wheel_pid_param[4], 0, 0, 0);
		PID_init(&self->wheel_speed_pid[2],PID_POSITION, wheel_pid_param, 16000.f, wheel_pid_param[4], 0, 0, 0); // 7000
		PID_init(&self->wheel_speed_pid[3],PID_POSITION, wheel_pid_param, 16000.f, wheel_pid_param[4], 0, 0, 0); // 3000
	}
	else if (Complete_State.climb_flag == 0 && last_climb_flag == 1)
	{
		for (uint8_t x = 0; x < 2; x++)
		{
			PID_init(&self->rudder_angle_pid[x],PID_POSITION, rudder_angle_pid_param, rudder_angle_pid_param[3], rudder_angle_pid_param[4], 0, 0, 0);
			PID_init(&self->rudder_speed_pid[x],PID_POSITION, rudder_speed_pid_param, rudder_speed_pid_param[3], rudder_speed_pid_param[4], 0, 0, 0);
		}

		PID_init(&self->wheel_speed_pid[0],PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
		PID_init(&self->wheel_speed_pid[1],PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
		PID_init(&self->wheel_speed_pid[2],PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
		PID_init(&self->wheel_speed_pid[3],PID_POSITION, wheel_pid_param, wheel_pid_param[3], wheel_pid_param[4], 0, 0, 0);
	}
	last_climb_flag = Complete_State.climb_flag;
}


   void velocity_clc(chassis_control_t *self)
{
	static fp32 Temporary_Angle[2];
	wheel_speed[0] = -(Main_Control.Chassis_Value.Chassis_Vx - Main_Control.Chassis_Value.Chassis_Vz);
	wheel_speed[1] = sqrtf(Main_Control.Chassis_Value.Chassis_Vx * Main_Control.Chassis_Value.Chassis_Vx + (Main_Control.Chassis_Value.Chassis_Vy + Main_Control.Chassis_Value.Chassis_Vz) * (Main_Control.Chassis_Value.Chassis_Vy + Main_Control.Chassis_Value.Chassis_Vz)) * 5 / 4.0f;
	wheel_speed[2] = (Main_Control.Chassis_Value.Chassis_Vx + Main_Control.Chassis_Value.Chassis_Vz);
	wheel_speed[3] = sqrtf(Main_Control.Chassis_Value.Chassis_Vx * Main_Control.Chassis_Value.Chassis_Vx + (Main_Control.Chassis_Value.Chassis_Vy - Main_Control.Chassis_Value.Chassis_Vz) * (Main_Control.Chassis_Value.Chassis_Vy - Main_Control.Chassis_Value.Chassis_Vz)) * 5 / 4.0f;
	if (Complete_State.climb_flag)
	{
		if (abs(self->wheel_motor[0]->speed_rpm) > (abs(self->wheel_motor[1]->speed_rpm) * 4.f / 5))
		{
			if (wheel_speed[0] > 0 && wheel_speed[0] > (abs(self->wheel_motor[1]->speed_rpm)) * 4.f / 5)
				wheel_speed[0] = abs(self->wheel_motor[1]->speed_rpm) * 4.f / 5;
			if (wheel_speed[0] < 0 && wheel_speed[0] < (-abs(self->wheel_motor[1]->speed_rpm)) * 4.f / 5)
				wheel_speed[0] = -abs(self->wheel_motor[1]->speed_rpm) * 4.f / 5;
		}
		if (abs(self->wheel_motor[2]->speed_rpm) > (abs(self->wheel_motor[1]->speed_rpm)) * 4.f / 5)
		{
			if (wheel_speed[2] > 0 && wheel_speed[2] > (abs(self->wheel_motor[1]->speed_rpm)) * 4.f / 5)
				wheel_speed[2] = abs(self->wheel_motor[1]->speed_rpm) * 4.f / 5;
			if (wheel_speed[2] < 0 && wheel_speed[2] < (-abs(self->wheel_motor[1]->speed_rpm)) * 4.f / 5)
				wheel_speed[2] = -abs(self->wheel_motor[1]->speed_rpm) * 4.f / 5;
		}

		if (wheel_speed[3] >= 4000)
			wheel_speed[3] = 4000;
		if (wheel_speed[3] <= -4000)
			wheel_speed[3] = -4000;
	}

	if ((Main_Control.Chassis_Mode == Chassis_Follow && Main_Control.Chassis_Value.Chassis_Vz != 0) || Main_Control.Chassis_Mode != Chassis_Follow)
	{
		if (Complete_State.chassis_angle_keep_flag == 0)
		{
			target_angle[0] = -atan2(Main_Control.Chassis_Value.Chassis_Vy + Main_Control.Chassis_Value.Chassis_Vz, Main_Control.Chassis_Value.Chassis_Vx) / pi * 4096 + rudder_zero_angle1;
			target_angle[1] = -atan2(Main_Control.Chassis_Value.Chassis_Vy - Main_Control.Chassis_Value.Chassis_Vz, Main_Control.Chassis_Value.Chassis_Vx) / pi * 4096 + rudder_zero_angle2;
		}
		else if (Complete_State.chassis_angle_keep_flag == 1)
		{
			Temporary_Angle[0] = -atan2(Main_Control.Chassis_Value.Chassis_Vy + Main_Control.Chassis_Value.Chassis_Vz, Main_Control.Chassis_Value.Chassis_Vx) / pi * 4096 + rudder_zero_angle1;
			Temporary_Angle[1] = -atan2(Main_Control.Chassis_Value.Chassis_Vy - Main_Control.Chassis_Value.Chassis_Vz, Main_Control.Chassis_Value.Chassis_Vx) / pi * 4096 + rudder_zero_angle2;

			if (fabsf(Temporary_Angle[0] - target_angle[0]) > 2048)
				target_angle[0] += 4096;
			if (fabsf(Temporary_Angle[1] - target_angle[1]) > 2048)
				target_angle[1] += 4096;
		}

		if (target_angle[0] >= 8192)
			target_angle[0] -= 8192;
		else if (target_angle[0] < 0)
			target_angle[0] += 8192;

		if (target_angle[1] >= 8192)
			target_angle[1] -= 8192;
		else if (target_angle[1] < 0)
			target_angle[1] += 8192;
	}
}

void can_transmit(fp32 *wheel_speed, fp32 *target_angle)
{

	if (Main_Control.Control_Mode == Security_Control_Mode || START == 0)
	{
		CAN_cmd_rudder(hfdcan2, 0, 0);
		CAN_cmd_wheel(hfdcan2, 0, 0, 0, 0);
	}
	else
	{
		rudder_error[0] = chassis_control.rudder_motor[0]->ecd - target_angle[0];
		rudder_error[1] = chassis_control.rudder_motor[1]->ecd - target_angle[1];

		if (rudder_error[0] > 2048)
			rudder_error[0] -= 4096;
		if (rudder_error[0] < -2048)
			rudder_error[0] += 4096;
		if (rudder_error[0] > 2048)
			rudder_error[0] -= 4096;
		if (rudder_error[0] < -2048)
			rudder_error[0] += 4096;
		if (rudder_error[1] > 2048)
			rudder_error[1] -= 4096;
		if (rudder_error[1] < -2048)
			rudder_error[1] += 4096;
		if (rudder_error[1] > 2048)
			rudder_error[1] -= 4096;
		if (rudder_error[1] < -2048)
			rudder_error[1] += 4096;

		if (fabsf(chassis_control.rudder_motor[0]->ecd - target_angle[0]) <= 2048 || fabsf(chassis_control.rudder_motor[0]->ecd - target_angle[0]) > 6000)
			direction_flag[0] = -1;
		else
			direction_flag[0] = 1;
		if (fabsf(chassis_control.rudder_motor[1]->ecd - target_angle[1]) <= 2048 || fabsf(chassis_control.rudder_motor[1]->ecd - target_angle[1]) > 6000)
			direction_flag[1] = -1;
		else
			direction_flag[1] = 1;

		PID_calc(&chassis_control.wheel_speed_pid[0], chassis_control.wheel_motor[0]->speed_rpm, (fp32)wheel_speed[0]);
		PID_calc(&chassis_control.wheel_speed_pid[1], chassis_control.wheel_motor[1]->speed_rpm, (fp32)direction_flag[0] * wheel_speed[1]);
		PID_calc(&chassis_control.wheel_speed_pid[2], chassis_control.wheel_motor[2]->speed_rpm, (fp32)wheel_speed[2]);
		PID_calc(&chassis_control.wheel_speed_pid[3], chassis_control.wheel_motor[3]->speed_rpm, (fp32)direction_flag[1] * wheel_speed[3]);

		for (uint8_t x = 0; x < 2; x++)
		{
			PID_calc(&chassis_control.rudder_angle_pid[x], rudder_error[x], (fp32)0);
			PID_calc(&chassis_control.rudder_speed_pid[x], chassis_control.rudder_motor[x]->speed_rpm, (fp32)chassis_control.rudder_angle_pid[x].out);
		}

		power_estimated(&power_manager, &chassis_control);
		power_control(&power_manager, &robot_status);

		CAN_cmd_rudder(hfdcan2, chassis_control.rudder_speed_pid[0].out, chassis_control.rudder_speed_pid[1].out);
		CAN_cmd_wheel(hfdcan2, power_manager.wheel_cmd_current[0], power_manager.wheel_cmd_current[1], power_manager.wheel_cmd_current[2], power_manager.wheel_cmd_current[3]);
		//		CAN_cmd_wheel(hfdcan2,chassis_control.wheel_speed_pid[0].out,chassis_control.wheel_speed_pid[1].out,chassis_control.wheel_speed_pid[2].out,chassis_control.wheel_speed_pid[3].out);
	}
}


static const fp32 coefficient = 1.99688994e-6f; //(20/16384)*(0.3)*(187/3591)/9.55
// const uint16_t forward_current_para[4] = {6979, 7304, 6979, 4859};
// bool forward_current_flag = 0;
// 上坡前馈电流 7304.34 4858.55 舵 6978.79全向


// static void judge_climb17(void)
// {
//     if (BTB_Message.Chassis_Message < 15)
//         forward_current_flag = 0;
//     else
//         forward_current_flag = 1;
// }

void power_estimated(power_manager_t *data, chassis_control_t *chassisdata)
{
	static uint8_t i = 0;
	data->estimated_total_power = 0;
	for (i = 0; i < 2; i++)
	{
		data->rudder_speed_rpm[i] = chassisdata->rudder_motor[i]->speed_rpm;
		data->rudder_cmd_current[i] = chassisdata->rudder_speed_pid[i].out;
	}
	for (i = 0; i < 4; i++)
	{
		data->wheel_speed_rpm[i] = chassisdata->wheel_motor[i]->speed_rpm;
		data->wheel_cmd_current[i] = chassisdata->wheel_speed_pid[i].out;
	}

	for (i = 0; i < 2; i++)
	{
		data->rudder_estimated_power[i] = data->rudder_speed_rpm[i] * data->rudder_cmd_current[i] * 0.0000142f + data->kr1 * data->rudder_cmd_current[i] * data->rudder_cmd_current[i] + data->kr2 * data->rudder_speed_rpm[i] * data->rudder_speed_rpm[i] + data->kr3;
		data->estimated_total_power += data->rudder_estimated_power[i];
	}
	for (i = 0; i < 4; i++)
	{
		data->wheel_estimated_power[i] = data->wheel_speed_rpm[i] * data->wheel_cmd_current[i] * 0.0000142f + data->k1 * data->wheel_cmd_current[i] * data->wheel_cmd_current[i] + data->k2 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] + data->k3;
		if (chassisdata->wheel_motor[i]->init_flag == 1)
			data->wheel_estimated_power[i] = 0;
		data->estimated_total_power += data->wheel_estimated_power[i];
	}
}

void power_control(power_manager_t *data, robot_status_t *referee_data)
{
	//	BTB_Message.v_power_flag = 1;
	static uint8_t i = 0;

	if (data->init_flag == 1 && Complete_State.drift == 0)
	{
		if (data->estimated_total_power >= referee_data->robot_level * 5 + 55) // 功率优先
		{
			data->power_scale = ((referee_data->robot_level * 5 + 55) - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]);
			for (i = 0; i < 4; i++)
			{
				data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
				fp32 b = coefficient * data->wheel_speed_rpm[i];
				fp32 c = data->k1 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
				if (data->wheel_cmd_current[i] > 0)
				{
					fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp > 16000)
						data->wheel_cmd_current[i] = 16000;

					else
						data->wheel_cmd_current[i] = temp;
				}
				else
				{
					fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp < -16000)
						data->wheel_cmd_current[i] = -16000;
					else
						data->wheel_cmd_current[i] = temp;
				}
			}
		}
	}
	else if (data->init_flag == 1 && Complete_State.drift == 1)
	{
		if (data->estimated_total_power >= 60 + (power_heat_data.buffer_energy - 30) * 6)
		{
			data->power_scale = (60 + (power_heat_data.buffer_energy - 30) * 6 - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]);
			for (i = 0; i < 4; i++)
			{
				data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
				fp32 b = coefficient * data->wheel_speed_rpm[i];
				fp32 c = data->k1 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
				if (data->wheel_cmd_current[i] > 0)
				{
					fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp > 16000)
						data->wheel_cmd_current[i] = 16000;
					else
						data->wheel_cmd_current[i] = temp;
				}
				else
				{
					fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp < -16000)
						data->wheel_cmd_current[i] = -16000;
					else
						data->wheel_cmd_current[i] = temp;
				}
			}
		}
	}
	// else if (data->energy_used >= 20000)
	// {
	//     if (data->estimated_total_power >= 35)
	//     {
	//         data->power_scale = (35 - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]);
	//         for (i = 0; i < 4; i++)
	//         {
	//             data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
	//             fp32 b = coefficient * data->wheel_speed_rpm[i];
	//             fp32 c = data->k1 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
	//             if (data->wheel_cmd_current[i] > 0)
	//             {
	//                 fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
	//                 if (temp > 16000)
	//                     data->wheel_cmd_current[i] = 16000;

	//                 else
	//                     data->wheel_cmd_current[i] = temp;
	//             }
	//             else
	//             {
	//                 fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
	//                 if (temp < -16000)
	//                     data->wheel_cmd_current[i] = -16000;
	//                 else
	//                     data->wheel_cmd_current[i] = temp;
	//             }
	//         }
	//     }
	// }
	else if (Complete_State.drift && Complete_State.v_power_flag)
	{
		if (data->estimated_total_power >= referee_data->chassis_power_limit + 220 + Buffer_Control_Pid.out) // ȷ¶¨ʇ·񴳓ڗ¹¦
		{
			data->power_scale = (referee_data->chassis_power_limit + 220 + Buffer_Control_Pid.out - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]); // 111

			for (i = 0; i < 4; i++)
			{
				data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
				fp32 b = coefficient * data->wheel_speed_rpm[i];
				fp32 c = data->k1 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
				if (data->wheel_cmd_current[i] > 0)
				{
					fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp > 16000)
						data->wheel_cmd_current[i] = 16000;
					else
						data->wheel_cmd_current[i] = temp;
				}
				else
				{
					fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp < -16000)
						data->wheel_cmd_current[i] = -16000;
					else
						data->wheel_cmd_current[i] = temp;
				}
			}
		}
	}
	else if (Complete_State.climb_flag && Complete_State.v_power_flag)
	{
		if (data->estimated_total_power >= 400)
		{
			data->power_scale = (400 - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]);
			for (i = 0; i < 4; i++)
			{
				data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
				fp32 b = coefficient * data->wheel_speed_rpm[i];
				fp32 c = data->k1 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
				if (data->wheel_cmd_current[i] > 0)
				{
					fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp > 16000)
						data->wheel_cmd_current[i] = 16000;
					else
						data->wheel_cmd_current[i] = temp;
				}
				else
				{
					fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
					if (temp < -16000)
						data->wheel_cmd_current[i] = -16000;
					else
						data->wheel_cmd_current[i] = temp;
				}
			}
		}
	}
	// else if (BTB_Message.drift && BTB_Message.v_power_flag)
	// {
	// 	if (forward_current_flag)
	// 	{
	// 		fp32 original_currents[4];
	// 		for (i = 0; i < 4; i++)
	// 		{
	// 			original_currents[i] = data->wheel_cmd_current[i];

	// 			fp32 feedforward = forward_current_para[i];
	// 			if (data->wheel_speed_rpm[i] < 0)
	// 			{
	// 				feedforward = -feedforward;
	// 			}

	// 			data->wheel_cmd_current[i] = original_currents[i] + feedforward;
	// 		}

	// 		// 重新计算包含前馈的总功率
	// 		data->estimated_total_power = 0;
	// 		for (i = 0; i < 2; i++)
	// 		{
	// 			data->estimated_total_power += data->rudder_estimated_power[i];
	// 		}
	// 		for (i = 0; i < 4; i++)
	// 		{
	// 			data->wheel_estimated_power[i] = data->k1 * data->wheel_cmd_current[i] * data->wheel_cmd_current[i] +
	// 											 data->k2 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] +
	// 											 data->wheel_speed_rpm[i] * data->wheel_cmd_current[i] * coefficient + data->k3;
	// 			if (Chassis_control.wheel_motor[i]->init_flag == 1)
	// 				data->wheel_estimated_power[i] = 0;
	// 			data->estimated_total_power += data->wheel_estimated_power[i];
	// 		}
	// 	}

	// 	if (data->estimated_total_power >= referee_data->chassis_power_limit + 160 + Buffer_Control_Pid.out)
	// 	{
	// 		data->power_scale = (referee_data->chassis_power_limit + 160 + Buffer_Control_Pid.out - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]);

	// 		for (i = 0; i < 4; i++)
	// 		{
	// 			data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
	// 			fp32 b = coefficient * data->wheel_speed_rpm[i];
	// 			fp32 c = data->k2 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
	// 			if (data->wheel_cmd_current[i] > 0)
	// 			{
	// 				fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
	// 				if (temp > 16000)
	// 					data->wheel_cmd_current[i] = 16000;
	// 				else
	// 					data->wheel_cmd_current[i] = temp;
	// 			}
	// 			else
	// 			{
	// 				fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * k1);
	// 				if (temp < -16000)
	// 					data->wheel_cmd_current[i] = -16000;
	// 				else
	// 					data->wheel_cmd_current[i] = temp;
	// 			}
	// 		}
	// 	}
	// }
	else if (data->estimated_total_power >= referee_data->chassis_power_limit - 5 + Buffer_Control_Pid.out && data->cap_out <= 20)
	{
		data->power_scale = (referee_data->chassis_power_limit - 5 + Buffer_Control_Pid.out - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]);
		for (i = 0; i < 4; i++)
		{
			data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
			fp32 b = coefficient * data->wheel_speed_rpm[i];
			fp32 c = data->k1 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
			if (data->wheel_cmd_current[i] > 0)
			{
				fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
				if (temp > 16000)
					data->wheel_cmd_current[i] = 16000;
				else
					data->wheel_cmd_current[i] = temp;
			}
			else
			{
				fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
				if (temp < -16000)
					data->wheel_cmd_current[i] = -16000;
				else
					data->wheel_cmd_current[i] = temp;
			}
		}
	}
	else if (data->estimated_total_power >= referee_data->chassis_power_limit + Buffer_Control_Pid.out)
	{
		data->power_scale = (referee_data->chassis_power_limit + Buffer_Control_Pid.out - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]) / (data->estimated_total_power - data->rudder_estimated_power[1] - data->rudder_estimated_power[0]);
		for (i = 0; i < 4; i++)
		{
			data->zoom_power[i] = data->wheel_estimated_power[i] * data->power_scale;
			fp32 b = coefficient * data->wheel_speed_rpm[i];
			fp32 c = data->k1 * data->wheel_speed_rpm[i] * data->wheel_speed_rpm[i] - data->zoom_power[i] + data->k3;
			if (data->wheel_cmd_current[i] > 0)
			{
				fp32 temp = (-b + sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
				if (temp > 16000)
					data->wheel_cmd_current[i] = 16000;
				else
					data->wheel_cmd_current[i] = temp;
			}
			else
			{
				fp32 temp = (-b - sqrt(b * b - 4 * data->k1 * c)) / (2 * data->k1);
				if (temp < -16000)
					data->wheel_cmd_current[i] = -16000;
				else
					data->wheel_cmd_current[i] = temp;
			}
		}
	}
}

fp32 buffer_forecast;

static void Chassis_buffer_control(void)
{
    buffer_forecast = KalmanFilter(&kalman_buffer, power_heat_data.buffer_energy);
    PID_calc(&Buffer_Control_Pid, power_heat_data.buffer_energy, 35);
}

static void Buffer_Control_init(void)
{
    PID_init(&Buffer_Control_Pid, PID_POSITION, Buffer_PID, Buffer_PID[3], Buffer_PID[4], 0, 0, 0);
    kalmanCreate(&kalman_buffer, 0, 0);
}
