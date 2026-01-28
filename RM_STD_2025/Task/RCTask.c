/**
  *****************************************************************************
  * @file       RCTask.c/h
  * @brief      翻译遥控器对整车的控制
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Oct-20-2025     BaKa            完成遥控器任务的移植
  *
  *
  @verbatim
  ==============================================================================
  ==============================================================================
  @endverbatim
  ******************************************************************************
  */

#include "RCTask.h"
#include "GimbalTask.h"

static bool G_flag;
static bool Z_flag;
static bool V_flag;
static bool R_flag;
static bool F_flag;
static bool B_flag;
static bool C_flag;

bool Gimbal_AI_flag;
bool CH4_UP_flag;
bool protection_flag;
bool Friction_flag; // 摩擦轮标志位
bool power_flag;	// 电容标志位

uint8_t Sideways_flag; // 侧身标志位
uint8_t one_shoot_cnt;
uint16_t shoot_flag;
bool last_KM_state;
bool RC_state;
bool last_RC_state;
bool stop_flag;
bool yaw_flag; 

fp32 p1 = 4.209e-05;
fp32 p2 = -8.132e-18;
fp32 p3 = 15.87;
fp32 p4 = 4.596e-13;
fp32 speed_num_x, speed_num_y;
fp32 Delta_Yaw_Angle, Delta_Pitch_Angle;
extern chassis_follow_control_t chassis_follow_control;

void RC_Task(void const *argument)
{
	const TickType_t xDelay2ms = pdMS_TO_TICKS(2UL);
	TickType_t xLastWakeTime;
	xLastWakeTime = xTaskGetTickCount();
	for (;;)
	{
		vTaskDelayUntil(&xLastWakeTime, xDelay2ms);
	}
}

void angle_set_calc(Main_Control_t *mode_control) // 目标角度计算
{
	// 云台目标角度计算
	if (mode_control->Gimbal_Mode == AI_Aim && Complete_State.AI_State == 1) // 自瞄模式下的云台运动
	{
		mode_control->Gimbal_Value.Gimbal_Pitch_Angle_Set = PC_data.PC_AI[2];
		mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set = PC_data.PC_AI[1];
	}
	if (mode_control->Gimbal_Mode == Normal_Mode || Complete_State.AI_State == 0) // 一般模式下的云台运动
	{

		mode_control->Gimbal_Value.Gimbal_Pitch_Angle_Set += Delta_Pitch_Angle;
		mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set += Delta_Yaw_Angle;
	}
	// 整圈处理
	if (mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set >= 360.0f)
		mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set -= 360.0f;
	if (mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set <= 0.0f)
		mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set += 360.0f;
	// 电控限位
	if (mode_control->Gimbal_Value.Gimbal_Pitch_Angle_Set > 17)
		mode_control->Gimbal_Value.Gimbal_Pitch_Angle_Set = 17;
	if (mode_control->Gimbal_Value.Gimbal_Pitch_Angle_Set < -39)
		mode_control->Gimbal_Value.Gimbal_Pitch_Angle_Set = -39;
}

void control_method(Main_Control_t *mode_control) // 控制当前模式   安全/遥控/键鼠
{
	if (rc_ctrl.s[1] == 1)
	{
		mode_control->Control_Mode = KM_Control_Mode;
		Complete_State.Safe_Mode = 1;
	}
	else if (rc_ctrl.s[1] == 3)
	{
		mode_control->Control_Mode = RC_Control_Mode;
		Complete_State.Safe_Mode = 1;
	}
	else
	{
		mode_control->Control_Mode = Security_Control_Mode;
		Complete_State.Safe_Mode = 0;
	}
}

void RC_Control(Main_Control_t *mode_control)
{
	/*****************************底盘控制*********************************/
	// 类型控制
	if (rc_ctrl.s[0] == 3 || protection_flag == 0)
		mode_control->Chassis_Mode = Chassis_Follow;
	if (rc_ctrl.s[0] == 1 && protection_flag == 1)
		mode_control->Chassis_Mode = Chassis_Unfollow;
	if (rc_ctrl.s[0] == 2 && protection_flag == 1)
		mode_control->Chassis_Mode = Chassis_Gyro;
	if (rc_ctrl.s[0] == 3)
		protection_flag = 1;
	// 具体运动控制
	mode_control->Chassis_Value.Gimbal_Vx = 32 * (fp32)rc_ctrl.ch[1];
	mode_control->Chassis_Value.Gimbal_Vy = -32 * (fp32)rc_ctrl.ch[0];

	if (mode_control->Chassis_Value.Gimbal_Vx >= 8000)
		mode_control->Chassis_Value.Gimbal_Vx = 8000;
	if (mode_control->Chassis_Value.Gimbal_Vx <= -8000)
		mode_control->Chassis_Value.Gimbal_Vx = -8000;
	if (mode_control->Chassis_Value.Gimbal_Vy >= 8000)
		mode_control->Chassis_Value.Gimbal_Vy = 8000;
	if (mode_control->Chassis_Value.Gimbal_Vy <= -8000)
		mode_control->Chassis_Value.Gimbal_Vy = -8000;

	 if (fabsf(chassis_follow_control.chassis_follow_pid.error[0]) > 100)
		yaw_flag = 1;
	 if (last_RC_state == 1 && RC_state == 0 && !yaw_flag)
	 	stop_flag = 1;
	 else
	 {
	 	last_RC_state = RC_state;
	 	stop_flag = 0;
	 	yaw_flag = 0;
	 }
	 RC_state = abs(rc_ctrl.ch[0]) > 35 || abs(rc_ctrl.ch[1]) > 35;

	 if (stop_flag && mode_control->Chassis_Mode == Chassis_Follow)
	 	Complete_State.chassis_angle_keep_flag = 1;
	 else
	 	Complete_State.chassis_angle_keep_flag = 0;
	/*****************************发射控制*********************************/

	if (rc_ctrl.s[0] == 1)
		mode_control->Shooter_Mode = Fuze_On;								// 摩擦轮旋转
	if (mode_control->Gimbal_Mode == AI_Aim && Complete_State.AI_Mode == 0) // 自动发射
	{
		if (PC_data.PC_AI[5])
			shoot_flag++;
		else
			shoot_flag = 0;
		if (shoot_flag < 250 && shoot_flag >= 1)
			mode_control->Shooter_Mode = Keep_Shoot; // one_shoot
		else if (shoot_flag >= 250)
			mode_control->Shooter_Mode = Keep_Shoot;
		else
		{
			if (rc_ctrl.s[0] == 1 && CH4_down && one_shoot_cnt == 0)
				mode_control->Shooter_Mode = One_Shoot;
			else if (rc_ctrl.s[0] == 1 && CH4_down == 0)
				one_shoot_cnt = 0;
			if (rc_ctrl.s[0] == 1 && CH4_down)
				one_shoot_cnt++;
			if (one_shoot_cnt >= 250)
				one_shoot_cnt = 250;
			if (one_shoot_cnt == 250)
				mode_control->Shooter_Mode = Keep_Shoot;
		}
	}
	else
	{
		if (rc_ctrl.s[0] == 1 && CH4_down && one_shoot_cnt == 0)
		{
			mode_control->Shooter_Mode = One_Shoot;
			Complete_State.Shoot_Keep = 1;
		}
		else if (rc_ctrl.s[0] == 1 && CH4_down == 0)
			one_shoot_cnt = 0;
		if (rc_ctrl.s[0] == 1 && CH4_down)
			one_shoot_cnt++;
		if (one_shoot_cnt >= 250)
			one_shoot_cnt = 250;
		if (one_shoot_cnt == 250)
			mode_control->Shooter_Mode = Keep_Shoot;
	}

	if (rc_ctrl.s[0] != 1)
		mode_control->Shooter_Mode = Stop_Fire;

	/*****************************云台控制*********************************/
	// 类型控制
	if (CH4_up && CH4_UP_flag == 1)
	{
		CH4_UP_flag = 0;
		Gimbal_AI_flag = 1 - Gimbal_AI_flag;
	}
	else if (CH4_up == 0)
	{
		CH4_UP_flag = 1;
	}
	if (Gimbal_AI_flag == 0 || Complete_State.AI_State == 0)
		mode_control->Gimbal_Mode = Normal_Mode;
	if (Gimbal_AI_flag == 1 && Complete_State.AI_State == 1)
		mode_control->Gimbal_Mode = AI_Aim;
	// 具体运动控制
	Delta_Yaw_Angle = -0.0006 * rc_ctrl.ch[2];	 // 0.0006
	Delta_Pitch_Angle = -0.0006 * rc_ctrl.ch[3]; // 0.0006

	angle_set_calc(&Main_Control);
}

/*键鼠模式*/
void KM_Control(Main_Control_t *mode_control)
{
	/*****************************底盘控制*********************************/
	if (Key_Check(key_C) && C_flag == 1 && Complete_State.v_power_flag)
	{
		C_flag = 0;
		power_flag = 1 - power_flag;
	}
	else if (Key_Check(key_C) == 0)
	{
		C_flag = 1;
	}
	if (!Complete_State.v_power_flag)
		power_flag = 0;

	if (Key_Check(key_Q))
		Sideways_flag = 1;
	else if (Key_Check(key_E))
		Sideways_flag = 2;
	else
		Sideways_flag = 0;

	if (Key_Check(key_W))
		speed_num_x += 1; // 前
	if (Key_Check(key_S))
		speed_num_x -= 1; // 后
	if (Key_Check(key_A))
		speed_num_y += 1; // 左
	if (Key_Check(key_D))
		speed_num_y -= 1;								// 右
	if (Key_Check(key_W) == 0 && Key_Check(key_S) == 0) // 减速
	{
		if (speed_num_x >= 4)
			speed_num_x -= 4;
		else if (speed_num_x <= -4)
			speed_num_x += 4;
		else if (speed_num_x > -4 && speed_num_x < 4)
			speed_num_x = 0;
	}
	if (Key_Check(key_A) == 0 && Key_Check(key_D) == 0) // 减速
	{
		if (speed_num_y >= 4)
			speed_num_y -= 4;
		else if (speed_num_y <= -4)
			speed_num_y += 4;
		else if (speed_num_y > -4 && speed_num_y < 4)
			speed_num_y = 0;
	}
	// 限幅操作

	LimitMax(speed_num_x, 500);
	LimitMax(speed_num_y, 500);
	mode_control->Chassis_Value.Gimbal_Vx = p1 * speed_num_x * speed_num_x * speed_num_x + p2 * speed_num_x * speed_num_x + p3 * speed_num_x + p4; // ？？？？
	mode_control->Chassis_Value.Gimbal_Vy = p1 * speed_num_y * speed_num_y * speed_num_y + p2 * speed_num_y * speed_num_y + p3 * speed_num_y + p4;

	if (Key_Check(key_SHIFT))
		mode_control->Chassis_Mode = Chassis_Gyro;
	else if (Key_Check(key_X))
		mode_control->Chassis_Mode = Chassis_Unfollow;
	else
		mode_control->Chassis_Mode = Chassis_Follow;

	if (Complete_State.Keep_Unfollow && mode_control->Chassis_Mode != Chassis_Gyro) // ？？？？？？
	{
		if (fabs(Complete_State.yaw_angle_error) > 10)
		{
			mode_control->Chassis_Mode = Chassis_Unfollow;
		}
		else if (fabs(Complete_State.yaw_angle_error) < 10)
		{
			mode_control->Chassis_Mode = Chassis_Follow;
			Complete_State.Keep_Unfollow = 0;
		}
	}

	if (Key_Check(key_V) && V_flag == 1)
	{
		V_flag = 0;
		Complete_State.Chassis_reverse_flag = 1 - Complete_State.Chassis_reverse_flag;
	}
	else if (Key_Check(key_V) == 0)
		V_flag = 1;

	/*****************************云台控制*********************************/
	if (Key_Check(key_R) && R_flag == 1)
	{
		R_flag = 0;
		Complete_State.Gimbal_Reverse_flag = 1 - Complete_State.Gimbal_Reverse_flag;
		Complete_State.Gimbal_Reverse_flag_flag = 1;
	} // gim_reverse_flag,
	else if (Key_Check(key_R) == 0)
		R_flag = 1;

	if (rc_ctrl.press_r)
		mode_control->Gimbal_Mode = AI_Aim;
	else
		mode_control->Gimbal_Mode = Normal_Mode;

	mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set = -0.005 * rc_ctrl.x;
	mode_control->Gimbal_Value.Gimbal_Pitch_Angle_Set = -0.01 * rc_ctrl.y;

	angle_set_calc(&Main_Control);

	/*****************************发射控制*********************************/
	if (Key_Check(key_Z) && Z_flag == 1)
	{
		Z_flag = 0;
		Friction_flag = 1 - Friction_flag;
	} // 摩擦轮开关控制
	else if (Key_Check(key_Z) == 0)
		Z_flag = 1;

	if (Friction_flag == 1)
		mode_control->Shooter_Mode = Fuze_On;
	if (Key_Check(key_F) && F_flag == 1)
	{
		Complete_State.Fire_Control = 1 - Complete_State.Fire_Control;
		F_flag = 0;
	} // 火控
	else if (Key_Check(key_F) == 0)
		F_flag = 1;

	if (Main_Control.Gimbal_Mode == AI_Aim && Complete_State.AI_Mode == 0 && Complete_State.Fire_Control) // 自动发射
	{

		if (PC_data.PC_AI[5] && Friction_flag == 1 && rc_ctrl.press_l && one_shoot_cnt == 0)
			mode_control->Shooter_Mode = One_Shoot;
		else
			one_shoot_cnt = 0;

		if (PC_data.PC_AI[5] && Friction_flag == 1 && rc_ctrl.press_l)
			one_shoot_cnt++;
		if (one_shoot_cnt >= 1)
			one_shoot_cnt = 1;
		if (one_shoot_cnt == 1)
			mode_control->Shooter_Mode = Keep_Shoot;
	}
	else
	{
		if (Friction_flag == 1 && rc_ctrl.press_l && one_shoot_cnt == 0)
		{
			mode_control->Shooter_Mode = One_Shoot;
			Complete_State.Shoot_Keep = 1;
		}
		else if (rc_ctrl.press_l == 0)
			one_shoot_cnt = 0;

		if (Friction_flag == 1 && rc_ctrl.press_l)
			one_shoot_cnt++;
		if (one_shoot_cnt >= 75)
			one_shoot_cnt = 75;
		if (one_shoot_cnt == 75)
			mode_control->Shooter_Mode = Keep_Shoot;
	}
	if (Friction_flag == 0)
		mode_control->Shooter_Mode = Stop_Fire;
	/*****************************自瞄控制*********************************/
	if (Key_Check(key_G) && G_flag == 1)
	{
		G_flag = 0;
		Complete_State.AI_Mode += 1;
		if (Complete_State.AI_Mode == 1)
			Complete_State.AI_Mode = 2;
	} // 自瞄模式切换
	else if (Key_Check(key_G) == 0)
	{
		G_flag = 1;
		if (Complete_State.AI_Mode == 4)
			Complete_State.AI_Mode = 0;
	}

	/***************************************************/
	if (Key_Check(key_B) && B_flag == 1)
	{
		Complete_State.Unline_Charge = 1 - Complete_State.Unline_Charge;
		B_flag = 0;
	} // 无线充电
	else if (Key_Check(key_B) == 0)
	{
		B_flag = 1;
	}
}


/*汇总控制*/
void Mode_Control(Main_Control_t *mode_control)
{
	if (rc_ctrl.offline_cnt == 2)
		mode_control->Control_Mode = Security_Control_Mode; // 遥控器掉线保护
	if (mode_control->Control_Mode == Security_Control_Mode)
	{
		// 遥控器 标志位/计数 清除
		one_shoot_cnt = 0;
		Gimbal_AI_flag = 0;
		CH4_UP_flag = 0;
		protection_flag = 0;
		// 键鼠 标志位/计数 清除
		Z_flag = 0;
		C_flag = 0;
		R_flag = 0;
		Friction_flag = 0;

		//		mode_control->Gimbal_Value.Gimbal_Yaw_Angle_Set = mpu_data.USE_GYRO_YAW
	}
	else if (mode_control->Control_Mode == RC_Control_Mode)
	{
		RC_Control(&Main_Control);
	}
	else if (mode_control->Control_Mode == KM_Control_Mode)
	{
		KM_Control(&Main_Control);
	}
}
