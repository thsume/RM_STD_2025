#ifndef MAINCONTROL_H
#define MAINCONTROL_H

#include "cmsis_os.h"
#include "usb_device.h"
#include "iwdg.h"
#include "BSP_FDCAN.h"

typedef enum Gimbal_Mode
{
	Normal_Mode,
	AI_Aim

} Gimbal_Mode_t;

typedef enum Chassis_Mode
{
	Chassis_Follow,
	Chassis_Unfollow,
	Chassis_Gyro
} Chassis_Mode_t;

typedef enum Control_Mode
{
	Security_Control_Mode,
	KM_Control_Mode,
	RC_Control_Mode,
} Control_Mode_t;

typedef enum Shooter_Mode
{
	Stop_Fire,
	Fuze_On,
	One_Shoot,
	Keep_Shoot
} Shooter_Mode_t;

typedef struct Gimbal_Value
{
	fp32 Gimbal_Yaw_Angle_Set;
	fp32 Gimbal_Pitch_Angle_Set;

} Gimbal_Value_t;

typedef struct Chassis_Value
{
	fp32 Chassis_Follow_Gimbal;
	fp32 Chassis_Vx;
	fp32 Chassis_Vy;
	fp32 Chassis_Vz;

	fp32 Gimbal_Vx;
	fp32 Gimbal_Vy;
	fp32 Gimbal_Vz;
} Chassis_Value_t;

typedef struct Main_Control_struct
{
	Control_Mode_t Control_Mode;
	Chassis_Mode_t Chassis_Mode;
	Gimbal_Mode_t Gimbal_Mode;
	Shooter_Mode_t Shooter_Mode;

	Gimbal_Value_t Gimbal_Value;
	Chassis_Value_t Chassis_Value;
} Main_Control_t;

typedef struct Complete_State
{
	bool Fire_State;
	bool Safe_Mode;
	bool Keep_Unfollow;
	bool Fire_Control;
	bool Fric_State;
	bool Unline_Charge;
	bool Shoot_Keep;
	bool fric_state;    //摩擦轮状态 	在ShootTask更新
	bool AI_State;		//自瞄状态 		在bsp_PC更新
	
	bool chassis_angle_keep_flag;
	
	bool Gimbal_Reverse_flag;	   // 云台反转标志位
	bool Gimbal_Reverse_flag_flag; //
	bool Chassis_reverse_flag;	   // 底盘反转标志位
	bool drift;
	bool climb_flag;
	
	bool colour; //红0蓝1
	bool outpost_state;
	bool HP_state;//活1死0
	char ShootSpeed_limit;
	bool Gun_ID;
	bool Shoot_Heat_flag;//（枪口热量上限-当前热量）标志位
	bool v_power_flag;
	float BulletSpeed;
	float K_chassis;
	int Shoot_Ammunition;   //枪口热量上限-当前热量
	uint8_t self_ID;
	uint16_t calories;
	uint8_t ChassisPower_limit; //底盘功率上限
	uint8_t robot_level;				//机器人当前等级
	uint16_t	cooling_value;
	uint16_t	shoot_heat_limit;
	
	uint8_t AI_Mode;
	fp32 climb_angle;
	fp32 yaw_angle_error;
	//差 reset_state speed——spin

} Complete_State_t;

extern Complete_State_t Complete_State;
extern Main_Control_t Main_Control;

void SendData_PC(void);

#endif
