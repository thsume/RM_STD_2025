#ifndef GIMBAL_H
#define GIMBAL_H

#include "MainControlTask.h"
#include "app_PID.h"
#include "BSP_FDCAN.h"
#include "BSP_PC.h"
#include "arm_math.h"

typedef struct
{
	const  motor_measure_t * gimbal_motor_measure;
	pid_type_def gimbal_motor_angle_pid;
	pid_type_def gimbal_motor_speed_pid;
	pid_type_def AI_angle_pid;
	pid_type_def AI_speed_pid;
	pid_type_def rune_angle_pid;
	pid_type_def rune_speed_pid;
} gimbal_motor_struct;

typedef struct
{
	gimbal_motor_struct Gimbal_yaw_motor;
	gimbal_motor_struct Gimbal_pitch_motor;
	
	pid_type_def Chassis_Follow_pid;
} Gimbal_control_struct;

typedef struct chassis_follow_control
{
	pid_type_def chassis_follow_pid;
	pid_type_def chassis_follow_speed_pid;
	
} chassis_follow_control_t;


static const fp32 Yaw_angle_pid			[5]= {	 110.0f,  0.0f, 	0.0f, 	10000.0f,  	   0.0f };
static const fp32 Yaw_speed_pid			[5]= {	  50.0f,	0.0f,	150.0f,		30000.0f,	2000.0f	};
static const fp32 pitch_angle_pid		[5]= {325,0,50,4000,0};//{	 300.0f,	0.0f,  	0.0f,  	 5000.0f,  	   0.0f };//180,0,0,5000,0
static const fp32 pitch_speed_pid		[5]= {-0.00146,0,-0.00008,9,2};//{	  -2.0f,	0.0f,  -10.0f,	16000.0f,  	   0.0f	};//-1,0,0,16000,0

static const fp32 Yaw_AI_angle_pid	[5]= {	 180.0f,  1.0f,   	2.0f, 20000.0f,  2000.0f 	};
static const fp32 Yaw_AI_speed_pid	[5]= {	  40.0f,	0.0f,	15.0f, 16000.0f,	 	0.0f	};
static const fp32 pitch_AI_angle_pid[5]= {300,0,45,7000,800};//{	 150.0f,	1.5f, 0.0f,  10000.0f,  500.0f 	};
static const fp32 pitch_AI_speed_pid[5]= {-0.002,0,-0.00025,9,0};//{	 -2.0f,	0.0f,		2.0f, 8000.0f,	 0.0f	};

static const fp32 Yaw_rune_angle_pid  [5]= {	 160.0f,  1.0f,   	2.0f, 20000.0f,  2000.0f 	};
static const fp32 Yaw_rune_speed_pid  [5]= {	  30.0f,	0.0f,	0.0f, 16000.0f,	 	0.0f	};
static const fp32 pitch_rune_angle_pid[5]= {	 120.0f,	1.0f,  	2.0f,  20000.0f,  70.0f 	};
static const fp32 pitch_rune_speed_pid[5]= {	 -0.0015f,	-0.00006f,		-0.001f, 9.0f,	 3.5f	};

//static const fp32 Chassis_Follow_pid[5]= {-5.0f,	0.0f, 	-100.0f,	 5500.0f,	2000.0f	};
static const fp32 chassis_follow_pid_param[5]= {-3.0f,	0.0f, 	-5.0f,	 5500.0f,	2000.0f	};
static const fp32 chassis_follow_speed_pid_param[5]= { 0.0f,	0.0f,			0.0f,		 8000.0f,	2000.0f	};

void Gimbal_init(Gimbal_control_struct*Gimbal_control);
void angle_err_calc(Gimbal_control_struct*Gimbal_control);
void Gimbal_Pid_calc_and_cmd(Gimbal_control_struct*Gimbal_control,Main_Control_t *Main_Control);
void Gimbal_pid_init(Gimbal_control_struct*Gimbal_control);
void keystroke_gimbal(void);
void chassis_follow_pid_init(void);
void Chassis_velocity_calc(void);
void Chassis_Mode_control(Main_Control_t*mode_control);
void keystroke_chassis(void);

#endif



