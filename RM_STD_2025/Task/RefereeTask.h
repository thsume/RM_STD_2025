#ifndef Referee_H
#define Referee_H

/**********************头文件区***********************/
//#include "cmsis_os.h"
//#include "referee.h"
//#include "referee_usart.h"
#include "MainControlTask.h"

/***********************宏定义区**********************/

#define mid_angle 0.28733382
// add
uint16_t UI_PushUp_Country1 = 1;
uint16_t UI_PushUp_Country2 = 1;
int UI_string_step = 0;
int UI_String_Step = 1;
int Cap_remain_line;
int UI_static_refresh = 1;
float Arc_ecd_start, Arc_ecd_end;
int HP;

int Enemy_HP;
int Last_Enemy_HP;
int Hit_flag;
int Hit_cnt = 100;

double Follow_error_yaw_encoder; // 底盘与云台夹角
double Follow_error_yaw;
double Towards_angle; // 云台朝向角

char Fire_C[] = "Fire_C ";
char Fric[] = "Fric   ";
char AUTO[] = "AUTO   ";
uint8_t Robot_ID_Current;

/***********************结构体区**********************/

/**********************外部变量区*********************/

/**********************函数声名区*********************/

#endif

