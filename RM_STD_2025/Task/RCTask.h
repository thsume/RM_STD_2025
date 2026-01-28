#ifndef RC_H
#define RC_H

#include "MainControlTask.h"
#include "BSP_Dbus.h"
#include "app_PID.h"
#include "BSP_PC.h"

#define CH4_up rc_ctrl.ch[4] <= -650  // 拨轮向上
#define CH4_down rc_ctrl.ch[4] >= 650 // 拨轮向下

void Mode_Control(Main_Control_t *mode_control);
void KM_Control(Main_Control_t *mode_control);
void RC_Control(Main_Control_t *mode_control);
void control_method(Main_Control_t *mode_control); // 控制当前模式   安全/遥控/键鼠
void angle_set_calc(Main_Control_t *mode_control); // 目标角度计算

#endif
