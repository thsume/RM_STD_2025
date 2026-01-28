#ifndef CHASSIS_H
#define CHASSIS_H

#include "MainControlTask.h"
#include "app_PID.h"
#include "BSP_FDCAN.h"
#include "arm_math.h"
#include "app_Kalman.h"
#include "referee.h"

/* 结构体区 */
typedef struct chassis_control
{
    const motor_measure_t *wheel_motor[4];
    const motor_measure_t *rudder_motor[2];
    pid_type_def rudder_angle_pid[2];
    pid_type_def rudder_speed_pid[2];
    pid_type_def wheel_speed_pid[4];

} chassis_control_t;

/* 外部变量区 */
extern chassis_control_t chassis_control;
extern power_manager_t power_manager;

pid_type_def Buffer_Control_Pid;
kalman kalman_buffer;

/* pid参数定义区 */
static const fp32 wheel_pid_param[5] = {6.0f, 0.0f, 0.0f, 16000.0f, 2000.0f};
static const fp32 rudder_angle_pid_param[5] = {5.0f, 0.0f, 0.0f, 10000.0f, 0.0f};
static const fp32 rudder_speed_pid_param[5] = {10.0f, 0.0f, 10.0f, 10000.0f, 0.0f};
static const fp32 Buffer_PID[5] = {-1.0f, 0.0f, 0.0f, 10.0f, 0.0f};

/* 函数声明区 */
void Chassis_Task(void const *argument);
void HP_state_judge(void);
void chassis_init(chassis_control_t *self);
void climb_control(chassis_control_t *self);
void chassis_pid_init(chassis_control_t *self);
//void HP_state_judge(void);
void velocity_clc(chassis_control_t *self);
void can_transmit(fp32 *wheel_speed, fp32 *target_angle);
//void position_clc(Chassis_control_struct *Chassis_control);
void power_estimated(power_manager_t *data, chassis_control_t *chassisdata);
void power_control(power_manager_t *data, robot_status_t *referee_data);
static void Chassis_buffer_control(void);
static void Buffer_Control_init(void);

#endif




