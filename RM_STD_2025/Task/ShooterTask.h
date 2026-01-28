#ifndef SHOOTER_H
#define SHOOTER_H

#include "MainControlTask.h"
#include "app_PID.h"
/***********************宏定义区**********************/
#define Shoot_Frequency 1
// #define fine 0
/***********************结构体区**********************/
typedef struct shooter_control
{
    pid_type_def left_pid;
    pid_type_def right_pid;
    pid_type_def spin_angle_pid;
    pid_type_def spin_speed_pid;
    const motor_measure_t *left_motor;
    const motor_measure_t *right_motor;
    const motor_measure_t *spin_motor;
} shooter_control_t;
/**********************外部变量区*********************/
extern shooter_control_t shooter_control;

static const fp32 shooter_pid_param[5] = {15.0f, 0.0f, 20.0f, 16000.0f, 2000.0f};
static const fp32 spin_angle_pid_param[5] = {0.42f, 0.0f, 0.8f, 32000.0f, 2000.0f};
static const fp32 spin_speed_pid_param[5] = {29.0f, 0.0f, 3.0f, 28000.0f, 2000.0f};
/**********************函数声名区*********************/
void shooter_init(shooter_control_t *self);
void shooter_reset(shooter_control_t *self);
void shooter_pid_init(shooter_control_t *self);
void shoot_execute(shooter_control_t *shooter_control_p, Main_Control_t* Main_Control_p);
void shoot_pos_control(void);
void keep_shoot_heat(void);
void shoot_heat_cal(void);
void Shoot_Speed_Control(void);

#endif
