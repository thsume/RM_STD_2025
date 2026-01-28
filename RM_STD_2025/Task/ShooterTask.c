#include "ShooterTask.h"
shooter_control_t shooter_control;
/**
  *****************************************************************************
  * @file       MainControlTask.c/h
  * @brief      发射机构任务
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Oct-24-2025     BaKa            完成发射机构任务的移植
  *
  *
  @verbatim
  ==============================================================================
  ==============================================================================
  @endverbatim
  ******************************************************************************
  */

/*********************************外部变量*************************************/
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
/*********************************宏定义***************************************/
#define Friction_speed_up_Threshold 6400   // 摩擦速度掉速阈值
#define Friction_speed_down_Threshold 6050 // 摩擦速度加速阈值
// #define method_one 1
#define pi 3.1415926
#define omega_max 20 // 连发热量最大射频
#define heat_reserved 14

/*********************************全局变量*************************************/
bool up_flag;
bool last_up_flag;
bool shooter_time_flag;
bool reset_state = 0;
bool speed_control_flag;
bool shoot_one;
// bool speed_
bool up_correct_flag;
bool down_correct_flag;
uint8_t up_correct_cnt;
uint8_t down_correct_cnt;

uint8_t last_shoot_cnt = 1;
uint8_t shoot_cnt = 1;
uint8_t ready_cnt;
uint8_t shoot_keep; // 保持发射状态标志
uint8_t shoot_keep_flag;
uint8_t last_shoot_keep_flag;
uint8_t reverse_cnt;
uint8_t reverse_keep;
uint8_t status_shoot_cnt;
uint16_t reset_cnt;
uint16_t spin_angle = 32768; // 4圈
uint16_t shoot_heat_limit;
uint16_t omega_min;
uint16_t Status_time;
uint16_t fire_speed = 6500; // 7200,6500
uint16_t spin_speed = 5000; // 7000
uint16_t spin_Reverse_speed = 1000;
uint16_t Rotational_Speed_Max;
uint16_t Rotational_Speed_Min;
uint16_t Total_Rotational_Speed;
uint16_t Last_Rotational_Speed = 6000;
int32_t spin_angle_record[9];
int32_t spin_error;
int32_t last_spin_error;
fp32 heat;
fp32 shoot_k;
fp32 omega_tim;
fp32 omega_tim_change;
fp32 omega_spin;
fp32 omega;
fp32 shoot_delta;
fp32 fric_speed;
fp32 shoot_detect_gain = 0.99375; // 0.99375

/*********************************任务函数*************************************/
void Shooter_Task(void const *argument) /*----主函数----*/
{
  const TickType_t xDelay3ms = pdMS_TO_TICKS(2UL);
  TickType_t xLastWakeTime;
  xLastWakeTime = xTaskGetTickCount();
  shooter_pid_init(&shooter_control);
  for (;;)
  {
    if (Complete_State.HP_state == 0)
    {
      heat = Complete_State.calories;
    }
    shooter_reset(&shooter_control);
    shoot_heat_cal();
    keep_shoot_heat();
    Shoot_Speed_Control();
    shoot_execute(&shooter_control, &Main_Control);

    vTaskDelayUntil(&xLastWakeTime, xDelay3ms);
  }
}
/*********************************函数区***************************************/
void shooter_init(shooter_control_t *self)
{
  self->left_motor = get_shooter_left_motor_measure_point();
  self->right_motor = get_shooter_right_motor_measure_point();
  self->spin_motor = get_shooter_spin_motor_measure_point();
}

void shooter_pid_init(shooter_control_t *self)
{
  PID_init(&self->left_pid, PID_POSITION, shooter_pid_param, shooter_pid_param[3], shooter_pid_param[4], 0, 0, 0);
  PID_init(&self->right_pid, PID_POSITION, shooter_pid_param, shooter_pid_param[3], shooter_pid_param[4], 0, 0, 0);
  PID_init(&self->spin_angle_pid, PID_POSITION, spin_angle_pid_param, spin_angle_pid_param[3], spin_angle_pid_param[4], 0, 0, 0);
  PID_init(&self->spin_speed_pid, PID_POSITION, spin_speed_pid_param, spin_speed_pid_param[3], spin_speed_pid_param[4], 0, 0, 0);
}

void shooter_reset(shooter_control_t *self)
{
  spin_angle_record[0] = self->spin_motor->ecd + 0 * 32768; // 36864
  spin_angle_record[1] = self->spin_motor->ecd + 1 * 32768;
  spin_angle_record[2] = self->spin_motor->ecd + 2 * 32768;
  spin_angle_record[3] = self->spin_motor->ecd + 3 * 32768;
  spin_angle_record[4] = self->spin_motor->ecd + 4 * 32768;
  spin_angle_record[5] = self->spin_motor->ecd + 5 * 32768;
  spin_angle_record[6] = self->spin_motor->ecd + 6 * 32768;
  spin_angle_record[7] = self->spin_motor->ecd + 7 * 32768;
  spin_angle_record[8] = self->spin_motor->ecd + 8 * 32768;

  for (int i = 0; i < 9; i++)
  {
    if (spin_angle_record[i] > 294912)
      spin_angle_record[i] -= 294912;
  }
}

void shoot_execute(shooter_control_t *shooter_control_p, Main_Control_t *Main_Control_p)
{
  if (Main_Control_p->Shooter_Mode == Stop_Fire)
    shoot_keep = 0;
  spin_error = shooter_control_p->spin_motor->flag_ecd - spin_angle_record[shoot_cnt];
  if (spin_error > 147456)
    spin_error -= 294912;
  if (spin_error < -147456)
    spin_error += 294912;

  last_spin_error = shooter_control_p->spin_motor->flag_ecd - spin_angle_record[last_shoot_cnt];
  if (last_spin_error > 147456)
    last_spin_error -= 294912;
  if (last_spin_error < -147456)
    last_spin_error += 294912;

  if (Main_Control_p->Shooter_Mode == Fuze_On)
  {
    PID_calc(&shooter_control_p->left_pid, shooter_control_p->left_motor->speed_rpm, fire_speed);
    PID_calc(&shooter_control_p->right_pid, shooter_control_p->right_motor->speed_rpm, -fire_speed);
    //		PID_calc(&shooter_control_p->spin_angle_pid,last_spin_error,0);
    PID_calc(&shooter_control_p->spin_speed_pid, shooter_control_p->spin_motor->speed_rpm, 0);

    if (!shoot_keep)
      reverse_cnt = 0;

#ifdef Spin_Angle

    shoot_pos_control();
#else

#endif
  }

#ifdef Spin_Angle
  if (Main_Control_p->Shooter_Mode == One_Shoot || shoot_keep == 1) // 单发
  {
    PID_calc(&shooter_control_p->left_pid, shooter_control_p->left_motor->speed_rpm, fire_speed);
    PID_calc(&shooter_control_p->right_pid, shooter_control_p->right_motor->speed_rpm, -fire_speed);
    PID_calc(&shooter_control_p->spin_angle_pid, spin_error, 0);
    PID_calc(&shooter_control_p->spin_speed_pid, shooter_control_p->spin_motor->speed_rpm, shooter_control_p->spin_angle_pid.out);

    shoot_keep_flag = shoot_keep;

    if (fabsf(shooter_control_p->spin_angle_pid.error[0]) < 70)
      shoot_keep = 0;
    else
      shoot_keep = 1;

    last_shoot_cnt = shoot_cnt;

    if (shoot_keep_flag == 1 && shoot_keep == 0)
      shoot_cnt++;
    if (shoot_cnt >= 9)
      shoot_cnt -= 9;
  }
#else
  if (Main_Control_p->Shooter_Mode == One_Shoot || shoot_keep == 1) // 单发
  {
    PID_calc(&shooter_control_p->left_pid, shooter_control_p->left_motor->speed_rpm, fire_speed);
    PID_calc(&shooter_control_p->right_pid, shooter_control_p->right_motor->speed_rpm, -fire_speed);
    PID_calc(&shooter_control_p->spin_speed_pid, shooter_control_p->spin_motor->speed_rpm, 0.5f * spin_speed);

    if (abs(shooter_control_p->left_motor->speed_rpm) < shoot_detect_gain * fire_speed && abs(shooter_control_p->right_motor->speed_rpm) < shoot_detect_gain * fire_speed)
      shoot_keep = 0;
    else
      shoot_keep = 1;
  }
#endif
  if (Main_Control_p->Shooter_Mode == Keep_Shoot) // 连发
  {
    PID_calc(&shooter_control_p->left_pid, shooter_control_p->left_motor->speed_rpm, fire_speed);
    PID_calc(&shooter_control_p->right_pid, shooter_control_p->right_motor->speed_rpm, -fire_speed);
//-----连发热量限制
#ifdef method_one
    if (heat + 50 <= BTB_Message.Shoot_Limit)
    {
      spin__speed = 200; // 高射速
      PID_calc(&shooter_control_p->spin_speed_pid, shooter_control_p->spin_motor->speed_rpm, spin__speed);
    }
    else
    {
      spin__speed = BTB_Message->cooling_value / 10.0f * pi / 9.0f * 36.0f; // 高射速
      PID_calc(&shooter_control_p->spin_speed_pid, shooter_control_p->spin_motor->speed_rpm, spin__speed);
    }
#else
    PID_calc(&shooter_control_p->spin_speed_pid, shooter_control_p->spin_motor->speed_rpm, omega_spin);
    //		PID_calc(&shooter_control_p->spin_speed_pid,shooter_control_p->spin_motor->speed_rpm,5000);

#endif
    shoot_keep_flag = 2;
  }
  if (Main_Control_p->Shooter_Mode == Stop_Fire)
  {
    PID_calc(&shooter_control_p->left_pid, shooter_control_p->left_motor->speed_rpm, 0);
    PID_calc(&shooter_control_p->right_pid, shooter_control_p->right_motor->speed_rpm, 0);
    PID_calc(&shooter_control_p->spin_speed_pid, shooter_control_p->spin_motor->speed_rpm, 0);
  }

  if (Main_Control_p->Control_Mode == Security_Control_Mode)
    CAN_cmd_Shooter(hfdcan1, 0, 0);
  else
    CAN_cmd_Shooter(hfdcan1, shooter_control_p->right_pid.out, shooter_control_p->left_pid.out);
}

void shoot_pos_control(void) // 连射最后一发位置限定
{
  if (shoot_keep_flag == 2)
  {
    for (int i = 0; i < 9; i++)
    {
      if (spin_angle_record[i] - shooter_control.spin_motor->flag_ecd >= 0 && spin_angle_record[i] - shooter_control.spin_motor->flag_ecd < 32768)
      {
        shoot_cnt = i;
        shoot_keep = 1;
        break;
      }
      else
      {
        shoot_cnt = 0;
        shoot_keep = 1;
      }
    }
  }
}
void Set_Status(uint8_t number)
{
  status_shoot_cnt = number;
}

void shoot_heat_cal(void)
{
  switch (status_shoot_cnt)
  {

#if fine
  case (0):
  {
    if (Main_Control.Shooter_Mode == Keep_Shoot || Main_Control.Shooter_Mode == One_Shoot || shoot_keep == 1)
    {
      if (shooter_control.left_motor->speed_rpm <= Friction_speed_down_Threshold && shooter_control.right_motor->speed_rpm >= -Friction_speed_down_Threshold && shooter_control.left_motor->speed_rpm >= 3000 && shooter_control.right_motor->speed_rpm <= -3000)
        Set_Status(1);
    }
    break;
  }
  case (1):
  {
    Status_time++;
    if (Status_time >= 6)
    {
      Status_time = 0;
      heat += 10.0f;
      Set_Status(0);
    }
    break;
  }
#else
  case (0):
  { // 正常判断状态
    if ((abs(shooter_control.left_motor->speed_rpm) + abs(shooter_control.right_motor->speed_rpm)) / 2.0 > fire_speed - 500)
    {
      last_up_flag = up_flag;
      Last_Rotational_Speed = Total_Rotational_Speed;
      Total_Rotational_Speed = (abs(shooter_control.left_motor->speed_rpm) + abs(shooter_control.right_motor->speed_rpm)) / 2;
      if ((Total_Rotational_Speed > Last_Rotational_Speed))
      {
        Rotational_Speed_Max = Total_Rotational_Speed;
        up_flag = 1;
      }
      if ((Total_Rotational_Speed < Last_Rotational_Speed))
      {
        Rotational_Speed_Min = Total_Rotational_Speed;
        up_flag = 0;
      }

      if (up_flag == 1 && last_up_flag == 0 && (fire_speed - Rotational_Speed_Min) > 150)
        Set_Status(1);
    }
    else if (Main_Control.Shooter_Mode == Stop_Fire)
      Set_Status(2); // 停机->停机状态

    break;
  }
  case (1): // 发射成功加上热量
  {
    heat += 10.0f;
    Set_Status(0);
    speed_control_flag = 1;
    break;
  }
#endif
  case (2): // 停止发射
  {
    if (Main_Control.Shooter_Mode != Stop_Fire)
      Set_Status(0);
    break;
  }
  }
  if (heat > 0)
    heat -= (Complete_State.cooling_value) / 500.0f;
  else
    heat = 0;

  //		if(heat - BTB_Message.calories > 15)		down_correct_cnt++;
  //		else									down_correct_cnt=0;
  //		if(heat - BTB_Message.calories <-15)		up_correct_cnt++;
  //		else									up_correct_cnt=0;
  //
  //		if(up_correct_cnt >= 200)			{heat=BTB_Message.calories-5;}
  //		if(down_correct_cnt >=200)			{heat =BTB_Message.calories-5;}
}

void Shoot_Speed_Control(void)
{
  ready_cnt++;
  if (ready_cnt >= 10)
    ready_cnt = 10;
  if (Complete_State.BulletSpeed > 24.f && speed_control_flag && ready_cnt == 10)
  {
    fire_speed -= 50;
    speed_control_flag = 0;
    ready_cnt = 0;
  }
  if (Complete_State.BulletSpeed < 22.f && Complete_State.BulletSpeed > 20.f && speed_control_flag && ready_cnt == 10)
  {
    fire_speed += 50;
    speed_control_flag = 0;
    ready_cnt = 0;
  }

  if (fire_speed < 6000)
    fire_speed = 6000;
  if (fire_speed > 7000)
    fire_speed = 7000;
}

void keep_shoot_heat(void)
{
  shoot_heat_limit = Complete_State.shoot_heat_limit;
#if Shoot_Frequency
  //	if(shoot_heat_limit==120)
  //	omega_min=(BTB_Message.cooling_value*1.15)/10.0f;
  //	else
  omega_min = (Complete_State.cooling_value * 1.1) / 10.0f;
  omega_tim = (shoot_heat_limit - heat_reserved) / (5.f * (omega_max - omega_min));
  shoot_k = (omega_min - omega_max) / omega_tim;
  shoot_delta = 25 * (omega_max - omega_min) * (omega_max - omega_min) + 5 * shoot_k * heat;
  if (shoot_delta < 0)
    omega_spin = omega_min * 240.f;
  else
    omega_spin = (omega_min + sqrtf(shoot_delta) / 5.f) * 240.f;
  if (omega_spin > 4800)
    omega_spin = 4800;
  //	omega=omega_min+(omega_max-omega_min )*sqrt(1-heat/(shoot_heat_limit - heat_reserved));
  //	omega_spin = omega*240.f;
  if (heat + heat_reserved > shoot_heat_limit)
    shoot_one = 0;
  else
    shoot_one = 1;
#else
  if (heat >= shoot_heat_limit - heat_reserved)
    omega_spin = 0;
  else
    omega_spin = 4800;
#endif
}
