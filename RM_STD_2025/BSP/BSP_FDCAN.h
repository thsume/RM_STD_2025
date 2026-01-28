#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H

#include "struct_typedef.h"
#include "fdcan.h"
#include "stdbool.h"
#include "main.h"

#define HALF_ECD_RANGE 4096.0f
#define ECD_RANGE 8192.0f

typedef struct motor_struct
{
	uint16_t last_ecd;
	uint16_t ecd;
	int16_t speed_rpm;
	int16_t given_current;
	uint8_t temperate;

	uint8_t ID;
	uint8_t ERR;
	float DM_ecd;
	float DM_speed_rpm;
	float Torque;
	uint8_t T_MOS;
	uint8_t T_Rotor;

	fp32 mpu_angle;
	int16_t flag;
	uint16_t flag_ecd;

	uint8_t init_flag;
	uint8_t offline_cnt;
	uint8_t offline_max_cnt;
	void (*heart_beat)(struct motor_struct *self); // 设备心跳包
	void (*clear_cnt)(struct motor_struct *self);  // 清除计数值

} motor_measure_t;

// typedef struct SupCap_struct
// {
// 	fp32 cap_out;
// 	fp32 p_out;
// 	fp32 p_in;
// 	fp32 c_out;
// 	fp32 c_in;

// } SupCap_measure_t;
typedef struct power_manager
{
    fp32 k1, k2, k3, kr1, kr2, kr3;

    fp32 wheel_cmd_current[4];
    fp32 wheel_estimated_power[4];
    fp32 wheel_speed_rpm[4];

    fp32 rudder_cmd_current[2];
    fp32 rudder_estimated_power[2];
    fp32 rudder_speed_rpm[4];

    fp32 zoom_power[4];
    fp32 estimated_total_power;
    fp32 power_scale;
    fp32 energy_used;

    uint8_t cap_out;
    uint8_t p_out;                                // 输出功率
    uint8_t p_in;                                 // 输入功率
    uint8_t c_out;                                // 输出电流
    uint8_t c_in;                                 // 输入电流

    uint8_t offline_cnt;
    uint8_t offline_max_cnt;
    bool init_flag;
    void (*heart_beat)(struct power_manager *self); 
    void (*clear_cnt)(struct power_manager *self); 
} power_manager_t;


extern motor_measure_t can1_motor[10];
extern motor_measure_t can2_motor[8];
//extern motor_measure_t can3_motor[8];
//extern SupCap_measure_t SupCap_measure;
extern power_manager_t power_manager;
extern FDCAN_TxHeaderTypeDef hTxHeader;

static void motor_heart_beat(motor_measure_t *motor);
static void motor_clear_cnt(motor_measure_t *motor);
static void power_manager_heart_beat(power_manager_t *power_manager_p);
static void power_manager_clear_cnt(power_manager_t *power_manager_p);

int float_to_uint(float x_float, float x_min, float x_max, int bits);

void CAN_cmd_wheel(FDCAN_HandleTypeDef hfdcan, uint16_t wheel1, uint16_t wheel2, uint16_t wheel3, uint16_t wheel4);
void CAN_cmd_rudder(FDCAN_HandleTypeDef hfdcan, int16_t rudder1, int16_t rudder2);
void CAN_cmd_Pitch(FDCAN_HandleTypeDef hfdcan, float pitch);
void CAN_cmd_Yaw_Spin(FDCAN_HandleTypeDef hfdcan, uint16_t Yaw, uint16_t Spin);
void CAN_cmd_Shooter(FDCAN_HandleTypeDef hfdcan, uint16_t fric_left, uint16_t fric_right);
void CAN_cmd_SupCap(FDCAN_HandleTypeDef hfdcan, uint16_t Chassis_power_limit);
void CAN_TX_init(FDCAN_TxHeaderTypeDef *hTxHeader);
void CAN_cmd_Enable(FDCAN_HandleTypeDef hfdcan);

motor_measure_t *get_Gimbal_Yaw_motor_measure_point(void);
motor_measure_t *get_Gimbal_Pitch_motor_measure_point(void);
motor_measure_t *get_shooter_right_motor_measure_point(void);
motor_measure_t *get_shooter_left_motor_measure_point(void);
motor_measure_t *get_shooter_spin_motor_measure_point(void);
motor_measure_t *get_chassis_wheel_motor_measure_point(uint8_t i);
motor_measure_t *get_chassis_rudder_motor_measure_point(uint8_t i);

#endif
