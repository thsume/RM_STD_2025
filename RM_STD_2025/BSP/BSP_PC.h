#ifndef BSP_PC_H
#define BSP_PC_H

#include "struct_typedef.h"
#include "MainControlTask.h"

#define Aim_normal 0 // 常规自瞄
#define Aim_Rune 1	 // 符
#define PC_Offline_Max 5

/*----------------------------------结构体区----------------------------------*/
typedef enum
{
	No_0_Null = 0, // 未识别
	No_1_Hero,	   // 英雄
	No_2_Engineer, // 工程
	No_3_Infantry, // 步兵3
	No_4_Infantry, // 步兵4
	No_5_Infantry, // 步兵5
	No_6_BuffRune, // 打符
	No_7_Sentry,   // 哨兵
	No_8_Outpost,  // 前哨站
	No_9_Base,	   // 基地
} member_Armor_ID_enum;

typedef struct PC_struct
{
	fp32 PC_AI[12]; // 自瞄
	member_Armor_ID_enum member_Aromr_ID;

	uint8_t init_flag;
	uint8_t offline_cnt;
	uint8_t offline_max_cnt;

	void (*heart_beat)(struct PC_struct *self); // 设备心跳包
	void (*clear_cnt)(struct PC_struct *self);	// 清除计数值
} PC_data_t;

extern PC_data_t PC_data;

static void pc_heart_beat(PC_data_t *pc_data);
static void pc_clear_cnt(PC_data_t *pc_data);
extern void PC_Recvive_Data(uint8_t *Buff, const uint32_t *Len);

#endif
