#include "referee.h"
#include "string.h"
#include "usart.h"
#include "fifo.h"
#include "protocol.h"
#include "BSP_FDCAN.h"
#include "MainControlTask.h"

// 定义存储裁判系统数据的结构体】
// 包头结构体
xFrameHeader Referee_Receive_Header;
// 0x000n
game_status_t game_status;
game_result_t game_result;
game_robot_HP_t game_robot_HP;

// 0x010n
event_data_t event_data;
ext_supply_projectile_action_t ext_supply_projectile_action;
referee_warning_t referee_warning;
dart_info_t dart_info;

// 0x020n
robot_status_t robot_status;	   // 机器人颜色ID，底盘功率限制，功率的输出
power_heat_data_t power_heat_data; // 底盘功率，枪口热量
robot_pos_t robot_pos;
buff_t buff;

hurt_data_t hurt_data;
shoot_data_t shoot_data;
projectile_allowance_t projectile_allowance;
rfid_status_t rfid_status;		   // RFID指的是场地交互卡
dart_client_cmd_t dart_client_cmd; // 飞镖相关数据  0x020A
ground_robot_position_t ground_robot_position;
radar_mark_data_t radar_mark_data;
sentry_info_t sentry_info;
radar_info_t radar_info;

// 0x030n
robot_interaction_data_t robot_interaction_data; // 机器人交互数据
custom_robot_data_t custom_robot_data;
map_command_t map_command;
remote_control_t remote_control;
map_robot_data_t map_robot_data;
custom_client_data_t custom_client_data;
map_data_t map_data;
custom_info_t custom_info;

// ui绘制
UI_Delete_t UI_Delete;
UI_String_t UI_String;
UI_Graph1_t UI_Graph1;
UI_Graph2_t UI_Graph2;
UI_Graph5_t UI_Graph5;
UI_Graph7_t UI_Graph7;

void referee_struct_init()
{
	memset(&Referee_Receive_Header, 0, sizeof(Referee_Receive_Header));

	memset(&game_status, 0, sizeof(game_status));
	memset(&game_result, 0, sizeof(game_result));
	memset(&game_robot_HP, 0, sizeof(game_robot_HP));

	memset(&event_data, 0, sizeof(event_data));
	//    memset(&ext_supply_projectile_action,	0	, sizeof(ext_supply_projectile_action));
	memset(&referee_warning, 0, sizeof(referee_warning));
	memset(&dart_info, 0, sizeof(dart_info));

	memset(&robot_status, 0, sizeof(robot_status));
	memset(&power_heat_data, 0, sizeof(power_heat_data));
	memset(&robot_pos, 0, sizeof(robot_pos));
	memset(&buff, 0, sizeof(buff));
	memset(&hurt_data, 0, sizeof(hurt_data));
	memset(&shoot_data, 0, sizeof(shoot_data));
	memset(&projectile_allowance, 0, sizeof(projectile_allowance));
	memset(&rfid_status, 0, sizeof(rfid_status));
	memset(&dart_client_cmd, 0, sizeof(dart_client_cmd));
	memset(&ground_robot_position, 0, sizeof(ground_robot_position));
	memset(&radar_mark_data, 0, sizeof(radar_mark_data));
	memset(&sentry_info, 0, sizeof(sentry_info));
	memset(&radar_info, 0, sizeof(radar_info));

	memset(&robot_interaction_data, 0, sizeof(robot_interaction_data));
	memset(&custom_robot_data, 0, sizeof(custom_robot_data));
	memset(&map_command, 0, sizeof(map_command));
	memset(&remote_control, 0, sizeof(remote_control));
	memset(&map_robot_data, 0, sizeof(map_robot_data));
	memset(&custom_client_data, 0, sizeof(custom_client_data));
}

/*==============================================================================
			  ##### 裁判系统数据解析函数 #####
  ==============================================================================
	[..]  该部分提供如下函数:
		  (+) 裁判系统队列数据解压函数 Referee_UnpackFifoData
	  (+) 裁判系统队列数据处理函数 Referee_SolveFifoData
			(+) 裁判系统一些重要数据的推送，BTB传输数据
*/
void Referee_UnpackFifoData(unpack_data_t *referee_unpack_obj, fifo_s_t *referee_fifo)
{
	uint8_t byte = 0;
	uint8_t sof = HEADER_SOF;

	while (fifo_s_used(referee_fifo))
	{
		byte = fifo_s_get(referee_fifo);
		switch (referee_unpack_obj->unpack_step)
		{
		case STEP_HEADER_SOF:
		{
			if (byte == sof)
			{
				referee_unpack_obj->unpack_step = STEP_LENGTH_LOW;
				referee_unpack_obj->protocol_packet[referee_unpack_obj->index++] = byte;
			}
			else
			{
				referee_unpack_obj->index = 0;
			}
		}
		break;

		case STEP_LENGTH_LOW:
		{
			referee_unpack_obj->data_len = byte;
			referee_unpack_obj->protocol_packet[referee_unpack_obj->index++] = byte;
			referee_unpack_obj->unpack_step = STEP_LENGTH_HIGH;
		}
		break;

		case STEP_LENGTH_HIGH:
		{
			referee_unpack_obj->data_len |= (byte << 8);
			referee_unpack_obj->protocol_packet[referee_unpack_obj->index++] = byte;
			if (referee_unpack_obj->data_len < (REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN))
			{
				referee_unpack_obj->unpack_step = STEP_FRAME_SEQ;
			}
			else
			{
				referee_unpack_obj->unpack_step = STEP_HEADER_SOF;
				referee_unpack_obj->index = 0;
			}
		}
		break;

		case STEP_FRAME_SEQ:
		{
			referee_unpack_obj->protocol_packet[referee_unpack_obj->index++] = byte;
			referee_unpack_obj->unpack_step = STEP_HEADER_CRC8;
		}
		break;

		case STEP_HEADER_CRC8:
		{
			referee_unpack_obj->protocol_packet[referee_unpack_obj->index++] = byte;
			if (referee_unpack_obj->index == REF_PROTOCOL_HEADER_SIZE)
			{
				if (CRC08_Verify(referee_unpack_obj->protocol_packet, REF_PROTOCOL_HEADER_SIZE))
				{
					referee_unpack_obj->unpack_step = STEP_DATA_CRC16;
				}
				else
				{
					referee_unpack_obj->unpack_step = STEP_HEADER_SOF;
					referee_unpack_obj->index = 0;
				}
			}
		}
		break;

		case STEP_DATA_CRC16:
		{
			if (referee_unpack_obj->index < (REF_HEADER_CRC_CMDID_LEN + referee_unpack_obj->data_len))
			{
				referee_unpack_obj->protocol_packet[referee_unpack_obj->index++] = byte;
			}
			if (referee_unpack_obj->index >= (REF_HEADER_CRC_CMDID_LEN + referee_unpack_obj->data_len))
			{
				referee_unpack_obj->unpack_step = STEP_HEADER_SOF;
				referee_unpack_obj->index = 0;
				if (CRC16_Verify(referee_unpack_obj->protocol_packet, REF_HEADER_CRC_CMDID_LEN + referee_unpack_obj->data_len))
				{
					Referee_SolveFifoData(referee_unpack_obj->protocol_packet);
				}
			}
		}
		break;

		default:
		{
			referee_unpack_obj->unpack_step = STEP_HEADER_SOF;
			referee_unpack_obj->index = 0;
		}
		break;
		}
	}
}

void Referee_SolveFifoData(uint8_t *frame)
{
	uint16_t cmd_id = 0;
	uint8_t index = 0;

	memcpy(&Referee_Receive_Header, frame, sizeof(frame_header_struct_t));
	index += sizeof(frame_header_struct_t);
	memcpy(&cmd_id, frame + index, sizeof(uint16_t));
	index += sizeof(uint16_t);

	switch (cmd_id)
	{
	case ID_game_state:
		memcpy(&game_status, frame + index, sizeof(game_status_t));
		break;
	case ID_game_result:
		memcpy(&game_result, frame + index, sizeof(game_result_t));
		break;
	case ID_robot_HP:
		memcpy(&game_robot_HP, frame + index, sizeof(game_robot_HP_t));
		break;

	case ID_event_date:
		memcpy(&event_data, frame + index, sizeof(event_data_t));
		break;
	case ID_referee_warning:
		memcpy(&referee_warning, frame + index, sizeof(referee_warning_t));
		break;
	case ID_dart_info:
		memcpy(&dart_info, frame + index, sizeof(dart_info_t));
		break;

	case ID_robot_status:
		memcpy(&robot_status, frame + index, sizeof(robot_status_t));
		break;
	case ID_power_heat:
		memcpy(&power_heat_data, frame + index, sizeof(power_heat_data_t));
		break;
	case ID_robot_postion:
		memcpy(&robot_pos, frame + index, sizeof(robot_pos_t));
		break;
	case ID_robot_buff:
		memcpy(&buff, frame + index, sizeof(buff_t));
		break;
	case ID_hurt_date:
		memcpy(&hurt_data, frame + index, sizeof(hurt_data_t));
		break;
	case ID_shootdate:
		memcpy(&shoot_data, frame + index, sizeof(shoot_data_t));
		break;
	case ID_allowshoot:
		memcpy(&projectile_allowance, frame + index, sizeof(projectile_allowance_t));
		break;
	case ID_rfid:
		memcpy(&rfid_status, frame + index, sizeof(rfid_status_t));
		break;
	case ID_dart_client:
		memcpy(&dart_client_cmd, frame + index, sizeof(dart_client_cmd_t));
		break;
	case ID_groundrobot_pos:
		memcpy(&ground_robot_position, frame + index, sizeof(ground_robot_position_t));
		break;
	case ID_radar_mark:
		memcpy(&radar_mark_data, frame + index, sizeof(radar_mark_data_t));
		break;
	case ID_sentry_info:
		memcpy(&sentry_info, frame + index, sizeof(sentry_info_t));
		break;
	case ID_radar_info:
		memcpy(&radar_info, frame + index, sizeof(radar_info_t));
		break;

	case ID_robot_interaction:
		memcpy(&robot_interaction_data, frame + index, sizeof(robot_interaction_data_t));
		break;
	case ID_custom_robot:
		memcpy(&custom_robot_data, frame + index, sizeof(custom_robot_data_t));
		break;
	case ID_ext_robot:
		memcpy(&map_command, frame + index, sizeof(map_command_t));
		break;
	case ID_keymouse_date:
		memcpy(&robot_pos, frame + index, sizeof(remote_control));
		break;
	case ID_map_robot_date:
		memcpy(&map_robot_data, frame + index, sizeof(map_robot_data_t));
		break;
	case ID_custom_client:
		memcpy(&custom_client_data, frame + index, sizeof(custom_client_data_t));
		break;
	case ID_map_date:
		memcpy(&map_data, frame + index, sizeof(map_data_t));
		break;
	case ID_custom_info:
		memcpy(&custom_info, frame + index, sizeof(custom_info_t));
		break;
	}
}

void referee_data_BTB()
{
	// 机器人自身id及颜色判断
	switch (robot_status.robot_id)
	{
	case 1:
		Complete_State.self_ID = 1; // 英雄
		Complete_State.colour = 0;	 // 红方
		break;
	case 3:
	case 4:
	case 5:
		Complete_State.self_ID = robot_status.robot_id; // 步兵
		Complete_State.colour = 0;						 // 红方
		break;

	case 101:
		Complete_State.self_ID = 1; // 英雄
		Complete_State.colour = 1;	 // 蓝方
		break;
	case 103:
	case 104:
	case 105:
		Complete_State.self_ID = robot_status.robot_id - 100; // 步兵
		Complete_State.colour = 1;							   // 蓝方
		break;
	}
	// BTB各种数据的发送
	// HP_state
	if (robot_status.current_HP == 0)
		Complete_State.HP_state = 0;
	else
		Complete_State.HP_state = 1;
	Complete_State.calories = power_heat_data.shooter_17mm_1_barrel_heat;
	Complete_State.robot_level = robot_status.robot_level;
	Complete_State.Shoot_Ammunition = robot_status.shooter_barrel_heat_limit - power_heat_data.shooter_42mm_barrel_heat;
	Complete_State.ShootSpeed_limit = (char)16;
	Complete_State.BulletSpeed = shoot_data.initial_speed;
	Complete_State.ChassisPower_limit = robot_status.chassis_power_limit / 10;
	if (robot_status.robot_id < 100)
	{
		if (game_robot_HP.blue_outpost_HP > 0)
			Complete_State.outpost_state = 1;
		else
			Complete_State.outpost_state = 0;
	}
	else if (robot_status.robot_id > 100)
	{
		if (game_robot_HP.red_outpost_HP > 0)
			Complete_State.outpost_state = 1;
		else
			Complete_State.outpost_state = 0;
	}

	// 当前射速
	Complete_State.BulletSpeed = shoot_data.initial_speed;

	// 需要弹舱盖状态  小陀螺状态  视觉状态（识别到或者打开自瞄但没识别到）  yaw轴电机角度  reset状态  遥控器状态  pitch角度值
}

/*==============================================================================
			  ##### UI基本图形绘制函数 #####
  ==============================================================================
	[..]  该部分提供如下函数:
		  (+) 绘制直线 UI_Draw_Line
	  (+) 绘制矩形 UI_Draw_Rectangle
	  (+) 绘制整圆 UI_Draw_Circle
	  (+) 绘制椭圆 UI_Draw_Ellipse
	  (+) 绘制圆弧 UI_Draw_Arc
	  (+) 绘制小数 UI_Draw_Float
	  (+) 绘制整数 UI_Draw_Int
	  (+) 绘制字符 UI_Draw_String
*/
void UI_Draw_Line(				  // 直线
	graphic_data_struct_t *Graph, // UI图形数据结构体指针
	char GraphName[3],			  // 图形名 作为客户端的索引
	uint8_t GraphOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t Width,				  // 线宽
	uint16_t StartX,			  // 起始坐标X
	uint16_t StartY,			  // 起始坐标Y
	uint16_t EndX,				  // 截止坐标X
	uint16_t EndY				  // 截止坐标Y
)
{
	Graph->graphic_name[0] = GraphName[0];
	Graph->graphic_name[1] = GraphName[1];
	Graph->graphic_name[2] = GraphName[2];
	Graph->operate_tpye = GraphOperate;
	Graph->graphic_tpye = UI_Graph_Line;
	Graph->layer = Layer;
	Graph->color = Color;
	Graph->width = Width;
	Graph->start_x = StartX;
	Graph->start_y = StartY;
	Graph->end_x = EndX;
	Graph->end_y = EndY;
}

void UI_Draw_Rectangle(			  // 矩形
	graphic_data_struct_t *Graph, // UI图形数据结构体指针	矩形的绘制
	char GraphName[3],			  // 图形名 作为客户端的索引
	uint8_t GraphOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t Width,				  // 线宽
	uint16_t StartX,			  // 起始坐标X
	uint16_t StartY,			  // 起始坐标Y
	uint16_t EndX,				  // 截止坐标X
	uint16_t EndY				  // 截止坐标Y
)
{
	Graph->graphic_name[0] = GraphName[0];
	Graph->graphic_name[1] = GraphName[1];
	Graph->graphic_name[2] = GraphName[2];
	Graph->operate_tpye = GraphOperate;
	Graph->graphic_tpye = UI_Graph_Rectangle;
	Graph->layer = Layer;
	Graph->color = Color;
	Graph->width = Width;
	Graph->start_x = StartX;
	Graph->start_y = StartY;
	Graph->end_x = EndX;
	Graph->end_y = EndY;
}

void UI_Draw_Circle(			  // 圆
	graphic_data_struct_t *Graph, // UI图形数据结构体指针
	char GraphName[3],			  // 图形名 作为客户端的索引
	uint8_t GraphOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t Width,				  // 线宽
	uint16_t CenterX,			  // 圆心坐标X
	uint16_t CenterY,			  // 圆心坐标Y
	uint16_t Radius				  // 半径
)
{
	Graph->graphic_name[0] = GraphName[0];
	Graph->graphic_name[1] = GraphName[1];
	Graph->graphic_name[2] = GraphName[2];
	Graph->operate_tpye = GraphOperate;
	Graph->graphic_tpye = UI_Graph_Circle;
	Graph->layer = Layer;
	Graph->color = Color;
	Graph->width = Width;
	Graph->start_x = CenterX;
	Graph->start_y = CenterY;
	Graph->radius = Radius;
}

void UI_Draw_Ellipse(			  // 椭圆
	graphic_data_struct_t *Graph, // UI图形数据结构体指针
	char GraphName[3],			  // 图形名 作为客户端的索引
	uint8_t GraphOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t Width,				  // 线宽
	uint16_t CenterX,			  // 圆心坐标X
	uint16_t CenterY,			  // 圆心坐标Y
	uint16_t XHalfAxis,			  // X半轴长
	uint16_t YHalfAxis			  // Y半轴长
)
{
	Graph->graphic_name[0] = GraphName[0];
	Graph->graphic_name[1] = GraphName[1];
	Graph->graphic_name[2] = GraphName[2];
	Graph->operate_tpye = GraphOperate;
	Graph->graphic_tpye = UI_Graph_Ellipse;
	Graph->layer = Layer;
	Graph->color = Color;
	Graph->width = Width;
	Graph->start_x = CenterX;
	Graph->start_y = CenterY;
	Graph->end_x = XHalfAxis;
	Graph->end_y = YHalfAxis;
}

void UI_Draw_Arc(				  // 圆弧
	graphic_data_struct_t *Graph, // UI图形数据结构体指针
	char GraphName[3],			  // 图形名 作为客户端的索引
	uint8_t GraphOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t StartAngle,		  // 起始角度 [0,360]
	uint16_t EndAngle,			  // 截止角度 [0,360]
	uint16_t Width,				  // 线宽
	uint16_t CenterX,			  // 圆心坐标X
	uint16_t CenterY,			  // 圆心坐标Y
	uint16_t XHalfAxis,			  // X半轴长
	uint16_t YHalfAxis			  // Y半轴长
)
{
	Graph->graphic_name[0] = GraphName[0];
	Graph->graphic_name[1] = GraphName[1];
	Graph->graphic_name[2] = GraphName[2];
	Graph->operate_tpye = GraphOperate;
	Graph->graphic_tpye = UI_Graph_Arc;
	Graph->layer = Layer;
	Graph->color = Color;
	Graph->start_angle = StartAngle;
	Graph->end_angle = EndAngle;
	Graph->width = Width;
	Graph->start_x = CenterX;
	Graph->start_y = CenterY;
	Graph->end_x = XHalfAxis;
	Graph->end_y = YHalfAxis;
}

void UI_Draw_Float(				  // 浮点
	graphic_data_struct_t *Graph, // UI图形数据结构体指针
	char GraphName[3],			  // 图形名 作为客户端的索引
	uint8_t GraphOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t NumberSize,		  // 字体大小
	uint16_t Significant,		  // 有效位数
	uint16_t Width,				  // 线宽
	uint16_t StartX,			  // 起始坐标X
	uint16_t StartY,			  // 起始坐标Y
	float FloatData				  // 数字内容
)
{
	Graph->graphic_name[0] = GraphName[0];
	Graph->graphic_name[1] = GraphName[1];
	Graph->graphic_name[2] = GraphName[2];
	Graph->operate_tpye = GraphOperate;
	Graph->graphic_tpye = UI_Graph_Float;
	Graph->layer = Layer;
	Graph->color = Color;
	Graph->start_angle = NumberSize;
	Graph->end_angle = Significant;
	Graph->width = Width;
	Graph->start_x = StartX;
	Graph->start_y = StartY;
	int32_t IntData = FloatData * 1000;
	Graph->radius = (IntData & 0x000003ff) >> 0;
	Graph->end_x = (IntData & 0x001ffc00) >> 10;
	Graph->end_y = (IntData & 0xffe00000) >> 21;
}

void UI_Draw_Int(				  // 整数
	graphic_data_struct_t *Graph, // UI图形数据结构体指针
	char GraphName[3],			  // 图形名 作为客户端的索引
	uint8_t GraphOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t NumberSize,		  // 字体大小
	uint16_t Width,				  // 线宽
	uint16_t StartX,			  // 起始坐标X
	uint16_t StartY,			  // 起始坐标Y
	int32_t IntData				  // 数字内容
)
{
	Graph->graphic_name[0] = GraphName[0];
	Graph->graphic_name[1] = GraphName[1];
	Graph->graphic_name[2] = GraphName[2];
	Graph->operate_tpye = GraphOperate;
	Graph->graphic_tpye = UI_Graph_Int;
	Graph->layer = Layer;
	Graph->color = Color;
	Graph->start_angle = NumberSize;
	Graph->width = Width;
	Graph->start_x = StartX;
	Graph->start_y = StartY;
	Graph->radius = (IntData & 0x000003ff) >> 0;
	Graph->end_x = (IntData & 0x001ffc00) >> 10;
	Graph->end_y = (IntData & 0xffe00000) >> 21;
}

void UI_Draw_String(			  // 字符
	string_data_struct_t *String, // UI图形数据结构体指针
	char StringName[3],			  // 图形名 作为客户端的索引
	uint8_t StringOperate,		  // UI图形操作 对应UI_Graph_XXX的4种操作
	uint8_t Layer,				  // UI图形图层 [0,9]
	uint8_t Color,				  // UI图形颜色 对应UI_Color_XXX的9种颜色
	uint16_t CharSize,			  // 字体大小
	uint16_t StringLength,		  // 字符串长度
	uint16_t Width,				  // 线宽
	uint16_t StartX,			  // 起始坐标X
	uint16_t StartY,			  // 起始坐标Y
	char *StringData			  // 字符串内容
)
{
	String->string_name[0] = StringName[0];
	String->string_name[1] = StringName[1];
	String->string_name[2] = StringName[2];
	String->operate_tpye = StringOperate;
	String->graphic_tpye = UI_Graph_String;
	String->layer = Layer;
	String->color = Color;
	String->start_angle = CharSize;
	String->end_angle = StringLength;
	String->width = Width;
	String->start_x = StartX;
	String->start_y = StartY;
	for (int i = 0; i < StringLength; i++)
		String->stringdata[i] = *StringData++;
}
/*==============================================================================
			  ##### UI完整图案推送函数 #####
  ==============================================================================
	[..]  该部分提供如下函数:
		  (+) 推送图案 UI_PushUp_Graphs
			(+) 推送字符 UI_PushUp_String
			(+) 删除图层 UI_PushUp_Delete
*/
void UI_PushUp_Graphs(uint8_t Counter /* 1,2,5,7 */, void *Graphs /* 与Counter相一致的UI_Graphx结构体头指针 */, uint8_t RobotID) // UI推送
{
	UI_Graph1_t *Graph = (UI_Graph1_t *)Graphs; // 假设只发一个基本图形

	/* 填充 frame_header */ // 框架
	Graph->Referee_Transmit_Header.SOF = HEADER_SOF;
	if (Counter == 1)
		Graph->Referee_Transmit_Header.data_length = 6 + 1 * 15;
	else if (Counter == 2)
		Graph->Referee_Transmit_Header.data_length = 6 + 2 * 15;
	else if (Counter == 5)
		Graph->Referee_Transmit_Header.data_length = 6 + 5 * 15;
	else if (Counter == 7)
		Graph->Referee_Transmit_Header.data_length = 6 + 7 * 15;
	Graph->Referee_Transmit_Header.seq = Graph->Referee_Transmit_Header.seq + 1;
	Graph->Referee_Transmit_Header.CRC8 = CRC08_Calculate((uint8_t *)(&Graph->Referee_Transmit_Header), 4);

	/* 填充 cmd_id */ // 发送id
	Graph->CMD_ID = ID_robot_interaction;

	/* 填充 student_interactive_header */ // 填充操作手互动帧头
	if (Counter == 1)
		Graph->Interactive_Header.data_cmd_id = UI_DataID_Draw1;
	else if (Counter == 2)
		Graph->Interactive_Header.data_cmd_id = UI_DataID_Draw2;
	else if (Counter == 5)
		Graph->Interactive_Header.data_cmd_id = UI_DataID_Draw5;
	else if (Counter == 7)
		Graph->Interactive_Header.data_cmd_id = UI_DataID_Draw7;
	Graph->Interactive_Header.sender_id = RobotID;		   // 当前机器人ID
	Graph->Interactive_Header.receiver_id = RobotID + 256; // 对应操作手ID

	/* 填充 frame_tail 即CRC16 */ // 框架尾部
	if (Counter == 1)
	{
		UI_Graph1_t *Graph1 = (UI_Graph1_t *)Graphs;
		Graph1->CRC16 = CRC16_Calculate((uint8_t *)Graph1, sizeof(UI_Graph1_t) - 2);
	}
	else if (Counter == 2)
	{
		UI_Graph2_t *Graph2 = (UI_Graph2_t *)Graphs;
		Graph2->CRC16 = CRC16_Calculate((uint8_t *)Graph2, sizeof(UI_Graph2_t) - 2);
	}
	else if (Counter == 5)
	{
		UI_Graph5_t *Graph5 = (UI_Graph5_t *)Graphs;
		Graph5->CRC16 = CRC16_Calculate((uint8_t *)Graph5, sizeof(UI_Graph5_t) - 2);
	}
	else if (Counter == 7)
	{
		UI_Graph7_t *Graph7 = (UI_Graph7_t *)Graphs;
		Graph7->CRC16 = CRC16_Calculate((uint8_t *)Graph7, sizeof(UI_Graph7_t) - 2);
	}

	/* 使用串口PushUp到裁判系统 */
	if (Counter == 1)
		HAL_UART_Transmit_DMA(&Referee_UART, (uint8_t *)Graph, sizeof(UI_Graph1_t));
	else if (Counter == 2)
		HAL_UART_Transmit_DMA(&Referee_UART, (uint8_t *)Graph, sizeof(UI_Graph2_t));
	else if (Counter == 5)
		HAL_UART_Transmit_DMA(&Referee_UART, (uint8_t *)Graph, sizeof(UI_Graph5_t));
	else if (Counter == 7)
		HAL_UART_Transmit_DMA(&Referee_UART, (uint8_t *)Graph, sizeof(UI_Graph7_t));
}

void UI_PushUp_String(UI_String_t *String, uint8_t RobotID)
{
	/* 填充 frame_header */
	String->Referee_Transmit_Header.SOF = HEADER_SOF;
	String->Referee_Transmit_Header.data_length = 6 + 45;
	String->Referee_Transmit_Header.seq = String->Referee_Transmit_Header.seq + 1;
	String->Referee_Transmit_Header.CRC8 = CRC08_Calculate((uint8_t *)(&String->Referee_Transmit_Header), 4);

	/* 填充 cmd_id */
	String->CMD_ID = ID_robot_interaction;

	/* 填充 student_interactive_header */
	String->Interactive_Header.data_cmd_id = UI_DataID_DrawChar;
	String->Interactive_Header.sender_id = RobotID;			// 当前机器人ID
	String->Interactive_Header.receiver_id = RobotID + 256; // 对应操作手ID

	/* 填充 frame_tail 即CRC16 */
	String->CRC16 = CRC16_Calculate((uint8_t *)String, sizeof(UI_String_t) - 2);

	/* 使用串口PushUp到裁判系统 */
	HAL_UART_Transmit_DMA(&Referee_UART, (uint8_t *)String, sizeof(UI_String_t));
}

/*             多个裁判系统数据单独拿出 */

/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       crc8_crc16.c/h
  * @brief      crc8 and crc16 calculate function, verify function, append function.
  *             crc8和crc16计算函数,校验函数,添加函数
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Nov-11-2019     RM              1. done
  *
  *             由大疆官方给出，不需掌握，只要会用就行，检验填充函数

  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
// crc8 generator polynomial:G(x)=x8+x5+x4+1

#define CRC08_INIT (0xff)
#define CRC16_INIT (0xffff)
const uint8_t CRC08_Table[256] =
	{
		0x00,
		0x5e,
		0xbc,
		0xe2,
		0x61,
		0x3f,
		0xdd,
		0x83,
		0xc2,
		0x9c,
		0x7e,
		0x20,
		0xa3,
		0xfd,
		0x1f,
		0x41,
		0x9d,
		0xc3,
		0x21,
		0x7f,
		0xfc,
		0xa2,
		0x40,
		0x1e,
		0x5f,
		0x01,
		0xe3,
		0xbd,
		0x3e,
		0x60,
		0x82,
		0xdc,
		0x23,
		0x7d,
		0x9f,
		0xc1,
		0x42,
		0x1c,
		0xfe,
		0xa0,
		0xe1,
		0xbf,
		0x5d,
		0x03,
		0x80,
		0xde,
		0x3c,
		0x62,
		0xbe,
		0xe0,
		0x02,
		0x5c,
		0xdf,
		0x81,
		0x63,
		0x3d,
		0x7c,
		0x22,
		0xc0,
		0x9e,
		0x1d,
		0x43,
		0xa1,
		0xff,
		0x46,
		0x18,
		0xfa,
		0xa4,
		0x27,
		0x79,
		0x9b,
		0xc5,
		0x84,
		0xda,
		0x38,
		0x66,
		0xe5,
		0xbb,
		0x59,
		0x07,
		0xdb,
		0x85,
		0x67,
		0x39,
		0xba,
		0xe4,
		0x06,
		0x58,
		0x19,
		0x47,
		0xa5,
		0xfb,
		0x78,
		0x26,
		0xc4,
		0x9a,
		0x65,
		0x3b,
		0xd9,
		0x87,
		0x04,
		0x5a,
		0xb8,
		0xe6,
		0xa7,
		0xf9,
		0x1b,
		0x45,
		0xc6,
		0x98,
		0x7a,
		0x24,
		0xf8,
		0xa6,
		0x44,
		0x1a,
		0x99,
		0xc7,
		0x25,
		0x7b,
		0x3a,
		0x64,
		0x86,
		0xd8,
		0x5b,
		0x05,
		0xe7,
		0xb9,
		0x8c,
		0xd2,
		0x30,
		0x6e,
		0xed,
		0xb3,
		0x51,
		0x0f,
		0x4e,
		0x10,
		0xf2,
		0xac,
		0x2f,
		0x71,
		0x93,
		0xcd,
		0x11,
		0x4f,
		0xad,
		0xf3,
		0x70,
		0x2e,
		0xcc,
		0x92,
		0xd3,
		0x8d,
		0x6f,
		0x31,
		0xb2,
		0xec,
		0x0e,
		0x50,
		0xaf,
		0xf1,
		0x13,
		0x4d,
		0xce,
		0x90,
		0x72,
		0x2c,
		0x6d,
		0x33,
		0xd1,
		0x8f,
		0x0c,
		0x52,
		0xb0,
		0xee,
		0x32,
		0x6c,
		0x8e,
		0xd0,
		0x53,
		0x0d,
		0xef,
		0xb1,
		0xf0,
		0xae,
		0x4c,
		0x12,
		0x91,
		0xcf,
		0x2d,
		0x73,
		0xca,
		0x94,
		0x76,
		0x28,
		0xab,
		0xf5,
		0x17,
		0x49,
		0x08,
		0x56,
		0xb4,
		0xea,
		0x69,
		0x37,
		0xd5,
		0x8b,
		0x57,
		0x09,
		0xeb,
		0xb5,
		0x36,
		0x68,
		0x8a,
		0xd4,
		0x95,
		0xcb,
		0x29,
		0x77,
		0xf4,
		0xaa,
		0x48,
		0x16,
		0xe9,
		0xb7,
		0x55,
		0x0b,
		0x88,
		0xd6,
		0x34,
		0x6a,
		0x2b,
		0x75,
		0x97,
		0xc9,
		0x4a,
		0x14,
		0xf6,
		0xa8,
		0x74,
		0x2a,
		0xc8,
		0x96,
		0x15,
		0x4b,
		0xa9,
		0xf7,
		0xb6,
		0xe8,
		0x0a,
		0x54,
		0xd7,
		0x89,
		0x6b,
		0x35,
};
const uint16_t CRC16_Table[256] =
	{
		0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
		0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
		0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
		0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
		0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
		0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
		0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
		0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
		0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
		0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
		0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
		0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
		0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
		0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
		0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
		0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
		0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
		0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
		0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
		0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
		0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
		0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
		0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
		0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
		0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
		0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
		0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
		0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
		0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
		0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
		0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
		0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78};

/*==============================================================================
			  ##### 8位CRC校验函数 #####
  ==============================================================================
	[..]  该部分提供如下函数:
		  (+) 8位CRC校验码计算运算函数 CRC08_Calculate
	  (+) 8位CRC校验码验证验算函数 CRC08_Verify
			(+) 8位CRC校验码末尾添加函数 CRC08_Append
*/
uint8_t CRC08_Calculate(uint8_t *Data, uint32_t Lenth /* Without check code lenth 1 */)
{
	uint8_t CheckCode = CRC08_INIT;
	while (Lenth--)
		CheckCode = CRC08_Table[CheckCode ^ *Data++];
	return CheckCode;
}

uint32_t CRC08_Verify(uint8_t *Data, uint32_t Lenth /* With check code lenth 1 */)
{
	if (Data == NULL || Lenth <= 2)
		return 0;
	return CRC08_Calculate(Data, Lenth - 1) == Data[Lenth - 1];
}

uint32_t CRC08_Append(uint8_t *Data, uint32_t Lenth /* With check code lenth 1 */)
{
	if (Data == NULL || Lenth <= 2)
		return 0;
	Data[Lenth - 1] = CRC08_Calculate(Data, Lenth - 1);
	return 1;
}

/*==============================================================================
			  ##### 16位CRC校验函数 #####
  ==============================================================================
	[..]  该部分提供如下函数:
		  (+) 16位CRC校验码计算运算函数 CRC16_Calculate
	  (+) 16位CRC校验码验证验算函数 CRC16_Verify
			(+) 16位CRC校验码末尾添加函数 CRC16_Append
*/
uint16_t CRC16_Calculate(uint8_t *Data, uint32_t Lenth /* Without check code lenth 2 */)
{
	uint16_t CheckCode = CRC16_INIT;
	if (Data == NULL)
		return 0xFFFF;
	while (Lenth--)
		CheckCode = CheckCode >> 8 ^ CRC16_Table[(CheckCode ^ (uint16_t)*Data++) & 0x00ff];
	return CheckCode;
}

uint32_t CRC16_Verify(uint8_t *Data, uint32_t Lenth /* With check code lenth 2 */)
{
	if (Data == NULL || Lenth <= 2)
		return 0;
	uint16_t Expected = CRC16_Calculate(Data, Lenth - 2);
	return (Expected & 0xff) == Data[Lenth - 2] && ((Expected >> 8) & 0xff) == Data[Lenth - 1];
}

uint32_t CRC16_Append(uint8_t *Data, uint32_t Lenth /* With check code lenth 2 */)
{
	if (Data == NULL || Lenth <= 2)
		return 0;
	uint16_t CheckCode = CRC16_Calculate(Data, Lenth - 2);
	Data[Lenth - 2] = CheckCode >> 0;
	Data[Lenth - 1] = CheckCode >> 8;
	return 1;
}
