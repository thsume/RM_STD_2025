#ifndef _REFEREE_H_
#define _REFEREE_H_

#include "string.h"
#include "stdio.h"
#include "protocol.h"
#include "fifo.h"

/***************命令码ID********************/

/*

  0x0001  byte:11  比赛状态数据  1Hz 频率发送
  0x0002  byte:1   比赛结果数据，比赛结束发送
  0x0003  byte:32  机器人血量数据，3Hz频率发送

  0x0101  byte:4   场地事件数据,  1Hz频率
  0x0102  byteP:4  补给站动作标识数据，补给站弹丸释放时触发发送
  0x0104  byte:3   裁判警告数据，己方判罚/判负时触发发送，其余时间以 1Hz 频率发送
  0x0105  byte:3   飞镖发射相关数据, 1Hz

  0x0201  byte:13  机器人性能体系数据  10Hz
  0x0202  byte:16  实时底盘功率和枪口热量数据  50Hz
  0x0203  byte:16  机器人位置数据  1Hz
  0x0204  byte:6   机器人增益数据  3Hz
  0x0205  byte:2   空中支援时间数据  1Hz
  0x0206  byte:1   伤害状态数据，伤害发生后发送
  0x0207  byte:7   实时射击数据，弹丸发射后发送
  0x0208  byte:6   允许发弹量  10Hz
  0x0209  byte:4   机器人 RFID 模块状态  3Hz
  0x020A  byte:6   飞镖选手端指令数据  3Hz
  0x020B  byte:40  地面机器人位置数据  1Hz
  0x020C  byte:4   雷达标记进度数据  1Hz
  0x020D  byte:4   哨兵自主决策信息同步  1Hz
  0x020E  byte:1   雷达自主决策信息同步  1Hz

  0x0301  byte:128 机器人交互数据，发送方触发发送，频率上限为 10Hz
  0x0302  byte:30  自定义控制器与机器人交互数据，发送方触发发送，频率上限为 30Hz
  0x0303  byte:15  选手端小地图交互数据，选手端触发发送
  0x0304  byte:12  键鼠遥控数据， 30Hz
  0x0305  byte:10  选手端小地图接收雷达数据，频率上限为 10Hz
  0x0306  byte:8   自定义控制器与选手端交互数据，发送方触发发送，频率上限为 30Hz
  0x0307  byte:103 选手端小地图接收哨兵数据，频率上限为 1Hz
  0x0308  byte:34  选手端小地图接收机器人数据，频率上限为 3Hz

*/

#define Referee_UART huart6
#define Referee_IRQHandler USART6_IRQHandler

#define JUDGE_FRAME_HEADER 0xA5 // 帧头

#define JUDGE_DATA_ERROR 0
#define JUDGE_DATA_CORRECT 1 // 裁判系统可以不可以用

#define shoot_speed_limit 20;

#define TRUE 1
#define FALSE 0

#define BLUE 0
#define RED 1
// 长度根据协议定义,数据段长度为n需要根据帧头第二字节来获取
#define LEN_HEADER 5 // 帧头长
#define LEN_CMDID 2  // 命令码长度
#define LEN_TAIL 2   // 帧尾CRC16

/* RFID卡类型 */
#define CARD_ATTACK ((uint8_t)0x00)
#define CARD_PROTECT ((uint8_t)0x01)
#define CARD_BLOOD_RED ((uint8_t)0x02)
#define CARD_BLOOD_BLUE ((uint8_t)0x03)
#define CARD_HEAL_RED ((uint8_t)0x04)
#define CARD_HEAL_BLUE ((uint8_t)0x05)
#define CARD_COLD_RED ((uint8_t)0x06)
#define CARD_COLD_BLUE ((uint8_t)0x07)
#define CARD_FORT ((uint8_t)0x08)

#define LEN_HEADER 5 // 帧头长
#define LEN_CMDID 2  // 命令码长度
#define LEN_TAIL 2   // 帧尾CRC16

/* 比赛类型 */
#define Game_Type_RMUC 1     // 超级对抗赛
#define Game_Type_RMUT 2     // 单项赛
#define Game_Type_RMUA 3     // 人工智能挑战赛
#define Game_Type_RMUL_3V3 4 // 高校联盟赛3V3
#define Game_Type_RMUL_1V1 5 // 高校联盟赛1V1

/* 比赛阶段 */
#define Game_Progress_Unstart 0   // 未开始比赛
#define Game_Progress_Prepare 1   // 准备阶段
#define Game_Progress_SelfCheck 2 // 自检阶段
#define Game_Progress_5sCount 3   // 5s倒计时
#define Game_Progress_Battle 4    // 对战中
#define Game_Progress_Calculate 5 // 比赛结算中

/* 比赛结果 */
#define Game_Result_Draw 0    // 平局
#define Game_Result_RedWin 1  // 红方胜利
#define Game_Result_BlueWin 2 // 蓝方胜利

/* UI图形操作 */
#define UI_Graph_invalid 0 // 空操作
#define UI_Graph_Add 1     // 增加图形
#define UI_Graph_Change 2  // 修改图形
#define UI_Graph_Delete 3  // 删除图形

/* UI图形类型 */
#define UI_Graph_Line 0      // 直线
#define UI_Graph_Rectangle 1 // 矩形
#define UI_Graph_Circle 2    // 整圆
#define UI_Graph_Ellipse 3   // 椭圆
#define UI_Graph_Arc 4       // 圆弧
#define UI_Graph_Float 5     // 浮点型
#define UI_Graph_Int 6       // 整形
#define UI_Graph_String 7    // 字符型

/* UI图形颜色 */
#define Main 0   // 红蓝主色
#define yellow 1 // 黄色
#define green 2  // 绿色
#define orange 3 // 橙色
#define purple 4 // 紫色
#define pink 5   // 粉色
#define cyan 6   // 青色
#define black 7  // 黑色
#define white 8  // 白色

/* UI绘制内容cmdID */
#define UI_DataID_Delete 0x100   // 客户端删除图形
#define UI_DataID_Draw1 0x101    // 客户端绘制1个图形
#define UI_DataID_Draw2 0x102    // 客户端绘制2个图形
#define UI_DataID_Draw5 0x103    // 客户端绘制5个图形
#define UI_DataID_Draw7 0x104    // 客户端绘制7个图形
#define UI_DataID_DrawChar 0x110 // 客户端绘制字符图形

/*心跳*/
// bool Judge_IF_Refer_Normal(void);
// #define     IF_REFER_NORMAL      Judge_IF_Refer_Normal()

// 通信协议格式
typedef enum
{
    FRAME_HEADER = 0,
    CMD_ID = 5,
    DATA = 7,
} JudgeFrameOffset;

// frame_header 格式
typedef enum
{
    SOF = 0,         // 起始位
    DATA_LENGTH = 1, // 帧内数据长度,根据这个来获取数据长度
    SEQ = 3,         // 包序号
    CRC8 = 4         // CRC8
} FrameHeaderOffset;

typedef enum
{
    ID_game_state = 0x0001,
    ID_game_result = 0x0002,
    ID_robot_HP = 0x0003,

    ID_event_date = 0x0101,      // 占领状态数据以及各种数据的状态
    ID_shoot_supply = 0x0102,    // 补弹状态
    ID_referee_warning = 0x0104, // 裁判系统判罚警告
    ID_dart_info = 0x0105,       // 飞镖相关状态

    ID_robot_status = 0x0201,    // 机器人功率等级枪口热量上限等数据
    ID_power_heat = 0x0202,      // 底盘功率，枪口热量，电源管理模块的数据
    ID_robot_postion = 0x0203,   // 机器人位置及测速模块朝向
    ID_robot_buff = 0x0204,      // 机器人增益效果
    ID_air_robot = 0x0205,       // 空中机器人状态
    ID_hurt_date = 0x0206,       // 装甲板状态数据
    ID_shootdate = 0x0207,       // 发射机构数据
    ID_allowshoot = 0x0208,      // 允许发弹量
    ID_rfid = 0x0209,            // 场地交互状态
    ID_dart_client = 0x020A,     // 飞镖发射状态
    ID_groundrobot_pos = 0x020B, // 地面机器人位置信息
    ID_radar_mark = 0x020C,      // 雷达标记进度状态
    ID_sentry_info = 0x020D,     // 哨兵远程兑换数据
    ID_radar_info = 0x020E,      // 雷达双倍易伤是否触发判断

    ID_robot_interaction = 0x0301, // 机器人及与主机之间的通信
    ID_custom_robot = 0x0302,      // 自定义控制器与机器人交互数据
    ID_ext_robot = 0x0303,         // 小地图交互数据，云台手下发数据
    ID_keymouse_date = 0x0304,     // 键鼠遥控数据，图传遥控信息，通过图传链路发送
    ID_map_robot_date = 0x0305,    // 选手端小地图接收雷达数据
    ID_custom_client = 0x0306,     // 自定义控制器模拟键鼠数据
    ID_map_date = 0x0307,          // 选手端小地图接受哨兵数据
    ID_custom_info = 0x0308,       // 选手端小地图接受机器人数据
} CmdID;

/* 自定义帧头 */
typedef __packed struct
{
    uint8_t SOF;
    uint16_t DataLength;
    uint8_t Seq;
    uint8_t CRC8;
} xFrameHeader;

// 0x0001
typedef __packed struct
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t SyncTimeStamp;
} game_status_t;

// 0x0002
typedef __packed struct
{
    uint8_t winner;
} game_result_t;

// 0x0003
typedef __packed struct
{
    uint16_t red_1_robot_HP;
    uint16_t red_2_robot_HP;
    uint16_t red_3_robot_HP;
    uint16_t red_4_robot_HP;
    uint16_t red_5_robot_HP;
    uint16_t red_7_robot_HP;
    uint16_t red_outpost_HP;
    uint16_t red_base_HP;
    uint16_t blue_1_robot_HP;
    uint16_t blue_2_robot_HP;
    uint16_t blue_3_robot_HP;
    uint16_t blue_4_robot_HP;
    uint16_t blue_5_robot_HP;
    uint16_t blue_7_robot_HP;
    uint16_t blue_outpost_HP;
    uint16_t blue_base_HP;
} game_robot_HP_t;

// 0x0101
typedef __packed struct
{
    uint32_t event_data;
} event_data_t;

// 0x0102
typedef __packed struct
{
    uint8_t reserved;
    uint8_t supply_robot_id;
    uint8_t supply_projectile_step;
    uint8_t supply_projectile_num;
} ext_supply_projectile_action_t;

// 0x0104
typedef __packed struct
{
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
} referee_warning_t;

// 0x0105
typedef __packed struct
{
    uint8_t dart_remaining_time;
    uint16_t dart_info;
} dart_info_t;

// 0x0201
typedef __packed struct
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_HP;
    uint16_t maximum_HP;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
    uint8_t power_management_gimbal_output : 1;
    uint8_t power_management_chassis_output : 1;
    uint8_t power_management_shooter_output : 1;
} robot_status_t;

// 0x0202
typedef __packed struct
{
    uint16_t chassis_voltage;
    uint16_t chassis_current;
    float chassis_power;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_1_barrel_heat;
    uint16_t shooter_17mm_2_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
} power_heat_data_t;

// 0x0203
typedef __packed struct
{
    float x;
    float y;
    float angle;
} robot_pos_t;

// 0x0204
typedef __packed struct
{
    uint8_t recovery_buff;
    uint8_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
} buff_t;

// 0x0205
typedef __packed struct
{
    uint8_t airforce_status;
    uint8_t time_remain;
} air_support_data_t;

// 0x0206
typedef __packed struct
{
    uint8_t armor_id : 4;
    uint8_t HP_deduction_reason : 4;
} hurt_data_t;

// 0x0207
typedef __packed struct
{
    uint8_t bullet_type;
    uint8_t shooter_number;
    uint8_t launching_frequency;
    float initial_speed;
} shoot_data_t;

// 0x0208
typedef __packed struct
{
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
    uint16_t projectile_allowance_fortress; // 25.7.4
} projectile_allowance_t;

// 0x0209
typedef __packed struct
{
    uint32_t rfid_status;
} rfid_status_t;

// 0x020A        飞镖选手端数据
typedef __packed struct
{
    uint8_t dart_launch_opening_status;
    uint8_t reserved;
    uint16_t target_change_time;
    uint16_t latest_launch_cmd_time;
} dart_client_cmd_t;

// 0x020B
typedef __packed struct
{
    float hero_x;
    float hero_y;
    float engineer_x;
    float engineer_y;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    float standard_5_x;
    float standard_5_y;
} ground_robot_position_t;

// 0x020C
typedef __packed struct
{
    uint8_t mark_hero_progress;
    uint8_t mark_engineer_progress;
    uint8_t mark_standard_3_progress;
    uint8_t mark_standard_4_progress;
    uint8_t mark_standard_5_progress;
    uint8_t mark_sentry_progress;
} radar_mark_data_t;

// 0x020D
typedef __packed struct
{
    uint32_t sentry_info;
} sentry_info_t;

// 0x020E
typedef __packed struct
{
    uint8_t radar_info;
} radar_info_t;

// 0x0301                ui的绘制
/*
    机器人端交互数据    包含多个子ID   整个cmd_id上行频率最大为10Hz，需合理安排带库
    0x0200~0x02FF x≤112         机器人之间通信
    0x0100          2           选手端删除图层
    0x0101          15          选手端绘制一个图形
    0x0102          30          选手端绘制两个图形
    0x0103          75          选手端绘制五个图形
    0x0104         105          选手端绘制七个图形
    0x0110          45          选手端绘制字符图形
    0x0120           4          哨兵自主决策指令
    0x0121           1          雷达自主决策指令
*/
typedef __packed struct
{
    uint16_t data_cmd_id; // 子内容Id
    uint16_t sender_id;   // 发送者ID
    uint16_t receiver_id; //
} robot_interaction_data_t;

// 子id   0x0100   ui删除操作
typedef __packed struct
{
    uint8_t delete_type; // 删除种类  1：删除图层   2：删除所有（应该用不到）
    uint8_t layer;       // 图层数
} delete_data_struct_t;

/*子id   0x0101   */
typedef __packed struct
{
    uint8_t graphic_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;
    uint32_t end_angle : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t radius : 10;
    uint32_t end_x : 11;
    uint32_t end_y : 11;

} graphic_data_struct_t; // 图形的各种配置参数

typedef __packed struct // 绘制UI UI字符串数据
{
    uint8_t string_name[3];
    uint32_t operate_tpye : 3;
    uint32_t graphic_tpye : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t start_angle : 9;
    uint32_t end_angle : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t null;
    uint8_t stringdata[30];
} string_data_struct_t; // 字符串数据的绘制

typedef __packed struct // 绘制UI 绘制1个图形完整结构体
{
    frame_header_struct_t Referee_Transmit_Header;
    uint16_t CMD_ID;
    robot_interaction_data_t Interactive_Header;
    graphic_data_struct_t Graphic[1];
    uint16_t CRC16;
} UI_Graph1_t;

typedef __packed struct // 绘制UI 绘制1个图形完整结构体
{
    frame_header_struct_t Referee_Transmit_Header;
    uint16_t CMD_ID;
    robot_interaction_data_t Interactive_Header;
    graphic_data_struct_t Graphic[2];
    uint16_t CRC16;
} UI_Graph2_t;

typedef __packed struct // 绘制UI 绘制1个图形完整结构体
{
    frame_header_struct_t Referee_Transmit_Header;
    uint16_t CMD_ID;
    robot_interaction_data_t Interactive_Header;
    graphic_data_struct_t Graphic[5];
    uint16_t CRC16;
} UI_Graph5_t;

typedef __packed struct // 绘制UI 绘制1个图形完整结构体
{
    frame_header_struct_t Referee_Transmit_Header;
    uint16_t CMD_ID;
    robot_interaction_data_t Interactive_Header;
    graphic_data_struct_t Graphic[7];
    uint16_t CRC16;
} UI_Graph7_t;

typedef __packed struct // 绘制UI 绘制1个图形完整结构体
{
    frame_header_struct_t Referee_Transmit_Header;
    uint16_t CMD_ID;
    robot_interaction_data_t Interactive_Header;
    delete_data_struct_t Delete;
    uint16_t CRC16;
} UI_Delete_t;

typedef __packed struct // 绘制UI 绘制字符型数据
{
    frame_header_struct_t Referee_Transmit_Header;
    uint16_t CMD_ID;
    robot_interaction_data_t Interactive_Header;
    string_data_struct_t String;
    uint16_t CRC16;
} UI_String_t;

// 子ID  0x0110  包含数据的内容ID 发送者的ID 接受者的ID 字符配置
typedef __packed struct
{
    graphic_data_struct_t grapic_data_struct; // 未知结构体
    uint8_t data[30];
} ext_client_custom_character_t;

// ID  0x0120   哨兵自主决策指令
typedef __packed struct
{
    uint32_t sentry_cmd;
} sentry_cmd_t;

// ID  0x0121   雷达自主决策指令
typedef __packed struct
{
    uint8_t radar_cmd;
} radar_cmd_t;

// ID  0x0302  自定义控制器发送的自定义数据
typedef __packed struct
{
    uint8_t data[113];
} custom_robot_data_t;

// ID  0x0303   小地图交互数据，选手端下发数据
typedef __packed struct
{
    float target_position_x;
    float target_position_y;
    uint8_t cmd_keyboard;
    uint8_t target_robot_id;
    uint8_t cmd_source;
} map_command_t;

// ID  0x0304  键鼠遥控数据
typedef __packed struct
{
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    int8_t left_button_down;
    int8_t right_button_down;
    uint16_t keyboard_value;
    uint16_t reserved;
} remote_control_t;

// ID  0x0305  选手端接受数据
typedef __packed struct
{
    uint16_t target_robot_id;
    float target_position_x;
    float target_position_y;
} map_robot_data_t;

// ID  0x0306   自定义控制器模拟键鼠
typedef __packed struct
{
    uint16_t key_value;
    uint16_t x_position : 12;
    uint16_t mouse_left : 4;
    uint16_t y_position : 12;
    uint16_t mouse_right : 4;
    uint16_t reserved;
} custom_client_data_t;

// ID  0x0307   对哨兵的移动的指令
typedef __packed struct
{
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
    uint16_t sender_id;
} map_data_t;

// ID  0x0308   发送和接收
typedef __packed struct
{
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30];
} custom_info_t;

/* 机器人ID */
#define Robot_ID_Red_Hero 1         // 红方英雄
#define Robot_ID_Red_Engineer 2     // 红方工程
#define Robot_ID_Red_Infantry3 3    // 红方步兵3
#define Robot_ID_Red_Infantry4 4    // 红方步兵4
#define Robot_ID_Red_Infantry5 5    // 红方步兵5
#define Robot_ID_Red_Aerial 6       // 红方无人机
#define Robot_ID_Red_Sentry 7       // 红方哨兵
#define Robot_ID_Red_Darts 8        // 红方飞镖
#define Robot_ID_Red_Radar 9        // 红方雷达
#define Robot_ID_Blue_Hero 101      // 蓝方英雄
#define Robot_ID_Blue_Engineer 102  // 蓝方工程
#define Robot_ID_Blue_Infantry3 103 // 蓝方步兵3
#define Robot_ID_Blue_Infantry4 104 // 蓝方步兵4
#define Robot_ID_Blue_Infantry5 105 // 蓝方步兵5
#define Robot_ID_Blue_Aerial 106    // 蓝方无人机
#define Robot_ID_Blue_Sentry 107    // 蓝方哨兵
#define Robot_ID_Blue_Darts 108     // 蓝方飞镖
#define Robot_ID_Blue_Radar 109     // 蓝方雷达

// 包头结构体
extern xFrameHeader Referee_Receive_Header;
// 0x000n
extern game_status_t game_status;
extern game_result_t game_result;
extern game_robot_HP_t game_robot_HP;
// 0x010n
extern event_data_t event_data;
extern ext_supply_projectile_action_t ext_supply_projectile_action;
extern referee_warning_t referee_warning;
extern dart_info_t dart_info;
// 0x020n
extern robot_status_t robot_status;       // 机器人颜色ID，底盘功率限制，功率的输出
extern power_heat_data_t power_heat_data; // 底盘功率，枪口热量
extern robot_pos_t robot_pos;
extern buff_t buff;
extern hurt_data_t hurt_data;
extern shoot_data_t shoot_data;
extern projectile_allowance_t projectile_allowance;
extern rfid_status_t rfid_status;         // RFID指的是场地交互卡
extern dart_client_cmd_t dart_client_cmd; // 飞镖相关数据  0x020A
extern ground_robot_position_t ground_robot_position;
extern radar_mark_data_t radar_mark_data;
extern sentry_info_t sentry_info;
extern radar_info_t radar_info;
// 0x030n
extern robot_interaction_data_t robot_interaction_data; // 机器人交互数据
extern custom_robot_data_t custom_robot_data;
extern map_command_t map_command;
extern remote_control_t remote_control;
extern map_robot_data_t map_robot_data;
extern custom_client_data_t custom_client_data;
extern map_data_t map_data;
extern custom_info_t custom_info;
// ui绘制
extern UI_Delete_t UI_Delete;
extern UI_String_t UI_String;
extern UI_Graph1_t UI_Graph1;
extern UI_Graph2_t UI_Graph2;
extern UI_Graph5_t UI_Graph5;
extern UI_Graph7_t UI_Graph7;

extern void referee_struct_init(void);
extern void Referee_UnpackFifoData(unpack_data_t *referee_unpack_obj, fifo_s_t *referee_fifo);
extern void Referee_SolveFifoData(uint8_t *frame);
extern void referee_data_BTB(void);
extern void UI_Draw_Line(graphic_data_struct_t *Graph,      // UI图形数据结构体指针
                         char GraphName[3],                 // 图形名 作为客户端的索引
                         uint8_t GraphOperate,              // UI图形操作 对应UI_Graph_XXX的4种操作
                         uint8_t Layer,                     // UI图形图层 [0,9]
                         uint8_t Color,                     // UI图形颜色 对应UI_Color_XXX的9种颜色
                         uint16_t Width,                    // 线宽
                         uint16_t StartX,                   // 起始坐标X
                         uint16_t StartY,                   // 起始坐标Y
                         uint16_t EndX,                     // 截止坐标X
                         uint16_t EndY);                    // 截止坐标Y
extern void UI_Draw_Rectangle(graphic_data_struct_t *Graph, // UI图形数据结构体指针
                              char GraphName[3],            // 图形名 作为客户端的索引
                              uint8_t GraphOperate,         // UI图形操作 对应UI_Graph_XXX的4种操作
                              uint8_t Layer,                // UI图形图层 [0,9]
                              uint8_t Color,                // UI图形颜色 对应UI_Color_XXX的9种颜色
                              uint16_t Width,               // 线宽
                              uint16_t StartX,              // 起始坐标X
                              uint16_t StartY,              // 起始坐标Y
                              uint16_t EndX,                // 截止坐标X
                              uint16_t EndY);               // 截止坐标Y
extern void UI_Draw_Circle(graphic_data_struct_t *Graph,    // UI图形数据结构体指针
                           char GraphName[3],               // 图形名 作为客户端的索引
                           uint8_t GraphOperate,            // UI图形操作 对应UI_Graph_XXX的4种操作
                           uint8_t Layer,                   // UI图形图层 [0,9]
                           uint8_t Color,                   // UI图形颜色 对应UI_Color_XXX的9种颜色
                           uint16_t Width,                  // 线宽
                           uint16_t CenterX,                // 圆心坐标X
                           uint16_t CenterY,                // 圆心坐标Y
                           uint16_t Radius);                // 半径
extern void UI_Draw_Ellipse(graphic_data_struct_t *Graph,   // UI图形数据结构体指针
                            char GraphName[3],              // 图形名 作为客户端的索引
                            uint8_t GraphOperate,           // UI图形操作 对应UI_Graph_XXX的4种操作
                            uint8_t Layer,                  // UI图形图层 [0,9]
                            uint8_t Color,                  // UI图形颜色 对应UI_Color_XXX的9种颜色
                            uint16_t Width,                 // 线宽
                            uint16_t CenterX,               // 圆心坐标X
                            uint16_t CenterY,               // 圆心坐标Y
                            uint16_t XHalfAxis,             // X半轴长
                            uint16_t YHalfAxis);            // Y半轴长
extern void UI_Draw_Arc(graphic_data_struct_t *Graph,       // UI图形数据结构体指针
                        char GraphName[3],                  // 图形名 作为客户端的索引
                        uint8_t GraphOperate,               // UI图形操作 对应UI_Graph_XXX的4种操作
                        uint8_t Layer,                      // UI图形图层 [0,9]
                        uint8_t Color,                      // UI图形颜色 对应UI_Color_XXX的9种颜色
                        uint16_t StartAngle,                // 起始角度 [0,360]
                        uint16_t EndAngle,                  // 截止角度 [0,360]
                        uint16_t Width,                     // 线宽
                        uint16_t CenterX,                   // 圆心坐标X
                        uint16_t CenterY,                   // 圆心坐标Y
                        uint16_t XHalfAxis,                 // X半轴长
                        uint16_t YHalfAxis);                // Y半轴长
extern void UI_Draw_Float(graphic_data_struct_t *Graph,     // UI图形数据结构体指针
                          char GraphName[3],                // 图形名 作为客户端的索引
                          uint8_t GraphOperate,             // UI图形操作 对应UI_Graph_XXX的4种操作
                          uint8_t Layer,                    // UI图形图层 [0,9]
                          uint8_t Color,                    // UI图形颜色 对应UI_Color_XXX的9种颜色
                          uint16_t NumberSize,              // 字体大小
                          uint16_t Significant,             // 有效位数
                          uint16_t Width,                   // 线宽
                          uint16_t StartX,                  // 起始坐标X
                          uint16_t StartY,                  // 起始坐标Y
                          float FloatData);                 // 数字内容
extern void UI_Draw_Int(graphic_data_struct_t *Graph,       // UI图形数据结构体指针
                        char GraphName[3],                  // 图形名 作为客户端的索引
                        uint8_t GraphOperate,               // UI图形操作 对应UI_Graph_XXX的4种操作
                        uint8_t Layer,                      // UI图形图层 [0,9]
                        uint8_t Color,                      // UI图形颜色 对应UI_Color_XXX的9种颜色
                        uint16_t NumberSize,                // 字体大小
                        uint16_t Width,                     // 线宽
                        uint16_t StartX,                    // 起始坐标X
                        uint16_t StartY,                    // 起始坐标Y
                        int32_t IntData);                   // 数字内容
extern void UI_Draw_String(string_data_struct_t *String,    // UI图形数据结构体指针
                           char StringName[3],              // 图形名 作为客户端的索引
                           uint8_t StringOperate,           // UI图形操作 对应UI_Graph_XXX的4种操作
                           uint8_t Layer,                   // UI图形图层 [0,9]
                           uint8_t Color,                   // UI图形颜色 对应UI_Color_XXX的9种颜色
                           uint16_t CharSize,               // 字体大小
                           uint16_t StringLength,           // 字符串长度
                           uint16_t Width,                  // 线宽
                           uint16_t StartX,                 // 起始坐标X
                           uint16_t StartY,                 // 起始坐标Y
                           char *StringData);               // 字符串内容

extern void UI_PushUp_Graphs(uint8_t Counter, void *Graphs, uint8_t RobotID);
extern void UI_PushUp_String(UI_String_t *String, uint8_t RobotID);
extern void UI_PushUp_Delete(UI_Delete_t *Delete, uint8_t RobotID);

extern uint8_t CRC08_Calculate(uint8_t *Data, uint32_t Lenth /* Without check code lenth 1 */);

extern uint32_t CRC08_Verify(uint8_t *Data, uint32_t Lenth /* With check code lenth 1 */);

extern uint32_t CRC08_Append(uint8_t *Data, uint32_t Lenth /* With check code lenth 1 */);

extern uint16_t CRC16_Calculate(uint8_t *Data, uint32_t Lenth /* Without check code lenth 2 */);

extern uint32_t CRC16_Verify(uint8_t *Data, uint32_t Lenth /* With check code lenth 2 */);

extern uint32_t CRC16_Append(uint8_t *Data, uint32_t Lenth /* With check code lenth 2 */);

#endif
