#include "RefereeTask.h"
#include "BSP_FDCAN.h"
#include "arm_math.h"
#include "referee_usart.h"
#include "referee.h"
/*********************************外部变量*************************************/
extern power_manager_t power_manager;

/*********************************宏定义***************************************/
#define pi 3.1415926535
/*********************************全局变量*************************************/
int aaa, bbb;

/*********************************任务函数*************************************/
void Referee_Task(void const *argument)
{
	const TickType_t xDelay50ms = pdMS_TO_TICKS(50UL);
	TickType_t xLastWakeTime;
	xLastWakeTime = xTaskGetTickCount();
	for (;;)
	{
		vTaskDelay(40);
		Referee_UnpackFifoData(&Referee_Unpack_OBJ, &Referee_FIFO);
		referee_data_BTB();
		Robot_ID_Current = robot_status.robot_id;
		//    vTaskDelayUntil(&xLastWakeTime, xDelay10ms);
		/*大弹丸击中前哨站或基地特效*/

		/*动态ui数据*/
		Follow_error_yaw_encoder = ((double)(can1_motor[0].DM_ecd - mid_angle));
		if (Follow_error_yaw_encoder > pi)
			Follow_error_yaw_encoder -= 2 * pi;
		if (Follow_error_yaw_encoder < -pi)
			Follow_error_yaw_encoder += 2 * pi;

		//			Follow_error_yaw = Follow_error_yaw_encoder /4096*pi;
		Follow_error_yaw = Follow_error_yaw_encoder + pi;

		// 电容
		Cap_remain_line = 400 + ((double)(power_manager.cap_out) / 10.f * (double)(power_manager.cap_out) / 10.f - 7.0 * 7.0) / (23.5 * 23.5 - 7 * 7.0) * 350;

		// 正装甲板
		Arc_ecd_start = (-Follow_error_yaw / pi * 180 - 30) + 360;
		Arc_ecd_end = (-Follow_error_yaw / pi * 180 + 30) + 360;
		if (Arc_ecd_start < 0 || Arc_ecd_end < 0)
		{
			Arc_ecd_start += 360;
			Arc_ecd_end += 360;
		}
		if (Arc_ecd_end < Arc_ecd_start)
		{
			Arc_ecd_start += 360;
			Arc_ecd_end += 360;
		}

		if (UI_PushUp_Country2 >= 10000)
			UI_PushUp_Country2 = 1;
		if (UI_static_refresh >= 10000)
			UI_static_refresh = 60;

		if (UI_static_refresh <= 60 || UI_static_refresh % 20 == 0)
		{
			/*ui绘制任务,轮询*/
			if (UI_PushUp_Country1 == 1) // 静态ui预绘制  包含中间瞄准线 直线
			{
				//				UI_Draw_Line(&UI_Graph7.Graphic[1],"001",UI_Graph_Add,1,white,5,960 ,400,960 ,450);//中心竖线
				UI_Draw_Arc(&UI_Graph7.Graphic[1], "001", UI_Graph_Add, 1, white, 0, 360, 10, 960, 460, 2, 2); // 准心
				//				UI_Draw_Line(&UI_Graph7.Graphic[2],"002",UI_Graph_Add,1,white,2,900 ,414,1020,414);//近距离
				//				UI_Draw_Line(&UI_Graph7.Graphic[5],"005",UI_Graph_Add,1,cyan ,2,655 ,110,740 ,300);//左宽度线//615,110,705,300
				//				UI_Draw_Line(&UI_Graph7.Graphic[6],"006",UI_Graph_Add,1,cyan ,2,1225,110,1125,300);//右宽度线//1200,110,1120,300
				//				UI_Draw_Line(&UI_Graph7.Graphic[0],"016",UI_Graph_Add,1,white,2,890 ,540,930 ,540);//中心横线

				UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
				UI_PushUp_Country1++;
				UI_static_refresh++;
				continue;
			}
			if (UI_PushUp_Country1 == 2) // 静态UI预绘制  矩形绘制补充
			{
				UI_Draw_String(&UI_String.String, "701", UI_Graph_Add, 5, orange, 20, 8, 3, 50, 680, Fire_C); // 火控

				UI_PushUp_String(&UI_String, Robot_ID_Current);
				UI_PushUp_Country1++;
				UI_static_refresh++;
				continue;
			}

			if (UI_PushUp_Country1 == 3) // 静态UI预绘制  最右侧两个圆弧
			{
				UI_Draw_String(&UI_String.String, "702", UI_Graph_Add, 5, orange, 20, 8, 3, 50, 800, Fric); // 摩擦轮

				UI_PushUp_String(&UI_String, Robot_ID_Current);
				UI_PushUp_Country1++;
				UI_static_refresh++;
				continue;
			}

			if (UI_PushUp_Country1 == 4) // 静态UI预绘制   字符型绘制     注意字体大小和线宽
			{
				UI_Draw_String(&UI_String.String, "703", UI_Graph_Add, 5, white, 20, 8, 3, 50, 740, AUTO); // ai_mode

				UI_PushUp_String(&UI_String, Robot_ID_Current);
				UI_PushUp_Country1++;
				UI_static_refresh++;
				continue;
			}
			if (UI_PushUp_Country1 == 5) // 动态ui预绘制    除字符型数据外的动态数据的预绘制
			{
				UI_Draw_Line(&UI_Graph7.Graphic[0], "007", UI_Graph_Add, 1, green, 20, 1750, 400, 1750, Cap_remain_line);			   // 电容
				UI_Draw_Line(&UI_Graph7.Graphic[1], "008", UI_Graph_Add, 1, white, 2, 1740, 700, 1760, 700);						   // 85%
				UI_Draw_Line(&UI_Graph7.Graphic[2], "009", UI_Graph_Add, 1, purple, 2, 1740, 610, 1760, 610);						   // 60%
				UI_Draw_Line(&UI_Graph7.Graphic[3], "010", UI_Graph_Add, 1, black, 2, 1740, 505, 1760, 505);						   // 30%
				UI_Draw_Int(&UI_Graph7.Graphic[5], "601", UI_Graph_Add, 1, purple, 20, 3, 180, 800, Complete_State.fric_state);		   // 摩擦轮状态
				UI_Draw_Int(&UI_Graph7.Graphic[6], "602", UI_Graph_Add, 1, purple, 20, 3, 180, 680, Complete_State.Fire_Control);		   // 火控状态
				UI_Draw_Arc(&UI_Graph7.Graphic[4], "403", UI_Graph_Add, 1, yellow, Arc_ecd_start, Arc_ecd_end, 3, 960, 540, 350, 350); // 表示正装甲板

				UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
				UI_PushUp_Country1++;
				UI_static_refresh++;
				continue;
			}
			if (UI_PushUp_Country1 == 6)
			{
				if (robot_status.robot_id > 100)
				{
					UI_Draw_Int(&UI_Graph7.Graphic[0], "021", UI_Graph_Add, 1, pink, 20, 3, 760, 890, game_robot_HP.red_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[1], "022", UI_Graph_Add, 1, pink, 20, 3, 645, 890, game_robot_HP.red_2_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[2], "023", UI_Graph_Add, 1, pink, 20, 3, 520, 890, game_robot_HP.red_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[3], "024", UI_Graph_Add, 1, pink, 20, 3, 410, 890, game_robot_HP.red_4_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[4], "025", UI_Graph_Add, 1, pink, 20, 3, 1120, 890, game_robot_HP.blue_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[5], "026", UI_Graph_Add, 1, pink, 20, 3, 1370, 890, game_robot_HP.blue_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[6], "027", UI_Graph_Add, 1, pink, 20, 3, 1490, 890, game_robot_HP.blue_4_robot_HP);
				}
				else
				{
					UI_Draw_Int(&UI_Graph7.Graphic[0], "021", UI_Graph_Add, 1, pink, 20, 3, 1120, 890, game_robot_HP.blue_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[1], "022", UI_Graph_Add, 1, pink, 20, 3, 1245, 890, game_robot_HP.blue_2_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[2], "023", UI_Graph_Add, 1, pink, 20, 3, 1370, 890, game_robot_HP.blue_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[3], "024", UI_Graph_Add, 1, pink, 20, 3, 1490, 890, game_robot_HP.blue_4_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[4], "025", UI_Graph_Add, 1, pink, 20, 3, 150, 890, game_robot_HP.red_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[5], "026", UI_Graph_Add, 1, pink, 20, 3, 520, 890, game_robot_HP.red_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[6], "027", UI_Graph_Add, 1, pink, 20, 3, 410, 890, game_robot_HP.red_4_robot_HP);
				}
				UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
				UI_PushUp_Country1 = 1;
				UI_static_refresh++;
				continue;
			}
		}
		// 动态ui更新
		else
		{
			UI_static_refresh++;

			if (UI_PushUp_Country2 == 1) // 动态ui刷新    除字符型数据外的动态数据的预绘制
			{
				if (Complete_State.AI_Mode)
					UI_Draw_String(&UI_String.String, "703", UI_Graph_Change, 5, white, 20, 8, 3, 50, 740, AUTO); // ai_mode
				else if (Complete_State.AI_Mode == 0)
					UI_Draw_String(&UI_String.String, "703", UI_Graph_Change, 5, yellow, 20, 8, 3, 50, 740, AUTO); // ai_mode

				UI_PushUp_String(&UI_String, Robot_ID_Current);
				UI_PushUp_Country2++;
				continue;
			}

			if (UI_PushUp_Country2 == 2) // 动态UI刷新绘制    字符型
			{
				if (Complete_State.Unline_Charge)
				{
					UI_Draw_Line(&UI_Graph7.Graphic[0], "007", UI_Graph_Change, 1, white, 20, 1750, 400, 1750, Cap_remain_line); // 电容
				}
				else if (Complete_State.drift)
				{
					UI_Draw_Line(&UI_Graph7.Graphic[0], "007", UI_Graph_Change, 1, yellow, 20, 1750, 400, 1750, Cap_remain_line); // 电容
				}
				else
				{
					UI_Draw_Line(&UI_Graph7.Graphic[0], "007", UI_Graph_Change, 1, green, 20, 1750, 400, 1750, Cap_remain_line); // 电容
				}
				UI_Draw_Line(&UI_Graph7.Graphic[1], "008", UI_Graph_Change, 1, white, 2, 1740, 700, 1760, 700);					  // 85%
				UI_Draw_Line(&UI_Graph7.Graphic[2], "009", UI_Graph_Change, 1, purple, 2, 1740, 610, 1760, 610);				  // 60%
				UI_Draw_Line(&UI_Graph7.Graphic[3], "010", UI_Graph_Change, 1, black, 2, 1740, 505, 1760, 505);					  // 30%
				UI_Draw_Int(&UI_Graph7.Graphic[5], "601", UI_Graph_Change, 1, purple, 20, 3, 180, 800, Complete_State.fric_state);	  // 摩擦轮状态
				UI_Draw_Int(&UI_Graph7.Graphic[6], "602", UI_Graph_Change, 1, purple, 20, 3, 180, 680, Complete_State.Fire_Control); // 火控状态

				UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
				UI_PushUp_Country2++;
				continue;
			}

			if (UI_PushUp_Country2 == 3)
			{
				if (Complete_State.AI_State == 1)
				{
					UI_Draw_Arc(&UI_Graph7.Graphic[0], "401", UI_Graph_Add, 1, cyan, 60, 120, 6, 948, 540, 100, 120);  // 自瞄1
					UI_Draw_Arc(&UI_Graph7.Graphic[1], "402", UI_Graph_Add, 1, cyan, 240, 300, 6, 975, 540, 100, 120); // 自瞄2
				}
				else if (Complete_State.AI_State == 0)
				{
					UI_Draw_Arc(&UI_Graph7.Graphic[0], "401", UI_Graph_Delete, 1, cyan, 60, 120, 6, 948, 540, 100, 120);  // 自瞄1
					UI_Draw_Arc(&UI_Graph7.Graphic[1], "402", UI_Graph_Delete, 1, cyan, 240, 300, 6, 975, 540, 100, 120); // 自瞄2
				}

				UI_Draw_Arc(&UI_Graph7.Graphic[2], "403", UI_Graph_Change, 1, yellow, Arc_ecd_start, Arc_ecd_end, 3, 960, 540, 350, 350); // 表示正装甲板

				UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
				UI_PushUp_Country2++;
				continue;
			}

			if (UI_PushUp_Country2 == 4)
			{
				if (robot_status.robot_id > 100)
				{
					UI_Draw_Int(&UI_Graph7.Graphic[0], "021", UI_Graph_Change, 1, pink, 20, 3, 760, 890, game_robot_HP.red_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[1], "022", UI_Graph_Change, 1, pink, 20, 3, 645, 890, game_robot_HP.red_2_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[2], "023", UI_Graph_Change, 1, pink, 20, 3, 520, 890, game_robot_HP.red_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[3], "024", UI_Graph_Change, 1, pink, 20, 3, 410, 890, game_robot_HP.red_4_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[4], "025", UI_Graph_Change, 1, pink, 20, 3, 1120, 890, game_robot_HP.blue_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[5], "026", UI_Graph_Change, 1, pink, 20, 3, 1370, 890, game_robot_HP.blue_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[6], "027", UI_Graph_Change, 1, pink, 20, 3, 1490, 890, game_robot_HP.blue_4_robot_HP);
				}
				else
				{
					UI_Draw_Int(&UI_Graph7.Graphic[0], "021", UI_Graph_Change, 1, pink, 20, 3, 1120, 890, game_robot_HP.blue_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[1], "022", UI_Graph_Change, 1, pink, 20, 3, 1245, 890, game_robot_HP.blue_2_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[2], "023", UI_Graph_Change, 1, pink, 20, 3, 1370, 890, game_robot_HP.blue_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[3], "024", UI_Graph_Change, 1, pink, 20, 3, 1490, 890, game_robot_HP.blue_4_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[4], "025", UI_Graph_Change, 1, pink, 20, 3, 150, 890, game_robot_HP.red_1_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[5], "026", UI_Graph_Change, 1, pink, 20, 3, 520, 890, game_robot_HP.red_3_robot_HP);
					UI_Draw_Int(&UI_Graph7.Graphic[6], "027", UI_Graph_Change, 1, pink, 20, 3, 410, 890, game_robot_HP.red_4_robot_HP);
				}
				UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
				UI_PushUp_Country2 = 1;
			}
		}
		vTaskDelayUntil(&xLastWakeTime, xDelay50ms);
	}
}

/*********************************函数区***************************************/
