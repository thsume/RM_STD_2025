/**
  *****************************************************************************
  * @file       MainControlTask.c/h
  * @brief      主控任务,负责一些乱七八糟的杂活，管理整车状态
  * @note
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Oct-19-2025     BaKa            完成主控任务的移植
  *
  *
  @verbatim
  ==============================================================================
  ==============================================================================
  @endverbatim
  ******************************************************************************
  */

#include "MainControlTask.h"

Complete_State_t Complete_State;
Main_Control_t Main_Control;

void MainControl_Task(void const *argument)
{
  MX_USB_DEVICE_Init();
  const TickType_t xDelay3ms = pdMS_TO_TICKS(3UL);
  TickType_t xLastWakeTime;
  xLastWakeTime = xTaskGetTickCount();
  for (;;)
  {
    SendData_PC();
    HAL_IWDG_Refresh(&hiwdg1);
    vTaskDelayUntil(&xLastWakeTime, xDelay3ms);
  }
}
