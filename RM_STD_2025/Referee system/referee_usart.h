/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       referee_usart_task.c/h
  * @brief      RM referee system data solve. RM裁判系统数据处理
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Nov-11-2019     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#ifndef REFEREE_USART_TASK_H
#define REFEREE_USART_TASK_H
#include "main.h"
#include "fifo.h"
#include "protocol.h"
#define USART_RX_BUF_LENGHT     512
#define REFEREE_FIFO_BUF_LENGTH 1024

/**
  * @brief          referee task
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
/**
  * @brief          裁判系统任务
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
//extern void referee_usart_task(void const * argument);
extern uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];
extern uint8_t rx_buffer[2][USART_RX_BUF_LENGHT];
void Referee_Init(void);
extern uint8_t buf0_end_flag ;
extern fifo_s_t Referee_FIFO;
extern uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
extern void usart6_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
extern uint8_t Referee_FIFO_Buffer[REFEREE_FIFO_BUF_LENGTH];
extern unpack_data_t Referee_Unpack_OBJ;

void REFEREE_IRQHandler(void);

void USART6_user_IRQHandler(void);
#endif
