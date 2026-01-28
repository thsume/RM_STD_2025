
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
#include "referee_usart.h"
#include "main.h"
#include "cmsis_os.h"
#include "usart.h"
#include "referee.h"
#include "FreeRTOS.h"
#include "BSP_FDCAN.h"
#include "arm_math.h"

#define TEST 1
#define mid_angle 4867
uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];

uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
/* protocol解析包结构体 */
unpack_data_t Referee_Unpack_OBJ;
fifo_s_t Referee_FIFO;
TaskStatus_t Referee;

/* 裁判系统串口双缓冲区 */
uint8_t Referee_Buffer[2][USART_RX_BUF_LENGHT];
uint8_t Referee_FIFO_Buffer[REFEREE_FIFO_BUF_LENGTH];

extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;


	 
void usart6_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)                   
{

    //enable the DMA transfer for the receiver and tramsmit request
    //使能DMA串口接收和发送
    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAT);

    //enalbe idle interrupt
    //使能空闲中断
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);

    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart6_rx);
    
    while(((DMA_Stream_TypeDef*)hdma_usart6_rx.Instance)->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_rx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_usart6_rx, DMA_LISR_TCIF1);

    ((DMA_Stream_TypeDef *)hdma_usart6_rx.Instance)->PAR = (uint32_t) & (USART6->RDR);
    //memory buffer 1
    //内存缓冲区1
    ((DMA_Stream_TypeDef *)hdma_usart6_rx.Instance)->M0AR = (uint32_t)(rx1_buf);
    //memory buffer 2
    //内存缓冲区2
    ((DMA_Stream_TypeDef *)hdma_usart6_rx.Instance)->M1AR = (uint32_t)(rx2_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_usart6_rx, dma_buf_num);

    //enable double memory buffer
    //使能双缓冲区
    SET_BIT(((DMA_Stream_TypeDef *)hdma_usart6_rx.Instance)->CR, DMA_SxCR_DBM);

    //enable DMA
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_usart6_rx);

}

void USART6_user_IRQHandler(void)
{
    static volatile uint8_t res;
    if(USART6->ISR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart6);

        static uint16_t this_time_rx_len = 0;

        if ((((DMA_Stream_TypeDef *)hdma_usart6_rx.Instance)->CR & DMA_SxCR_CT) == RESET)
        {
            __HAL_DMA_DISABLE(huart6.hdmarx);
            this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
            __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
            ((DMA_Stream_TypeDef *)huart6.hdmarx->Instance)->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(huart6.hdmarx);
            fifo_s_puts(&Referee_FIFO, (char*)usart6_buf[0], this_time_rx_len);
        }
        else
        {
            __HAL_DMA_DISABLE(huart6.hdmarx);
            this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
            __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
            ((DMA_Stream_TypeDef *)huart6.hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(huart6.hdmarx);
            fifo_s_puts(&Referee_FIFO, (char*)usart6_buf[1], this_time_rx_len);
        }
    }
}
