#ifndef _UI_COMM_TASK_H_
#define _UI_COMM_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 * @brief       UI通信任务 - UART发送消息队列
 * @details     采用RTOS的邮箱机制 串行化UI的UART发送 避免并发调用HAL_UART_Transmit_IT导致数据丢失
 */

#include "stdint.h"
#include "cmsis_os.h"

#define UI_COMM_MAIL_MAX_SIZE 120  // ui_7_frame_t 最大 120 字节

typedef struct
{
    uint16_t Length;                     // 数据长度
    uint8_t  Data[UI_COMM_MAIL_MAX_SIZE]; // 数据
} UiCommMail_t;

void UiCommTask(void const* argument);

extern osMailQId UiCommTxMailQueue;

#endif
