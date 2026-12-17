/**
 * @attention   采用UTF-8字符集编码
 * @file        UiCommTask.c
 * @brief       UI通信任务
 * @authors     北工大PIP战队 季可斌
 * @version     v1.0
 * @date        2026-03-30
 * @details     采用RTOS的邮箱机制，串行化UI的UART发送，解决 print_message 并发调用导致的数据丢失问题。
 */

#include "header.h"

osMailQId UiCommTxMailQueue = NULL;
osMailQDef(UiCommTx, 32, UiCommMail_t);

osSemaphoreId UiCommTxSemaphore = NULL;
osSemaphoreDef(UiCommTxSem);

/// @brief UART6发送完成回调 释放信号量通知UiCommTask可以发送下一帧
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart6)
  {
    osSemaphoreRelease(UiCommTxSemaphore);
  }
}

/// @brief 从邮箱队列中取出UI消息并通过UART发送 确保串行化
/// @param argument
void UiCommTask(void const *argument)
{
  UiCommTxMailQueue = osMailCreate(osMailQ(UiCommTx), NULL);
  UiCommTxSemaphore = osSemaphoreCreate(osSemaphore(UiCommTxSem), 1);

  while (1)
  {
    osEvent MailEvent;
    UiCommMail_t *TxMail;

    MailEvent = osMailGet(UiCommTxMailQueue, osWaitForever);
    TxMail = (UiCommMail_t *)MailEvent.value.p;

    // 获取信号量 等待上一次发送完成
    osSemaphoreWait(UiCommTxSemaphore, osWaitForever);

    HAL_UART_Transmit_DMA(&huart6, TxMail->Data, TxMail->Length);

    // 等待本次发送完成后再释放邮件内存
    osSemaphoreWait(UiCommTxSemaphore, osWaitForever);
    osSemaphoreRelease(UiCommTxSemaphore);

    osMailFree(UiCommTxMailQueue, TxMail);

    // 帧间延时 裁判系统需要时间处理每一帧
    osDelay(50);
  }
}
