/**
 * @attention   采用UTF-8字符集编码
 * @brief       上下板通信任务
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.1
 * @date        2025-03-14
 * @details     采用RTOS的邮箱机制 扩展了CAN外设原本只有3个的硬件发送缓冲区
 */

#include "header.h"

osMailQId BoardCommTxMailQueue = NULL;
osMailQDef(BoardCommTx, 32, BoardCommCanMail_t);

volatile uint32_t BoardCommCanTxErrorCount = 0;
volatile uint32_t BoardCommCanBusyDropCount = 0;
volatile uint32_t BoardCommLastCanError = 0;

/// @brief CAN的发送邮箱只有三个缓冲 在这个任务中通过消息队列的方式增加一个外部缓冲
///        COMM. -> communication
/// @param argument 
void BoardCommTask(void const* argument)
{
    BoardCommTxMailQueue = osMailCreate(osMailQ(BoardCommTx), NULL);

    osPriority Priority = osThreadGetPriority(osThreadGetId());

    while (1)
    {
        osEvent MailEvent;
        BoardCommCanMail_t* TxMail;

        MailEvent = osMailGet(BoardCommTxMailQueue, osWaitForever);

        if (MailEvent.status != osEventMail)
        {
            continue;
        }

        TxMail = (BoardCommCanMail_t *)MailEvent.value.p;

        /* 新构型：CAN2 同时挂大/小 pitch 的 DM4310 与发射机构板。
           只有状态 B（已装发射机构）才向发射机构板发板间报文；
           状态 A / 失能时不发送，避免占用 CAN2 发送邮箱和总线。
           DM4310 的控制帧由 DM4310.c 直接发送，不经过本队列。 */
        if (Controller.RobotState == ROBOT_STATE_B)
        {
            CAN_TxHeaderTypeDef TxMessage = {0};
            TxMessage.StdId = TxMail->ID;
            TxMessage.DLC = TxMail->DLC;

            uint8_t Retry = 2;
            while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0 && Retry-- > 0)
            {
                osDelay(1);
            }

            if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 0)
            {
                uint32_t Mailbox;
                HAL_StatusTypeDef Status =
                    HAL_CAN_AddTxMessage(&hcan2, &TxMessage, TxMail->Data, &Mailbox);

                if (Status != HAL_OK)
                {
                    BoardCommCanTxErrorCount++;
                    BoardCommLastCanError = HAL_CAN_GetError(&hcan2);
                }
            }
            else
            {
                BoardCommCanBusyDropCount++;
                BoardCommLastCanError = HAL_CAN_GetError(&hcan2);
            }
        }

        osMailFree(BoardCommTxMailQueue, TxMail);
    }
}
