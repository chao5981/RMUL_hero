/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    can.c
 * @brief   This file provides code for the configuration
 *          of the CAN instances.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_3TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}
/* CAN2 init function */
void MX_CAN2_Init(void)
{

  /* USER CODE BEGIN CAN2_Init 0 */

  /* USER CODE END CAN2_Init 0 */

  /* USER CODE BEGIN CAN2_Init 1 */

  /* USER CODE END CAN2_Init 1 */
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 6;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_3TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = DISABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = ENABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN2_Init 2 */

  /* USER CODE END CAN2_Init 2 */

}

static uint32_t HAL_RCC_CAN1_CLK_ENABLED=0;

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspInit 0 */

  /* USER CODE END CAN2_MspInit 0 */
    /* CAN2 clock enable */
    __HAL_RCC_CAN2_CLK_ENABLE();
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN2 GPIO Configuration
    PB5     ------> CAN2_RX
    PB6     ------> CAN2_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* CAN2 interrupt Init */
    HAL_NVIC_SetPriority(CAN2_RX1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(CAN2_RX1_IRQn);
  /* USER CODE BEGIN CAN2_MspInit 1 */

  /* USER CODE END CAN2_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspDeInit 0 */

  /* USER CODE END CAN2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN2_CLK_DISABLE();
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN2 GPIO Configuration
    PB5     ------> CAN2_RX
    PB6     ------> CAN2_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_5|GPIO_PIN_6);

    /* CAN2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN2_RX1_IRQn);
  /* USER CODE BEGIN CAN2_MspDeInit 1 */

  /* USER CODE END CAN2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
/**
 * @attention   采用UTF-8字符集编�??
 * @brief       CAN初始�?? 回调
 * @authors     北工大PIP战队 樊郡�??
 * @version     v1.0
 * @date        2024-10-14
 * @details
 */

#include "header.h"

void CAN1_UniversalInit(void)
{
  HAL_CAN_Start(&hcan1);

  // 在我们的�??求中无需过滤报文 因此初始化一个兝许一切报文�?�过的过滤器
  CAN_FilterTypeDef FilterConfig;
  FilterConfig.FilterBank = 0;                      // 过滤器组�??
  FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;  // 过滤模弝：屝蔽佝模弝/列表模弝
  FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT; // 过滤器佝宽：32�??
  FilterConfig.FilterIdHigh = 0x0000;               // 32佝ID
  FilterConfig.FilterIdLow = 0x0000;
  FilterConfig.FilterMaskIdHigh = 0x0000; // 32佝MASK
  FilterConfig.FilterMaskIdLow = 0x0000;
  FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0; // 过滤�??0关蝔到FIFO0
  FilterConfig.FilterActivation = ENABLE;           // �??活滤波器0
  FilterConfig.SlaveStartFilterBank = 14;           // 使用坕个CAN外设时此坂数无愝�??
  HAL_CAN_ConfigFilter(&hcan1, &FilterConfig);

  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void CAN2_UniversalInit(void)
{
  HAL_CAN_Start(&hcan2);

  // 在我们的�??求中无需过滤报文 因此初始化一个兝许一切报文�?�过的过滤器
  CAN_FilterTypeDef FilterConfig;
  FilterConfig.FilterBank = 15;                     // 过滤器组�??
  FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;  // 过滤模弝：屝蔽佝模弝/列表模弝
  FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT; // 过滤器佝宽：32�??
  FilterConfig.FilterIdHigh = 0x0000;               // 32佝ID
  FilterConfig.FilterIdLow = 0x0000;
  FilterConfig.FilterMaskIdHigh = 0x0000; // 32佝MASK
  FilterConfig.FilterMaskIdLow = 0x0000;
  FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO1; // 过滤�??15关蝔到FIFO1
  FilterConfig.FilterActivation = ENABLE;           // �??活滤波器15
  FilterConfig.SlaveStartFilterBank = 14;           // 使用坕个CAN外设时此坂数无愝�??
  HAL_CAN_ConfigFilter(&hcan2, &FilterConfig);

  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef RxMessage;
  uint8_t Data[8] = {0};
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxMessage, Data);

  if (hcan->Instance == CAN1)
  {
    switch (RxMessage.StdId)
    {
    case 0x201:
    case 0x202:
    case 0x203:
    case 0x204:
      if (DjiMotor_CanID_0x200_List[RxMessage.StdId - 0x201] != NULL) // ID1-4的M3508/M2006
        DjiMotor_Update(DjiMotor_CanID_0x200_List[RxMessage.StdId - 0x201], Data);
      break;
    case 0x205:
    case 0x206:
    case 0x207:
    case 0x208:
      if (DjiMotor_CanID_0x1FF_List[RxMessage.StdId - 0x205] != NULL) //ID5-8的M3508/M2006
        DjiMotor_Update(DjiMotor_CanID_0x1FF_List[RxMessage.StdId - 0x205], Data);
      if (DjiMotor_CanID_0x1FE_List[RxMessage.StdId - 0x205] != NULL) //ID1-4的GM6020
        DjiMotor_Update(DjiMotor_CanID_0x1FE_List[RxMessage.StdId - 0x205], Data);
      break;
    case 0x209:
    case 0x20A:
    case 0x20B:
      if (DjiMotor_CanID_0x2FE_List[RxMessage.StdId - 0x209] != NULL) //ID5-7的GM6020
        DjiMotor_Update(DjiMotor_CanID_0x2FE_List[RxMessage.StdId - 0x209], Data);
      break;
    case 0x051:
      SuperCap_RxCallback(Data);
      break;
    default:
      break;
    }
  }
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef RxMessage;
  uint8_t Data[8] = {0};
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &RxMessage, Data);

  if (hcan->Instance == CAN2)
  {
    switch (RxMessage.StdId)
    {
    case BOARD_COMM_DBUS_PAD_CANID:
    case BOARD_COMM_DBUS_MOUSE_CANID:
    case BOARD_COMM_DBUS_KEY_CANID:
      GimbalBoard_ReceiveDBUS(&RxMessage, Data);
      break;
    case BOARD_COMM_SBUS_RAW1_CANID:
    case BOARD_COMM_SBUS_RAW2_CANID:
    case BOARD_COMM_SBUS_RAW3_CANID:
      GimbalBoard_ReceiveSBUS(&RxMessage, Data);
      break;
    case BOARD_COMM_VTM_MOUSE_CANID:
    case BOARD_COMM_VTM_KEY_CANID:
    case BOARD_COMM_VTM_Pad_CANID:
      GimbalBoard_ReceiveVTM(&RxMessage, Data);
      break;
    case BOARD_COMM_RC_VISION_MOUSE_CANID:
    case BOARD_COMM_RC_VISION_KEY_CANID:
      GimbalBoard_ReceiveRcVision(&RxMessage, Data);
      break;
    case BOARD_COMM_GIMBAL_YAW_OUTPUT_CANID:
      GimbalBoard_ReceiveYawOutput(&RxMessage, Data);
      break;
    case BOARD_COMM_GIMBAL_ERROR_CANID:
      GimbalBoard_ReceiveError(&RxMessage, Data);
      break;
    case BOARD_COMM_GIMBAL_STATE_CANID:
      Gimbal.LastOnlineTick = HAL_GetTick();
      GimbalBoard_ReceiveState(&RxMessage, Data);
      break;
    case BOARD_COMM_GIMBAL_SHOOTING_CANID:
      GimbalBoard_ReceiveShooting(&RxMessage, Data);
      break;
    case BOARD_COMM_GIMBAL_FUSION_INS_SPEED_CANID:
      GimbalBoard_ReceiveFusionInsSpeed(&RxMessage, Data);
      break;
    case BOARD_COMM_GIMBAL_DEBUGDATA_CANID:
      GimbalBoard_ReceiveDebugData(&RxMessage, Data);
      break;
    case BOARF_COMM_GIMBAL_UIDATA_CANID:
      GimbalBoarf_ReceiveUIData(&RxMessage, Data);
      break;
    /* 新构型新增报文：发射机构板 -> 底盘板 */
    case BOARD_COMM_SHOOTER_IMU_RATE_CANID:
      GimbalBoard_ReceiveShooterImuRate(&RxMessage, Data);
      break;
    case BOARD_COMM_SHOOTER_IMU_ATT_CANID:
      GimbalBoard_ReceiveShooterImuAtt(&RxMessage, Data);
      break;
    case BOARD_COMM_NUC_GIMBAL_CMD_POS_CANID:
      GimbalBoard_ReceiveNucCmdPos(&RxMessage, Data);
      break;
    case BOARD_COMM_NUC_GIMBAL_CMD_VEL_CANID:
      GimbalBoard_ReceiveNucCmdVel(&RxMessage, Data);
      break;
    case BOARD_COMM_NUC_GIMBAL_CMD_ACC_CANID:
      GimbalBoard_ReceiveNucCmdAcc(&RxMessage, Data);
      break;
    case BOARD_COMM_NUC_GIMBAL_CMD_MODE_CANID:
      GimbalBoard_ReceiveNucCmdMode(&RxMessage, Data);
      break;
    default:
      /* 新构型：大/小 pitch 达妙 DM4310 接在 CAN2（与上下板通信共总线） */
      DM4310_TryUpdate(RxMessage.StdId, Data);
      break;
    }
  }
}
/* USER CODE END 1 */

