/**
 * @attention   采用UTF-8字符集编码
 * @brief       超级电容
 * @authors     北工大PIP战队 刘诗厚
 * @version     v1.2
 * @date        2025-10-6
 * @details     新版超级电容
 */

#include "header.h"

SuperCap_t SuperCap = {0};

void SuperCap_RxCallback(uint8_t data[8])
{
  SuperCap.Rx.errorCode = data[0];
  memcpy(&SuperCap.Rx.chassisPower, &data[1], sizeof(float));
  SuperCap.Rx.chassisPowerLimit = data[5] << 8 | data[6];
  SuperCap.Rx.capEnergy = data[7];

  SuperCap.LastOnlineTick = HAL_GetTick();
}

void SuperCap_SendMessage(void)
{
  CAN_TxHeaderTypeDef TxMessage = {0};
  uint32_t TxFifoUsed;
  TxMessage.DLC = 8;
  TxMessage.StdId = 0x61;

  HAL_CAN_AddTxMessage(&hcan1, &TxMessage, (uint8_t *)&SuperCap.Tx, &TxFifoUsed);
}

uint8_t SuperCap_Checkconnect(void)
{
  static uint8_t connect_flag = 1U; // 断连状态标志（静态变量，保持状态）
  uint32_t current_tick = HAL_GetTick();
  uint32_t tick_diff = 0U;

  // 计算当前时间与最后一次通信时间的差值（处理32位计数器溢出）
  if (current_tick >= SuperCap.LastOnlineTick)
  {
    // 未溢出：直接相减
    tick_diff = current_tick - SuperCap.LastOnlineTick;
  }
  else
  {
    // 溢出后
    tick_diff = (UINT32_MAX - SuperCap.LastOnlineTick) + current_tick + 1U;
  }

  // 判定逻辑：超过阈值则触发断连故障
  if (tick_diff > SUPERCAP_OFFLINE_THRESHOLD)
  {
    if (connect_flag == 1U) // 首次触发断连，避免重复执行
    {
      connect_flag = 0U; // 标记为断连状态
    }
  }
  else // 通信正常，清除断连故障
  {
    if (connect_flag == 0U) // 首次恢复连接，避免重复执行
    {
      connect_flag = 1U; // 标记为正常状态
    }
  }

  return connect_flag; // 返回当前断连状态
}
