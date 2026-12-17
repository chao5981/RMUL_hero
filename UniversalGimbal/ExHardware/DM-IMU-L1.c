/**
 * @file    DM-IMU-L1.c
 * @author  北工大PIP战队 李岢锦
 * @brief   达秒IMU-L1接口（CAN通信）
 * @version 0.1
 * @date    2026-07-20
 * @details 虽然按照官方例程保留了波特率、CANID修改等函数，但是建议一次性在上位机里配好
 *          没有保留校准函数，因为按照手册说明校准需要翻六个面，不实用，需要校准直接拿下来在上位机里做校准
 *          没有保留通信端口切换，用485通讯的话还得用ttl转uart，用不上
 */

#include "header.h"

/**
 * @brief 达妙IMU初始化
 * @param DM_IMU 
 * @param TX_ID 控制报文的CANID 对应CANID
 * @param RX_ID 反馈报文的CANID 对应MasterID
 */
void DM_IMU_Init(DM_IMU_t *DM_IMU, uint8_t TX_ID, uint8_t RX_ID)
{
    DM_IMU->Pitch = 0;
    DM_IMU->Roll  = 0;
    DM_IMU->Yaw   = 0;
    for (int i = 0; i < 3; i++)
    {
        DM_IMU->Gyro[i]  = 0;
        DM_IMU->Accel[i] = 0;
    }
    DM_IMU->Q[0] = 1;
    DM_IMU->Q[1] = 0;
    DM_IMU->Q[2] = 0;
    DM_IMU->Q[3] = 0;
    
    DM_IMU->TX_ID = TX_ID;
    DM_IMU->RX_ID = RX_ID;
}

/**
 * @brief 发送指令
 * @param Reg_ID 
 * @param WR_ID 
 */
void DM_IMU_OutputCMD(DM_IMU_t *DM_IMU, uint8_t Reg_ID, uint8_t WR_ID, uint32_t DATA)
{
    CAN_TxHeaderTypeDef TxMessage = { 0 };
    uint8_t Data[8] = { 0 };

    TxMessage.StdId = DM_IMU->TX_ID;
    TxMessage.DLC = 8;

    // TxMessage.IDE=CAN_ID_STD;
    // TxMessage.RTR=CAN_RTR_DATA;
    //uint8_t cmd[4]={(uint8_t)can_id,(uint8_t)(can_id>>8),reg,0xCC};

    Data[0] = 0xcc;
    Data[1] = Reg_ID;
    Data[2] = WR_ID;
    Data[3] = 0xDD;
    memcpy(Data+4, &DATA, 4);

    uint32_t TxFifoUsed;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) > 1)
    {
        HAL_CAN_AddTxMessage(&hcan2, &TxMessage, Data, &TxFifoUsed);
    }
}

/**
 * @brief 更新加速度数据
 * @param DM_IMU 
 * @param Data 
 */
void DM_IMU_UpdateAccel(DM_IMU_t *DM_IMU, uint8_t* Data)
{
    uint16_t accel[3];
    
    accel[0] = Data[3] << 8 | Data[2];
    accel[1] = Data[5] << 8 | Data[4];
    accel[2] = Data[7] << 8 | Data[6];

    DM_IMU->Accel[0] = uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    DM_IMU->Accel[1] = uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    DM_IMU->Accel[2] = uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
}

/**
 * @brief 更新角速度数据
 * @param DM_IMU 
 * @param Data 
 */
void DM_IMU_UpdateGyro(DM_IMU_t *DM_IMU, uint8_t* Data)
{
    uint16_t gyro[3];

    gyro[0] = Data[3] << 8 | Data[2];
    gyro[1] = Data[5] << 8 | Data[4];
    gyro[2] = Data[7] << 8 | Data[6];

    DM_IMU->Gyro[0] = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    DM_IMU->Gyro[1] = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    DM_IMU->Gyro[2] = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
}

/**
 * @brief 更新欧拉角数据
 * @param DM_IMU 
 * @param Data 
 */
void DM_IMU_UpdateEuler(DM_IMU_t *DM_IMU, uint8_t* Data)
{
    int euler[3];

    euler[0] = Data[3] << 8 | Data[2];
    euler[1] = Data[5] << 8 | Data[4];
    euler[2] = Data[7] << 8 | Data[6];

    DM_IMU->Pitch   = uint_to_float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
    DM_IMU->Yaw     = uint_to_float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);
    DM_IMU->Roll    = uint_to_float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
}

/**
 * @brief 更新四元数数据
 * @param DM_IMU 
 * @param Data 
 */
void DM_IMU_UpdateQuaternion(DM_IMU_t *DM_IMU, uint8_t* Data)
{
    int w = Data[1] << 6 | ((Data[2] & 0xF8) >> 2);
    int x = (Data[2] & 0x03) << 12 | (Data[3] << 4) | ((Data[4] & 0xF0) >> 4);
    int y = (Data[4] & 0x0F) << 10 | (Data[5] << 2) | (Data[6] & 0xC0) >> 6;
    int z = (Data[6] & 0x3F) << 8 | Data[7];

    DM_IMU->Q[0] = uint_to_float(w, Quaternion_MIN, Quaternion_MAX, 14);
    DM_IMU->Q[1] = uint_to_float(x, Quaternion_MIN, Quaternion_MAX, 14);
    DM_IMU->Q[2] = uint_to_float(y, Quaternion_MIN, Quaternion_MAX, 14);
    DM_IMU->Q[3] = uint_to_float(z, Quaternion_MIN, Quaternion_MAX, 14);
}

/**
 * @brief 更新数据
 * @param DM_IMU 
 * @param Data 
 */
void DM_IMU_UpdateData(DM_IMU_t *DM_IMU, uint8_t* Data)
{
    switch(Data[0])
    {
    case 1:
    DM_IMU_UpdateAccel(DM_IMU, Data);
    break;
    case 2:
    DM_IMU_UpdateGyro(DM_IMU, Data);
    break;
    case 3:
    DM_IMU_UpdateEuler(DM_IMU, Data);
    break;
    case 4:
    DM_IMU_UpdateQuaternion(DM_IMU, Data);
    break;
    }
}

/**
 * @brief   设置为主动模式
 * @param   Delay 
 * @details 需要手动输入主动输出频率。默认同时输出四种数据，需要进上位机关闭不需要的数据
 */
void DM_IMU_Change_to_Active(DM_IMU_t *DM_IMU, uint32_t Delay)
{
    DM_IMU_OutputCMD(DM_IMU, CHANGE_ACTIVE, CMD_WRITE, 1);
    DM_IMU_OutputCMD(DM_IMU, SET_DELAY, CMD_WRITE, Delay);
}

/**
 * @brief 设置为轮询模式
 */
void DM_IMU_Change_to_Request(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, CHANGE_ACTIVE, CMD_WRITE, 0);
}

/**
 * @brief 软重启
 */
void DM_IMU_ReBoot(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, REBOOT_IMU, CMD_WRITE, 0);
}

/***** 以下为轮询模式调用 主动模式不调用 *****/

/**
 * @brief 请求回传一次加速度数据
 */
void DM_IMU_Request_Accel(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, ACCEL_DATA, CMD_READ, 0);
}

/**
 * @brief 请求回传一次角速度数据
 */
void DM_IMU_Request_Gyro(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, GYRO_DATA, CMD_READ, 0);
}

/**
 * @brief 请求回传一次欧拉角数据
 */
void DM_IMU_Request_Euler(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, EULER_DATA, CMD_READ, 0);
}

/**
 * @brief 请求回传一次四元数数据
 */
void DM_IMU_Request_Quat(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, QUAT_DATA, CMD_READ, 0);
}


/***** 以下为部分初始化配置函数 非必要不建议调用 *****/


/**
 * @brief 修改波特率
 * @param Baud 
 */
void DM_IMU_SetBaud(DM_IMU_t *DM_IMU, DM_IMU_Baudrate_e Baud)
{
    DM_IMU_OutputCMD(DM_IMU, SET_BAUD, CMD_WRITE, (uint8_t)Baud);
}

/**
 * @brief 修改CAN ID (TX_ID)
 * @param CAN_ID 
 */
void DM_IMU_SetCANID(DM_IMU_t *DM_IMU, uint8_t CAN_ID)
{
    DM_IMU_OutputCMD(DM_IMU, SET_CAN_ID, CMD_WRITE, CAN_ID);
}

/**
 * @brief 修改MST ID (RX_ID)
 * @param MST_ID 
 */
void DM_IMU_SetMSTID(DM_IMU_t *DM_IMU, uint8_t MST_ID)
{
    DM_IMU_OutputCMD(DM_IMU, SET_MST_ID, CMD_WRITE, MST_ID);
}

/**
 * @brief 修改配置后调用 保存到Flash
 */
void DM_IMU_Save_Parameters(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, SAVE_PARAM, CMD_WRITE, 0);
}

/**
 * @brief 恢复出厂设置
 */
void DM_IMU_RestoreSet(DM_IMU_t *DM_IMU)
{
    DM_IMU_OutputCMD(DM_IMU, RESTORE_SETTING, CMD_WRITE, 0);
}