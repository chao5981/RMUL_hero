/**
 * @attention   采用UTF-8字符集编码
 * @brief       大疆电机接口
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.0
 * @date        2024-10-14
 * @details     M3508 M2006 GM6020等电机的通用维护函数
 *              采用注册机制维护了一个索引表 进而统一了不同电机
 *              注意GM6020现采用电流环控制 如未刷固件需刷新固件并在上位机中手动打开电流环控制开关
 */

#include "header.h"

// 大疆电机的列表 对应三个CANID 用于统一发送 在各电机子类的初始化函数中被注册进入列表
// 修改电调ID后只需修改电机初始化时的ID 理论上无需维护本文件
DjiMotor_t *DjiMotor_CanID_0x1FF_List[4] = { NULL };
DjiMotor_t *DjiMotor_CanID_0x200_List[4] = { NULL };
DjiMotor_t *DjiMotor_CanID_0x2FF_List[3] = { NULL };
DjiMotor_t* DjiMotor_CanID_0x1FE_List[4] = { NULL };
DjiMotor_t* DjiMotor_CanID_0x2FE_List[3] = { NULL };

void M3508_Init(M3508_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M3508;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 3591.f / 187.f;
    motor->TorqueConstant = 0.3;

    motor->RealCurrentRange = 20.0f;
    motor->CommandCurrentRange = 16384.f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void M3508P100_Init(M3508_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M3508;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 99.53f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void M3508P14_Init(M3508_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M3508;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 14;
    motor->TorqueConstant = 0.3f / (3591.f / 187.f) * 14.0f;

    motor->RealCurrentRange = 20.0f;
    motor->CommandCurrentRange = 16384.f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void M2006_Init(M2006_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_M2006;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 36.f;
    motor->TorqueConstant = 0.18;

    motor->RealCurrentRange = 10.0f;
    motor->CommandCurrentRange = 10000.f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;

    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x200_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 8)
        DjiMotor_CanID_0x1FF_List[ID - 5] = motor;
}

void GM6020_Init(GM6020_t *motor, int ID)
{
    motor->Type = MOTOR_TYPE_GM6020;
    motor->EncoderResolution = 8192;
    motor->GearRatio = 1;
    motor->TorqueConstant = 0.0f;

    motor->RealCurrentRange = 0.f;
    motor->CommandCurrentRange = 0.f;

    motor->Current.Set = 0;
    motor->Current.Real = 0;
    motor->Speed.Set = 0;
    motor->Speed.Real = 0;
    motor->Position.Set = 0;
    motor->Position.Real = 0;
    motor->Position.PrevReal = 0;
    motor->Position.Unwraped = 0;
    motor->Position.UnwrapedAfterGear.Set = 0;
    motor->Position.UnwrapedAfterGear.Real = 0;
    motor->Temperature = 0;
    motor->Torque.Percount = GM6020_TORQUE_PER_COUNT;
    motor->LastOnlineTick = 0;

    if (ID >= 1 && ID <= 4)
        DjiMotor_CanID_0x1FE_List[ID - 1] = motor;
    else if (ID >= 5 && ID <= 7)
        DjiMotor_CanID_0x2FE_List[ID - 5] = motor;
}

/// @brief 将DJI电机的电调电流值转换为实际电流值
/// @param range
/// @param raw
/// @return real current
float DjiMotor_Current_Command2Real(DjiMotor_t *motor, int32_t raw)
{
    if (motor->Type == MOTOR_TYPE_GM6020)
        return 0;
    float command_range = motor->CommandCurrentRange;
    float Real_range = motor->RealCurrentRange;
    return Int32ToFloat(raw, command_range, Real_range);
}

/// @brief 将实际电流值转换为DJI电机的电调电流值
/// @param command_range
/// @param Real_range
/// @param real
/// @return int32_t
int32_t DjiMotor_Current_Real2Command(DjiMotor_t *motor, float real)
{
    if (motor->Type == MOTOR_TYPE_GM6020)
        return 0;
    float command_range = motor->CommandCurrentRange;
    float Real_range = motor->RealCurrentRange;
    return Float2Int32(real, Real_range, command_range);
}

/// @brief 电机功率估计
/// @param motor  电机指针
/// @param t  电机输出轴力矩，单位:N·m
/// @param Omega  角速度，单位:rad/s
/// @return void
float DjiMotor_PowerEstimate(Motor_t *motor, float param0, float param1, float param2)
{
    float PowerEstiValue;
    float T = DjiMotor_Current_Command2Real(motor, motor->Current.Set) * motor->TorqueConstant; // 计算电机输出轴力矩
    float Omega = RPM2RadsAfterGear(motor->Speed.Real, motor);
    PowerEstiValue = T * Omega + param0 * fabsf(Omega) + param1 * T * T + param2; // 功率估计公式
    return PowerEstiValue;
}

/// @brief DJI电机功率控制
/// @param motor
/// @param PowerTarget 目标功率
void DjiMotor_PowerControl_Calc(Motor_t *motor, float PowerTarget, float param0, float param1, float param2)
{
    float A = param1;
    float B = RPM2RadsAfterGear(motor->Speed.Real, motor);
    float C = param0 * fabsf(B) + param2 - PowerTarget;

    float Discriminant = B * B - 4 * A * C;
    if (Discriminant <= 0)
        motor->Current.Set = DjiMotor_Current_Real2Command(motor, -B / 2.f / A / motor->TorqueConstant);
    else
    {
        if (motor->Current.Set < 0)
            motor->Current.Set = DjiMotor_Current_Real2Command(motor, (-B - sqrtf(Discriminant)) / A / 2.f / motor->TorqueConstant);
        else
            motor->Current.Set = DjiMotor_Current_Real2Command(motor, (-B + sqrtf(Discriminant)) / A / 2.f / motor->TorqueConstant);
    }
    return;
}

/// @brief 更新电机数据
/// @param motor
/// @param data
/// @return void
void DjiMotor_Update(DjiMotor_t *motor, uint8_t data[8])
{
    motor->Position.Real = (int16_t)((data[0] << 8) | data[1]);
    motor->Speed.Real = (int16_t)((data[2] << 8) | data[3]);
    motor->Current.Real = (int16_t)((data[4] << 8) | data[5]);
    if (motor->Type != MOTOR_TYPE_M2006)
        motor->Temperature = data[6];
    motor->Torque.Real = motor->Current.Real * motor->Torque.Percount;
    motor->LastOnlineTick = HAL_GetTick();
}

void DjiMotor_OfflineDetect(DjiMotor_t *motor)
{
    uint32_t Timelag = 0;

    Timelag = HAL_GetTick() - motor->LastOnlineTick;
    if (Timelag > 2000)
    {
        motor->isOffline = SET;
    }
    else
    {
        motor->isOffline = RESET;
    }
}

void DjiMotor_CanID_0x1FF_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[8] = {0};

    TxMessage.StdId = 0x1FF;
    TxMessage.DLC = 8;

    for (int i = 0; i < 4; i++)
    {
        if (DjiMotor_CanID_0x1FF_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x1FF_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x1FF_List[i]->Current.Set);
        }
    }
    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void DjiMotor_CanID_0x200_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[8] = {0};

    TxMessage.StdId = 0x200;
    TxMessage.DLC = 8;

    for (int i = 0; i < 4; i++)
    {
        if (DjiMotor_CanID_0x200_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x200_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x200_List[i]->Current.Set);
        }
    }

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void DjiMotor_CanID_0x2FF_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[8] = {0};

    TxMessage.StdId = 0x2FF;
    TxMessage.DLC = 8;

    for (int i = 0; i < 3; i++)
    {
        if (DjiMotor_CanID_0x2FF_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x2FF_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x2FF_List[i]->Current.Set);
        }
    }

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void DjiMotor_CanID_0x1FE_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = { 0 };
    uint8_t Data[8] = { 0 };

    TxMessage.StdId = 0x1FE;
    TxMessage.DLC = 8;

    for (int i = 0; i < 4; i++)
    {
        if (DjiMotor_CanID_0x1FE_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x1FE_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x1FE_List[i]->Current.Set);
        }
    }
    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

void DjiMotor_CanID_0x2FE_Output(void)
{
    CAN_TxHeaderTypeDef TxMessage = { 0 };
    uint8_t Data[8] = { 0 };

    TxMessage.StdId = 0x2FE;
    TxMessage.DLC = 8;

    for (int i = 0; i < 3; i++)
    {
        if (DjiMotor_CanID_0x2FE_List[i] != NULL)
        {
            Data[i * 2] = (uint8_t)(DjiMotor_CanID_0x2FE_List[i]->Current.Set >> 8);
            Data[i * 2 + 1] = (uint8_t)(DjiMotor_CanID_0x2FE_List[i]->Current.Set);
        }
    }

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan1, &TxMessage, Data, &TxFifoUsed);
}

