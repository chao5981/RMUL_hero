/**
 * @attention   采用UTF-8字符集编码
 * @brief       达妙4310电机接口
 * @authors     北工大PIP战队 樊郡捷
 * @version     v2.0
 * @date        2026-XX-XX
 * @details     MIT 模式浮点接口（位置 rad / 速度 rad/s / 力矩 N·m）。
 *              从 Uni_BalanceRobot 工程的 DM4310 驱动移植，用于新构型的大小 pitch。
 *              pitch 的 PID 在底盘板上计算，MIT 帧内 kp/kd 置 0，只下发力矩前馈。
 */

#include "header.h"

typedef struct
{
    DM4310_t *Parent;

    int RxID;
    int TxID;

    int isEnable;
    int ErrorFlag;
} DM4310_Special_t;

#define DM4310_LIST_MAX_LENGTH 4
int DM4310_ListCounter = 0;
DM4310_Special_t DM4310_List[DM4310_LIST_MAX_LENGTH] = {0};

/// @brief DM4310初始化
/// @param motor    电机结构体
/// @param RxID     DM4310反馈报文的CANID 对应上位机中的MasterID
/// @param TxID     DM4310控制报文的CANID 对应上位机中的CANID
/// @param kP       MIT内部位置刚度（本次外部PID控制时置0）
/// @param kD       MIT内部速度阻尼（本次外部PID控制时置0）
void DM4310_Init(DM4310_t *motor, int RxID, int TxID, float kP, float kD)
{
    motor->Type = MOTOR_TYPE_DM4310;
    motor->EncoderResolution = 65536;
    motor->GearRatio = 1 / 1.9894f / 2;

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

    if (DM4310_ListCounter < DM4310_LIST_MAX_LENGTH)
    {
        DM4310_List[DM4310_ListCounter].Parent = motor;
        DM4310_List[DM4310_ListCounter].RxID = RxID;
        DM4310_List[DM4310_ListCounter].TxID = TxID;
        motor->MIT_Data.kp = kP;
        motor->MIT_Data.kd = kD;
        motor->MIT_Data.TargetPos = 0;
        motor->MIT_Data.TargetVel = 0;
        motor->MIT_Data.TorqueFF = 0;
        motor->MIT_Data.RealPosRad = 0;
        motor->MIT_Data.RealVelRad = 0;
        DM4310_List[DM4310_ListCounter].isEnable = RESET;
        DM4310_List[DM4310_ListCounter].ErrorFlag = 0;

        motor->SpecialData = &DM4310_List[DM4310_ListCounter];
        DM4310_ListCounter++;
    }
}

/// @brief 按 CAN ID 查找 DM4310 并更新反馈
void DM4310_TryUpdate(int ID, uint8_t data[8])
{
    for (int i = 0; i < DM4310_LIST_MAX_LENGTH; i++)
    {
        if (DM4310_List[i].Parent != NULL && DM4310_List[i].RxID == ID)
        {
            DM4310_Update(DM4310_List[i].Parent, data);
            return;
        }
    }
}

void DM4310_Update(DM4310_t *motor, uint8_t data[8])
{
    DM4310_Special_t *DM4310_Special = motor->SpecialData;

    DM4310_Special->ErrorFlag = data[0] >> 4;

    uint16_t p_int = (data[1] << 8) | (data[2]);
    uint16_t v_int = (data[3] << 4) | (data[4] >> 4);
    // uint16_t t_int = ((data[4] & 0xF) << 8) | (data[5]);

    motor->MIT_Data.RealPosRad = uint_to_float(p_int, DM_P_MIN, DM_P_MAX, 16);
    motor->MIT_Data.RealVelRad = uint_to_float(v_int, DM_V_MIN, DM_V_MAX, 12);

    motor->Position.Real = p_int;
    motor->Temperature = data[6] > data[7] ? data[6] : data[7];
    motor->LastOnlineTick = HAL_GetTick();
}

/// @brief 发送 MIT 模式控制帧
void DM4310_MitOutput(DM4310_t *motor)
{
    DM4310_Special_t *DM4310_Special = motor->SpecialData;

    if (!DM4310_Special->isEnable)
    {
        DM4310_Enable(motor);
			
    }

    float p_des = motor->MIT_Data.TargetPos;
    float v_des = motor->MIT_Data.TargetVel;
    float kp = motor->MIT_Data.kp;
    float kd = motor->MIT_Data.kd;
    float t_ff = motor->MIT_Data.TorqueFF;

    uint16_t pos_int = float_to_uint(p_des, DM_P_MIN, DM_P_MAX, 16);
    uint16_t vel_int = float_to_uint(v_des, DM_V_MIN, DM_V_MAX, 12);
    uint16_t kp_int = float_to_uint(kp, 0.0f, 500.0f, 12);
    uint16_t kd_int = float_to_uint(kd, 0.0f, 5.0f, 12);
    uint16_t tor_int = float_to_uint(t_ff, DM_T_MIN, DM_T_MAX, 12);

    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[8] = {0};

    TxMessage.StdId = DM4310_Special->TxID;
    TxMessage.DLC = 8;

    Data[0] = (uint8_t)(pos_int >> 8);
    Data[1] = (uint8_t)pos_int;
    Data[2] = (uint8_t)(vel_int >> 4);
    Data[3] = (uint8_t)(((vel_int & 0xF) << 4) | ((kp_int >> 8) & 0x0F));
    Data[4] = (uint8_t)kp_int;
    Data[5] = (uint8_t)(kd_int >> 4);
    Data[6] = (uint8_t)(((kd_int & 0xF) << 4) | ((tor_int >> 8) & 0x0F));
    Data[7] = (uint8_t)tor_int;

    uint32_t TxFifoUsed;
    HAL_StatusTypeDef Can2_State=HAL_CAN_AddTxMessage(&hcan2, &TxMessage, Data, &TxFifoUsed);
		if(Can2_State==HAL_OK)
			DebugData.Value[1]++;
}

void DM4310_Enable(DM4310_t *motor)
{
    DM4310_Special_t *DM4310_Special = motor->SpecialData;

    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};

    TxMessage.StdId = DM4310_Special->TxID;
    TxMessage.DLC = 8;

    uint32_t TxFifoUsed;
    HAL_StatusTypeDef Can2_State= HAL_CAN_AddTxMessage(&hcan2, &TxMessage, Data, &TxFifoUsed);
		if(Can2_State == HAL_OK)
			DebugData.Value[0]++;

    DM4310_Special->isEnable = SET;
}

void DM4310_Disable(DM4310_t *motor)
{
    DM4310_Special_t *DM4310_Special = motor->SpecialData;

    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};

    TxMessage.StdId = DM4310_Special->TxID;
    TxMessage.DLC = 8;

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan2, &TxMessage, Data, &TxFifoUsed);

    DM4310_Special->isEnable = RESET;
}

void DM4310_SetZero(DM4310_t *motor)
{
    DM4310_Special_t *DM4310_Special = motor->SpecialData;

    CAN_TxHeaderTypeDef TxMessage = {0};
    uint8_t Data[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};

    TxMessage.StdId = DM4310_Special->TxID;
    TxMessage.DLC = 8;

    uint32_t TxFifoUsed;
    HAL_CAN_AddTxMessage(&hcan2, &TxMessage, Data, &TxFifoUsed);
}
