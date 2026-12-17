/**
 * @attention   采用UTF-8字符集编码
 * @author      北工大PIP战队 李岢锦
 * @brief       云台惯量参数辨识初始化
 * @version     0.1
 * @date        2026-10-11
 * @details     从云台任务中移出来单独开篇 防止任务文件过于臃肿
 */

#include "header.h"

#define GIMBAL_TASK_UPDATE_TICK 2

const Gimbal_InertiaCaliData_t *const Gimbal_FlashCaliData = (void *)GIMBAL_CALI_DATA_FLASH_ADDR;

// 辨识任务及辅助函数，具体实现放在任务函数之后
static void GimbalCalibrateTask(void const *argument);
void Gimbal_InertiaInit(void);
static void Gimbal_InertiaEstimatorInit(void);
static uint32_t Gimbal_CaliChecksum(const Gimbal_InertiaCaliData_t* Data);
static uint8_t Gimbal_CaliDataValid(const Gimbal_InertiaCaliData_t* Data);
static void Gimbal_ApplyPitchGravityCompensation(const float PitchTheta[SMC_RLS_MAX_PARAMS]);
static void Gimbal_ApplyInertiaData(const Gimbal_InertiaCaliData_t* Data);
static uint8_t Gimbal_WriteInertiaData(Gimbal_InertiaCaliData_t* Data);
static uint8_t Gimbal_CalibrationResultValid(void);
static void Gimbal_StartPitchCalibration(uint32_t NowTick);
static void Gimbal_StartPitchDynamicCalibration(uint32_t NowTick);
static void Gimbal_StartYawCalibration(uint32_t NowTick);
static uint8_t Gimbal_CalibrationUpdate(void);
static uint8_t Gimbal_PitchStaticCalibrationUpdate(uint32_t NowTick);
static uint8_t Gimbal_PitchDynamicCalibrationUpdate(uint32_t NowTick);
static uint8_t Gimbal_YawDynamicCalibrationUpdate(uint32_t NowTick);

/// @brief 自动辨识任务 等待IMU校准后依次执行Pitch静态、Pitch动态和Yaw动态辨识
static void GimbalCalibrateTask(void const *argument)
{
    uint32_t PreviousWakeTime = osKernelSysTick();

    // WAITING阶段保持零输出，IMU及电机就绪后才开始采样
    while (Gimbal.GimbalInertiaCaliMode != GIMBAL_InertiaCali_MODE_SAVING &&
           Gimbal.GimbalInertiaCaliMode != GIMBAL_InertiaCali_MODE_FAILED)
    {
        osDelayUntil(&PreviousWakeTime, GIMBAL_TASK_UPDATE_TICK);

        if (Gimbal_CalibrationUpdate())
        {
            Gimbal_YawPID_Calc();
            Gimbal_PitchPID_CalcWithConstrain();
            ChassisBoard_SendYawOutput(Gimbal.Yaw.Motor.Current.Set);
            DjiMotor_CanID_0x1FE_Output();
        }
        else
            Gimbal_Disable();
    }

    // 写Flash或退出任务前先停止输出，清除PID历史状态
    Gimbal_Disable();
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Pitch_SMC, 0);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Pitch_SMC, 0);
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Yaw_SMC, 0);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Yaw_SMC, 0);

    if (Gimbal.GimbalInertiaCaliMode == GIMBAL_InertiaCali_MODE_SAVING)
    {
        // 让板间通信任务先发送Yaw零电流，再执行Flash擦写
        osDelay(GIMBAL_TASK_UPDATE_TICK);
        Motor_OfflineDetect(&Gimbal.Pitch.Motor);
        Motor_OfflineDetect(&Gimbal.Yaw.Motor);

        if (Daemon.ErrorFlag != ERR_GIMBAL_INERTIACALI_INIT ||
            Gimbal.Pitch.Motor.isOffline || Gimbal.Yaw.Motor.isOffline ||
            !Gimbal_CalibrationResultValid() ||
            !Gimbal_WriteInertiaData(&Gimbal.InertiaCali.Result))
            Gimbal.GimbalInertiaCaliMode = GIMBAL_InertiaCali_MODE_FAILED;
        else
        {
            Gimbal_ApplyInertiaData(&Gimbal.InertiaCali.Result);
            Controller.View.Pitch = Inertial.Pitch;
            Controller.View.Yaw = Inertial.Yaw;
            Gimbal.Yaw.LastViewYaw = Inertial.Yaw;

            // 最后释放控制权，之后本任务不再修改目标角或电机输出
            Gimbal.GimbalInertiaCaliMode = GIMBAL_InertiaCali_MODE_NONE;
            CLEAR_BIT(Daemon.ErrorFlag, ERR_GIMBAL_INERTIACALI_INIT);
        }
    }

    // 失败时保留FAILED状态和错误标志，由普通云台任务持续发送零输出
    osThreadTerminate(osThreadGetId());
}

/// @brief 启动时读取辨识参数 时间戳变化或数据无效时创建自动辨识任务
void Gimbal_InertiaInit(void)
{
    Gimbal_InertiaEstimatorInit();

    if (Gimbal_CaliDataValid(Gimbal_FlashCaliData))
    {
        Gimbal_ApplyInertiaData(Gimbal_FlashCaliData);
        Gimbal.GimbalInertiaCaliMode = GIMBAL_InertiaCali_MODE_NONE;
        CLEAR_BIT(Daemon.ErrorFlag, ERR_GIMBAL_INERTIACALI_INIT);
        return;
    }

    // 先禁止普通控制，再创建任务，避免新任务启动时发生输出竞争
    memset(&Gimbal.InertiaCali, 0, sizeof(Gimbal.InertiaCali));
    Gimbal.GimbalInertiaCaliMode = GIMBAL_InertiaCali_MODE_WAITING;
    SET_BIT(Daemon.ErrorFlag, ERR_GIMBAL_INERTIACALI_INIT);
    Gimbal_Disable();

    // 与IMU校准使用相同任务优先级，执行顺序由IMU就绪条件保证
    osThreadDef(GimbalCalibrate, GimbalCalibrateTask, osPriorityAboveNormal, 0, 512);
    if (osThreadCreate(osThread(GimbalCalibrate), NULL) == NULL)
        Gimbal.GimbalInertiaCaliMode = GIMBAL_InertiaCali_MODE_FAILED;
}


/**
 * @brief 计算标定数据的CRC16-CCITT校验值。
 * @note 校验范围从 TimeStamp 开始，到 Checksum 字段之前结束。
 */
static uint32_t Gimbal_CaliChecksum(const Gimbal_InertiaCaliData_t *Data)
{
    uint16_t DataLength =
        sizeof(Gimbal_InertiaCaliData_t) -
        sizeof(Data->Checksum);

    return Calibration_GetChecksum(Data, DataLength);
}

/**
 * @brief 校验标定版本、完整性及参数物理范围。
 * @return 1 表示数据可加载，0 表示必须重新执行辨识。
 */
static uint8_t Gimbal_CaliDataValid(const Gimbal_InertiaCaliData_t *Data)
{
    float PitchGravityMagnitude; /* 两个重力系数绝对值之和，用于排除全零结果。 */

    /* 时间戳承担参数版本管理，Checksum 用于检测写入不完整或数据损坏。 */
    if (Data->TimeStamp != GIMBAL_CALI_TIMESTAMP ||
        Data->Checksum != Gimbal_CaliChecksum(Data))
        return 0U;

    /* 范围比较无法可靠拦截 NaN，因此先逐项检查所有参数是否有限。 */
    if (!Calibration_IsFiniteArray(
            Data->YawTheta, SMC_RLS_MAX_PARAMS) ||
        !Calibration_IsFiniteArray(
            Data->PitchTheta, SMC_RLS_MAX_PARAMS))
        return 0U;

    PitchGravityMagnitude =
        fabsf(Data->PitchTheta[1]) +
        fabsf(Data->PitchTheta[2]);

    /* 最后用模型的物理约束剔除发散或缺乏有效激励的辨识结果。 */
    return (uint8_t)(
        Data->YawTheta[0] > 0.0001f &&
        Data->YawTheta[0] < 2.0f &&
        Data->YawTheta[1] >= 0.0f &&
        Data->YawTheta[1] < 2.5f &&
        Data->YawTheta[2] >= 0.0f &&
        Data->YawTheta[2] < 2.5f &&
        Data->PitchTheta[0] > 0.0001f &&
        Data->PitchTheta[0] < 2.0f &&
        fabsf(Data->PitchTheta[1]) < 2.5f &&
        fabsf(Data->PitchTheta[2]) < 2.5f &&
        PitchGravityMagnitude > 0.01f);
}

/**
 * @brief 将有效辨识结果装载到 RLS，并更新 Pitch 重力前馈。
 * @note Pitch 模型为 tau=J*alpha+Gs*sin(theta)+Gc*cos(theta)，电流前馈
 *       需要用力矩系数将 Gs、Gc 从 N*m 换算为 GM6020 电流指令。
 */
static void Gimbal_ApplyInertiaData(
    const Gimbal_InertiaCaliData_t *Data)
{
    /* 将 Flash 参数同时恢复到 RLS 状态，保证估计值和控制侧取值一致。 */
    SMC_ResetRLS(&Gimbal.Yaw_SMC, Data->YawTheta);
    SMC_ResetRLS(&Gimbal.Pitch_SMC, Data->PitchTheta);

    Gimbal_ApplyPitchGravityCompensation(Data->PitchTheta);
}

/**
 * @brief 将辨识得到的 Pitch 重力参数转换为电流前馈系数。
 * @param PitchTheta 参数顺序为 [J, Gs, Gc]，力矩单位为 N*m。
 * @note 控制器使用 A*cos(theta)+B*sin(theta)+C，因此 A 对应 Gc，B 对应 Gs。
 */
static void Gimbal_ApplyPitchGravityCompensation(const float PitchTheta[SMC_RLS_MAX_PARAMS])
{
    Gimbal.Pitch.PitchCompensate[0] = PitchTheta[1] / GM6020_TORQUE_PER_COUNT;
    Gimbal.Pitch.PitchCompensate[1] = PitchTheta[2] / GM6020_TORQUE_PER_COUNT;
    Gimbal.Pitch.PitchCompensate[2] = 0.0f;
}

/**
 * @brief 初始化 Pitch/Yaw 三参数 RLS 的边界、遗忘因子和协方差。
 * @note 初始化后先冻结全部回归项，由各标定阶段按需开启。
 */
static void Gimbal_InertiaEstimatorInit(void)
{
    SMC_Params_t InertiaParam = {0}; /* 两轴共用的 RLS 配置模板。 */
    InertiaParam.dt = GIMBAL_TASK_UPDATE_TICK / 1000.0f;

    /* theta[0] 为等效转动惯量 J；P0 表示初始参数不确定度。 */
    InertiaParam.mass_min = 0.0001f;
    InertiaParam.mass_max = 2.0f;
    InertiaParam.rls_forgetting = 1.0f;
    InertiaParam.rls_P0 = 100.0f;
    InertiaParam.theta_min[0] = 0.0001f;
    InertiaParam.theta_max[0] = 2.0f;
    /* Pitch 的 Gs、Gc 允许为负，以兼容安装零位和力矩方向。 */
    InertiaParam.theta_min[1] = -2.5f;
    InertiaParam.theta_max[1] = 2.5f;
    InertiaParam.theta_min[2] = -2.5f;
    InertiaParam.theta_max[2] = 2.5f;
    SMC_Init(&Gimbal.Pitch_SMC, AXIS_PITCH, &InertiaParam);
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Pitch_SMC, 0);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Pitch_SMC, 0);

    /* 复用配置模板初始化 Yaw；B、Fc 按耗散项约束为非负。 */
    InertiaParam.theta_min[1] = 0.0f;
    InertiaParam.theta_min[2] = 0.0f;
    SMC_Init(&Gimbal.Yaw_SMC, AXIS_YAW, &InertiaParam);
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Yaw_SMC, 0);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Yaw_SMC, 0);
}

/**
 * @brief 擦除标定扇区、写入辨识结果并从 Flash 回读校验。
 * @return 1 表示写入及回读校验成功，0 表示写入失败或内容无效。
 * @note TimeStamp 最后写入；若写入中途掉电，Flash 中不会出现带有效版本标记
 *       的半包数据。
 */
static uint8_t Gimbal_WriteInertiaData(
    Gimbal_InertiaCaliData_t *Data)
{
    FLASH_EraseInitTypeDef FlashEraseInit = {0}; /* HAL 扇区擦除配置。 */
    HAL_StatusTypeDef Status; /* 贯穿解锁、擦除和逐字写入的执行状态。 */
    uint32_t SectorError = 0U; /* HAL 返回的擦除失败扇区编号。 */
    uint32_t Offset; /* 当前待写字相对标定区首地址的字节偏移。 */
    uint32_t RawWord; /* 从结构体取出的 32 位 Flash 编程单元。 */
    const uint8_t *Bytes = (const uint8_t *)Data; /* 结构体的字节视图。 */

    /* 写入前生成同一版本下的完整数据及其校验值。 */
    Data->TimeStamp = GIMBAL_CALI_TIMESTAMP;
    Data->Checksum = Gimbal_CaliChecksum(Data);

    Status = HAL_FLASH_Unlock();
    if (Status != HAL_OK)
        return 0U;

    /* 标定区固定占用 Bank 1 的 Sector 10，写入前整扇区擦除。 */
    FlashEraseInit.Banks = FLASH_BANK_1;
    FlashEraseInit.Sector = FLASH_SECTOR_10;
    FlashEraseInit.TypeErase = FLASH_TYPEERASE_SECTORS;
    FlashEraseInit.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    FlashEraseInit.NbSectors = 1;

    Status = HAL_FLASHEx_Erase(&FlashEraseInit, &SectorError);
    FLASH_WaitForLastOperation(3000);
    if (Status == HAL_OK)
    {
        /* 先写参数及校验值，最后再提交作为有效标志的 TimeStamp。 */
        for (Offset = sizeof(uint32_t);
             Offset < sizeof(Gimbal_InertiaCaliData_t);
             Offset += sizeof(uint32_t))
        {
            memcpy(&RawWord, &Bytes[Offset], sizeof(RawWord));
            Status = HAL_FLASH_Program(
                FLASH_TYPEPROGRAM_WORD,
                GIMBAL_CALI_DATA_FLASH_ADDR + Offset,
                RawWord);
            if (Status != HAL_OK)
                break;
        }
    }

    // 参数和校验值全部写入后，最后写时间戳作为完成标志
    if (Status == HAL_OK)
    {
        memcpy(&RawWord, Bytes, sizeof(RawWord));
        Status = HAL_FLASH_Program(
            FLASH_TYPEPROGRAM_WORD,
            GIMBAL_CALI_DATA_FLASH_ADDR,
            RawWord);
    }

    FLASH_WaitForLastOperation(3000);
    HAL_FLASH_Lock();

    FLASH_WaitForLastOperation(3000);
    /* 直接校验映射到 Flash 的内容，同时覆盖写成功但数据异常的情况。 */
    return (uint8_t)((Status == HAL_OK) &&
                     Gimbal_CaliDataValid(Gimbal_FlashCaliData));
}

/**
 * @brief 开始 Pitch 静态辨识。
 * @note 静态阶段冻结惯量项，仅估计重力项 [Gs, Gc]。
 */
static void Gimbal_StartPitchCalibration(uint32_t NowTick)
{
    static const float PitchThetaInitial[SMC_RLS_MAX_PARAMS] =
        {0.0f, 0.0f, 0.0f}; /* [J, Gs, Gc]，静态阶段只更新后两项。 */

    /* 清除旧估计并切换回归量，使静态力矩仅由重力模型解释。 */
    SMC_ResetRLS(&Gimbal.Pitch_SMC, PitchThetaInitial);
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Pitch_SMC, 0U);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Pitch_SMC, 1U);
    Gimbal.InertiaCali.PitchSampleCount = 0U;
    Gimbal.InertiaCali.PitchDynamicSampleCount = 0U;
    Gimbal.InertiaCali.StageStartTick = NowTick;
    Gimbal.InertiaCali.YawCenter = Inertial.Yaw; /* Pitch 测量期间锁定 Yaw。 */
    Gimbal.GimbalInertiaCaliMode =
        GIMBAL_InertiaCali_MODE_PITCH_STATIC;
}

/**
 * @brief 在静态重力辨识结果基础上开始 Pitch 动态惯量辨识。
 * @note 保留 [Gs, Gc] 估计及其协方差，并开放 J 回归量共同更新。
 */
static void Gimbal_StartPitchDynamicCalibration(uint32_t NowTick)
{
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Pitch_SMC, 1U);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Pitch_SMC, 1U);
    Gimbal.InertiaCali.PitchDynamicSampleCount = 0U;
    Gimbal.InertiaCali.StageStartTick = NowTick;
    Gimbal.GimbalInertiaCaliMode =
        GIMBAL_InertiaCali_MODE_PITCH_DYNAMIC;
}

/**
 * @brief 保存 Pitch 静态及动态结果之后，开始 Yaw 三参数动态辨识。
 * @note Yaw 参数顺序为 [J, B, Fc]，分别对应惯量、黏性摩擦和库仑摩擦。
 */
static void Gimbal_StartYawCalibration(uint32_t NowTick)
{
    static const float YawThetaInitial[SMC_RLS_MAX_PARAMS] =
        {0.00115f, 0.03f, 0.01f}; /* [J, B, Fc] 的 RLS 初始估计。 */

    /* Pitch 参数已完成采集，关闭其回归量后再启用 Yaw 全三维辨识。 */
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Pitch_SMC, 0U);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Pitch_SMC, 0U);
    SMC_ResetRLS(&Gimbal.Yaw_SMC, YawThetaInitial);
    SMC_SetGravityIdentificationEnabled(&Gimbal.Yaw_SMC, 0U);
    SMC_SetInertiaIdentificationEnabled(&Gimbal.Yaw_SMC, 1U);
    Gimbal.InertiaCali.YawSampleCount = 0U;
    Gimbal.InertiaCali.StageStartTick = NowTick;
    Gimbal.InertiaCali.YawCenter = Inertial.Yaw; /* 正弦轨迹的直流中心角。 */
    Gimbal.GimbalInertiaCaliMode =
        GIMBAL_InertiaCali_MODE_YAW_DYNAMIC;
}

/**
 * @brief 在写 Flash 前检查有效样本数和最终参数范围。
 * @return 1 表示结果具备持久化条件，0 表示本次辨识失败。
 */
static uint8_t Gimbal_CalibrationResultValid(void)
{
    /* 样本数是进入参数范围检查前的最低数据量保障。 */
    if (Gimbal.InertiaCali.PitchSampleCount <
            PITCH_CALI_MIN_SAMPLES ||
        Gimbal.InertiaCali.PitchDynamicSampleCount <
            PITCH_DYNAMIC_MIN_SAMPLES ||
        Gimbal.InertiaCali.YawSampleCount <
            YAW_CALI_MIN_SAMPLES)
        return 0U;

    /* 复用启动加载时的完整校验规则，保证 RAM 结果与 Flash 数据标准一致。 */
    Gimbal.InertiaCali.Result.TimeStamp =
        GIMBAL_CALI_TIMESTAMP;
    Gimbal.InertiaCali.Result.Checksum =
        Gimbal_CaliChecksum(&Gimbal.InertiaCali.Result);
    return Gimbal_CaliDataValid(
        &Gimbal.InertiaCali.Result);
}

/** @brief 判断云台是否处于等待、测量、保存或失败锁存状态。 */
uint8_t Gimbal_IsInertiaCalibrationActive(void)
{
    return (uint8_t)(
        Gimbal.GimbalInertiaCaliMode !=
        GIMBAL_InertiaCali_MODE_NONE);
}

/// @brief 检查辨识条件并推进当前阶段
/// @return 1表示本周期执行PID输出 0表示保持零输出
static uint8_t Gimbal_CalibrationUpdate(void)
{
    uint32_t NowTick = HAL_GetTick(); // 本周期统一时基，单位ms
    uint32_t OtherErrors = Daemon.ErrorFlag & ~ERR_GIMBAL_INERTIACALI_INIT;

    Motor_OfflineDetect(&Gimbal.Pitch.Motor);
    Motor_OfflineDetect(&Gimbal.Yaw.Motor);

    if (Gimbal.GimbalInertiaCaliMode == GIMBAL_InertiaCali_MODE_WAITING)
    {
        Controller.View.Pitch = Inertial.Pitch;
        Controller.View.Yaw = Inertial.Yaw;

        // IMU尚未初始化或仍在校准时禁止运动；连续就绪1秒后开始辨识
        if (Inertial.IMU == NULL || OtherErrors ||
            Gimbal.Pitch.Motor.isOffline || Gimbal.Yaw.Motor.isOffline)
        {
            Gimbal.InertiaCali.ReadyStartTick = 0;
            return 0;
        }

        if (Gimbal.InertiaCali.ReadyStartTick == 0)
            Gimbal.InertiaCali.ReadyStartTick = NowTick;
        else if (NowTick - Gimbal.InertiaCali.ReadyStartTick >= GIMBAL_CALI_READY_HOLD_MS)
            Gimbal_StartPitchCalibration(NowTick);

        return 0;
    }

    // 测量中IMU重新进入校准、出现其他故障或电机掉线时终止本次辨识
    if (Inertial.IMU == NULL || OtherErrors ||
        Gimbal.Pitch.Motor.isOffline || Gimbal.Yaw.Motor.isOffline)
    {
        Gimbal.GimbalInertiaCaliMode = GIMBAL_InertiaCali_MODE_FAILED;
        return 0;
    }

    switch (Gimbal.GimbalInertiaCaliMode)
    {
    case GIMBAL_InertiaCali_MODE_PITCH_STATIC:
        return Gimbal_PitchStaticCalibrationUpdate(NowTick);
    case GIMBAL_InertiaCali_MODE_PITCH_DYNAMIC:
        return Gimbal_PitchDynamicCalibrationUpdate(NowTick);
    case GIMBAL_InertiaCali_MODE_YAW_DYNAMIC:
        return Gimbal_YawDynamicCalibrationUpdate(NowTick);
    default:
        Gimbal.GimbalInertiaCaliMode = GIMBAL_InertiaCali_MODE_FAILED;
        return 0;
    }
}

/// @brief Pitch静态辨识 在各角度稳定后估计重力参数Gs和Gc
static uint8_t Gimbal_PitchStaticCalibrationUpdate(uint32_t NowTick)
{
    uint32_t RunningDuration; // 静态测量已经运行的时间，单位ms
    uint32_t AngleCount = sizeof(PitchStaticAngles) / sizeof(PitchStaticAngles[0]); /* 静态测量点总数。 */
    uint32_t AngleIndex;   /* 当前静态目标角在轨迹数组中的下标。 */
    uint32_t AngleRunningDuration; /* 当前目标角已保持的时间，单位 ms。 */

    /* 用阶段总时间直接映射测量点，避免循环调度抖动累积轨迹误差。 */
    RunningDuration = NowTick - Gimbal.InertiaCali.StageStartTick;
    AngleIndex = RunningDuration / PITCH_CALI_HOLD_MS;
    if (AngleIndex >= AngleCount)
    {
        if (Gimbal.InertiaCali.PitchSampleCount <
            PITCH_CALI_MIN_SAMPLES)
        {
            Gimbal.GimbalInertiaCaliMode =
                GIMBAL_InertiaCali_MODE_FAILED;
            return 0U;
        }

        /* 保存重力参数初值，随后开放惯量项进入 Pitch 动态阶段。 */
        SMC_GetEstimatedParams(&Gimbal.Pitch_SMC, Gimbal.InertiaCali.Result.PitchTheta);
        Gimbal_ApplyPitchGravityCompensation(
            Gimbal.InertiaCali.Result.PitchTheta);
        Gimbal_StartPitchDynamicCalibration(NowTick);
        Controller.View.Pitch = 0.0f;
        Controller.View.Yaw = Gimbal.InertiaCali.YawCenter;
        return 1U;
    }

    AngleRunningDuration = RunningDuration % PITCH_CALI_HOLD_MS;
    Controller.View.Pitch = PitchStaticAngles[AngleIndex];
    Controller.View.Yaw = Gimbal.InertiaCali.YawCenter;

    /* 跳过换点后的过渡段；只收集位置已跟踪且角速度足够小的静态样本。 */
    if (AngleRunningDuration >= PITCH_CALI_SETTLE_MS &&
        fabsf(AngleDiffF(
            Controller.View.Pitch, Inertial.Pitch,
            360.0f)) <= 2.0f &&
        fabsf(Inertial.Gyro[AX]) <= 0.15f)
    {
        /* 输入统一采用 SI 单位：rad、rad/s、rad/s^2、N*m。 */
        SMC_Identify(
            &Gimbal.Pitch_SMC,
            DEG2RAD(Inertial.Pitch),
            Inertial.Gyro[AX],
            Inertial.dGyroLPF[AX].Output,
            Gimbal.Pitch.Motor.Torque.Real);
        Gimbal.InertiaCali.PitchSampleCount++;
    }
    return 1U;
}

/// @brief Pitch动态辨识 沿用静态结果，通过多频激励估计J、Gs和Gc
static uint8_t Gimbal_PitchDynamicCalibrationUpdate(uint32_t NowTick)
{
    uint32_t RunningDuration; // 含回零等待的阶段时间，单位ms
    uint32_t SegmentIndex; // 当前频率和幅值的数组下标
    uint32_t SegmentRunningDuration; // 当前正弦段已经运行的时间，单位ms
    uint32_t ExcitationRunningDuration; // 扣除回零等待后的激励时间，单位ms
    uint32_t FrequencyCount =
        sizeof(PitchDynamicFrequenciesHz) /
        sizeof(PitchDynamicFrequenciesHz[0]);
    float FrequencyHz; // 当前段的激励频率，单位Hz
    float AmplitudeDeg; // 当前段的激励幅值，单位deg
    float Phase; // 当前正弦相位，单位rad

    RunningDuration = NowTick - Gimbal.InertiaCali.StageStartTick;
    Controller.View.Yaw = Gimbal.InertiaCali.YawCenter;

    /* 先回到零位并稳定，再开始连续激励，避免静态末端换点污染样本。 */
    if (RunningDuration < PITCH_DYNAMIC_SETTLE_MS)
    {
        Controller.View.Pitch = 0.0f;
        return 1U;
    }

    ExcitationRunningDuration =
        RunningDuration - PITCH_DYNAMIC_SETTLE_MS;
    if (ExcitationRunningDuration >= PITCH_DYNAMIC_TOTAL_MS)
    {
        SMC_SetInertiaIdentificationEnabled(
            &Gimbal.Pitch_SMC, 0U);
        SMC_SetGravityIdentificationEnabled(
            &Gimbal.Pitch_SMC, 0U);
        SMC_GetEstimatedParams(
            &Gimbal.Pitch_SMC,
            Gimbal.InertiaCali.Result.PitchTheta);
        Gimbal_ApplyPitchGravityCompensation(
            Gimbal.InertiaCali.Result.PitchTheta);
        Gimbal_StartYawCalibration(NowTick);
        Controller.View.Pitch = 0.0f;
        return 1U;
    }

    SegmentIndex =
        (ExcitationRunningDuration /
         PITCH_DYNAMIC_SEGMENT_MS) % FrequencyCount;
    SegmentRunningDuration =
        ExcitationRunningDuration % PITCH_DYNAMIC_SEGMENT_MS;
    FrequencyHz = PitchDynamicFrequenciesHz[SegmentIndex];
    AmplitudeDeg = PitchDynamicAmplitudesDeg[SegmentIndex];
    Phase = 2.0f * PI * FrequencyHz *
            ((float)SegmentRunningDuration / 1000.0f);

    Controller.View.Pitch =
        PITCH_DYNAMIC_CENTER_DEG + AmplitudeDeg * sinf(Phase);

    /* 仅保留具有惯量激励且执行器未饱和的样本。 */
    if (fabsf(Inertial.dGyroLPF[AX].Output) >=
            PITCH_DYNAMIC_MIN_ACCEL &&
        abs(Gimbal.Pitch.Motor.Current.Real) <
            PITCH_DYNAMIC_CURRENT_LIMIT)
    {
        SMC_Identify(
            &Gimbal.Pitch_SMC,
            DEG2RAD(Inertial.Pitch),
            Inertial.Gyro[AX],
            Inertial.dGyroLPF[AX].Output,
            Gimbal.Pitch.Motor.Torque.Real);
        Gimbal.InertiaCali.PitchDynamicSampleCount++;
    }
    return 1U;
}

/// @brief Yaw动态辨识 通过多频激励估计J、B和Fc
static uint8_t Gimbal_YawDynamicCalibrationUpdate(uint32_t NowTick)
{
    uint32_t RunningDuration; // Yaw动态测量时间，单位ms
    uint32_t SegmentIndex;   /* 当前频率/幅值组合的数组下标。 */
    uint32_t SegmentRunningDuration; /* 当前正弦段内的时间，单位 ms。 */
    uint32_t FrequencyCount =
        sizeof(YawDynamicFrequenciesHz) /
        sizeof(YawDynamicFrequenciesHz[0]); /* 可选激励频率数量。 */
    float FrequencyHz; /* 当前段正弦激励频率，单位 Hz。 */
    float AmplitudeDeg; /* 当前段相对中心角的峰值幅度，单位 deg。 */
    float Phase;        /* 当前段正弦相位，单位 rad。 */

    RunningDuration = NowTick - Gimbal.InertiaCali.StageStartTick;
    if (RunningDuration >= YAW_CALI_TOTAL_MS)
    {
        /* 总时长到达后冻结更新，提取最终参数并转入持久化阶段。 */
        SMC_SetInertiaIdentificationEnabled(
            &Gimbal.Yaw_SMC, 0U);
        SMC_GetEstimatedParams(
            &Gimbal.Yaw_SMC,
            Gimbal.InertiaCali.Result.YawTheta);
        Gimbal.GimbalInertiaCaliMode =
            GIMBAL_InertiaCali_MODE_SAVING;
        return 0U;
    }

    /* 分段循环正弦激励，依次覆盖多组频率以增强三维回归量的可观测性。 */
    SegmentIndex =
        (RunningDuration / YAW_CALI_SEGMENT_MS) % FrequencyCount;
    SegmentRunningDuration = RunningDuration % YAW_CALI_SEGMENT_MS;
    FrequencyHz = YawDynamicFrequenciesHz[SegmentIndex];
    AmplitudeDeg = YawDynamicAmplitudesDeg[SegmentIndex];
    /* 每个分段从零相位重新起振：phase=2*pi*f*t。 */
    Phase = 2.0f * PI * FrequencyHz *
            ((float)SegmentRunningDuration / 1000.0f);

    Controller.View.Pitch = 0.0f;
    Controller.View.Yaw =
        Gimbal.InertiaCali.YawCenter +
        AmplitudeDeg * sinf(Phase);

    /* 低速时摩擦项不可辨，高电流时执行器可能饱和，二者均不纳入 RLS。 */
    if (fabsf(Inertial.Gyro[AZ]) >=
            YAW_CALI_MIN_SPEED &&
        abs(Gimbal.Yaw.Motor.Current.Real) <
            YAW_CALI_CURRENT_LIMIT)
    {
        /* Yaw 模型输入同样使用 SI 单位，位置仅用于统一辨识接口。 */
        SMC_Identify(
            &Gimbal.Yaw_SMC,
            DEG2RAD(Inertial.Yaw),
            Inertial.Gyro[AZ],
            Inertial.dGyroLPF[AZ].Output,
            Gimbal.Yaw.Motor.Torque.Real);
        Gimbal.InertiaCali.YawSampleCount++;
    }
    return 1U;
}

