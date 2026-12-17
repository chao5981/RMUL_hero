#ifndef _GIMBAL_INERTIALINIT_H_
#define _GIMBAL_INERTIALINIT_H_

#include "stdint.h"

#define SMC_RLS_MAX_PARAMS 3U
#define GIMBAL_CALI_READY_HOLD_MS 1000U

/* Pitch 静态辨识：每个角度先等待稳定，再在该角度保持并采样。 */
#define PITCH_CALI_SETTLE_MS 1000U
#define PITCH_CALI_HOLD_MS 4000U
#define PITCH_CALI_MIN_SAMPLES 1000U

/* Pitch 动态辨识：静态重力参数作为初值，通过多频正弦轨迹辨识惯量 J。 */
#define PITCH_DYNAMIC_SETTLE_MS 1000U
#define PITCH_DYNAMIC_SEGMENT_MS 8000U
#define PITCH_DYNAMIC_TOTAL_MS 24000U
#define PITCH_DYNAMIC_MIN_SAMPLES 5000U
#define PITCH_DYNAMIC_CURRENT_LIMIT 14900
#define PITCH_DYNAMIC_MIN_ACCEL 0.10f

/* Yaw 动态辨识：按固定时长切换激励频率，并限制总测试时间和有效样本条件。 */
#define YAW_CALI_SEGMENT_MS 12000U
#define YAW_CALI_TOTAL_MS 240000U
#define YAW_CALI_MIN_SAMPLES 5000U
#define YAW_CALI_CURRENT_LIMIT 14900
#define YAW_CALI_MIN_SPEED 0.05f

/* Pitch 动态测试的频率与幅值；轨迹范围为 -20° 到 +30°。 */
#define PITCH_DYNAMIC_CENTER_DEG 5.0f

/** @brief 云台参数辨识状态机；FAILED 会保持锁存，禁止进入正常控制。 */
typedef enum
{
    GIMBAL_InertiaCali_MODE_NONE           = 0,
    GIMBAL_InertiaCali_MODE_WAITING        = 1,
    GIMBAL_InertiaCali_MODE_PITCH_STATIC   = 2,
    GIMBAL_InertiaCali_MODE_PITCH_DYNAMIC  = 3,
    GIMBAL_InertiaCali_MODE_YAW_DYNAMIC    = 4,
    GIMBAL_InertiaCali_MODE_SAVING         = 5,
    GIMBAL_InertiaCali_MODE_FAILED         = 6
} GimbalInertiaCaliMode_t;

typedef struct
{
    uint32_t TimeStamp;  /**< 标定版本标记；修改宏可强制重新辨识。 */
    float YawTheta[3];   /**< Yaw 三维参数：[J, B, Fc]。 */
    float PitchTheta[3]; /**< Pitch 三维参数：[J, Gs, Gc]。 */
    uint32_t Checksum;   /**< 覆盖本字段之前所有字节的校验值。 */
} Gimbal_InertiaCaliData_t;


static const float PitchDynamicFrequenciesHz[] =
{
    0.50f, 0.75f, 1.00f
};

static const float PitchDynamicAmplitudesDeg[] =
{
    25.0f, 25.0f, 25.0f
};

/* Yaw 各动态测试段使用的正弦频率与幅值；两数组下标一一对应。 */
static const float YawDynamicFrequenciesHz[] =
{
    0.50f, 0.75f, 1.00f, 1.25f
};

static const float YawDynamicAmplitudesDeg[] =
{
    30.0f, 30.0f, 30.0f, 30.0f
};

/* Pitch 静态辨识依次停留的目标角度，单位 deg。 */
static const float PitchStaticAngles[] =
{
    -20.0f, -10.0f, 0.0f, 10.0f, 20.0f, 30.0f,
    20.0f, 10.0f, 0.0f, -10.0f, -20.0f
};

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
uint8_t Gimbal_IsInertiaCalibrationActive(void);

#endif // !_GIMBAL_INERTIALINIT_H_
