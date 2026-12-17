#ifndef _GIMBAL_TASK_H_
#define _GIMBAL_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"
#include "UniversalFilter.h"

#include "DjiMotor.h"
#include "UniversalPID.h"

#define PITCH_LIMIT_MARGIN_DEG      2.f   // 相对原编码器边界的预留角度
#define PITCH_LIMIT_BRAKE_ACCEL     2.f   // 待实测：可保证的制动减速度 rad/s²
#define PITCH_LIMIT_DELAY           0.05f // 待实测：反馈及控制响应时间 s
#define PITCH_LIMIT_SPEED_MAX       1.f   // 新模式的相对角速度上限 rad/s
#define PITCH_LIMIT_RETURN_SPEED    0.2f  // 越过软件边界后的恢复速度上限 rad/s
#define PITCH_LIMIT_POSITION_KP     4.f   // 距离转换为速度的系数 1/s
#define PITCH_LIMIT_SPEED_HYST      0.02f // 制动接管退出滞回 rad/s
#define PITCH_LIMIT_ACCEL_MAX       2.f   // 示例：允许的目标角加速度 rad/s²

typedef struct
{
    struct
    {
        GM6020_t Motor;
        PID_t PositionPID;
        PID_t SpeedPID;

        float PitchCompensate[3];

        float EncoderOffset;
        int UseEncoderFeedback;

        float FinalOutput;
    } Pitch;

    struct
    {
        GM6020_t Motor;
        PID_t PositionPID;
        PID_t SpeedPID;

        float EncoderOffset;
        int UseEncoderFeedback;
    
        float LastViewYaw;

        float FinalOutput;
    } Yaw;

    SMC_Controller_t Pitch_SMC;
    SMC_Controller_t Yaw_SMC;
    volatile GimbalInertiaCaliMode_t GimbalInertiaCaliMode; // 普通任务和辨识任务共享的控制状态
    struct
    {
        uint32_t StageStartTick;   /**< 当前测量阶段的起始时刻，单位 ms。 */
        uint32_t ReadyStartTick;   /**< WAITING 条件连续满足的起始时刻。 */
        uint32_t PitchSampleCount; /**< Pitch 静态阶段的有效样本数。 */
        uint32_t PitchDynamicSampleCount; /**< Pitch 动态阶段的有效样本数。 */
        uint32_t YawSampleCount;   /**< Yaw 已送入 RLS 的有效样本数。 */
        float YawCenter;           /**< 动态激励围绕的 Yaw 中心角，单位 deg。 */
        Gimbal_InertiaCaliData_t Result; /**< 待校验并写入 Flash 的结果。 */
    } InertiaCali;

} Gimbal_t;

void Gimbal_YawPID_Calc(void);
void Gimbal_PitchPID_CalcWithConstrain(void);
void Gimbal_Disable(void);

void Gimbal_Yaw_AngleCtrl(void);
void Gimbal_Yaw_SpeedCtrl(void);
void Gimbal_Yaw_ForceCtrl(void);
void Gimbal_Pitch_AngleCtrl(void);
void Gimbal_Pitch_SpeedCtrl(void);
void Gimbal_Pitch_ForceCtrl(void);

void Gimbal_Motor_Output(void);

void GimbalTask(void const *argument);

static void Gimbal_ApplyPitchGravityCompensation(const float PitchTheta[SMC_RLS_MAX_PARAMS]);
extern Gimbal_t Gimbal;
//extern LPF_1stOrderIIR_t PitchSpeedSet;

#endif
