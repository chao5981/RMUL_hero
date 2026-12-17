#ifndef _CONTROLLER_TASK_H_
#define _CONTROLLER_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#define RC_COMPUTERDATA_FROM_VTM 1
#define RC_COMPUTERDATA_FROM_PC 2

typedef struct
{
    int isEnable;

    /* 新构型：整车状态（ROBOT_STATE_DISABLE / _A / _B） */
    int RobotState;
    /* 状态 B 下发射机构 IMU 反馈是否已经有效并完成目标初始化 */
    int ViewReady;

    /* 新构型（调试可看）：
       进入失能瞬间锁存的大 pitch 编码器角度（度，已乘 BIG_PITCH_DM4310_DIR）。
       状态 B 的大 pitch 保持目标 = 这个值（不是进入 B 时的当前角）。
       流程：状态 A 用左摇杆把大 pitch 移到目标角 -> S2 中位失能（此处锁存）
             -> S2 下位状态 B -> 大 pitch 保持到锁存角。
       BigPitchDisableHoldValid：1=已经锁存过；0=上电后还没经历过失能切换
       （此时进入 B 会退回“用进入 B 时的当前角”，并在 B 内补锁存一次）。 */
    float ViewBigPitchDisableHold;
    int ViewBigPitchDisableHoldValid;

    int isSpinMode;
    int isRapid;
    
    int isHurtFeedbackOn;

    /* 新构型：云台三轴目标（度）；manual 状态下的中心值与 NUC 速度前馈 */
    struct
    {
        float Yaw;
        float BigPitch;
        float SmallPitch;
        float BigPitchCenter;
        float SmallPitchCenter;
        float YawRateFF;
        float PitchRateFF;
    } View;

    struct
    {
        struct
        {
            struct
            {
                float Raw;
                float Limited;
                float Ramped;
            } Set;
            float Real;
        } FB;   //Front Back
        struct
        {
            struct
            {
                float Raw;
                float Limited;
                float Ramped;
            } Set;
            float Real;
        } LR;   //Left Right
    } Move;     // m/s

    uint8_t ComputerDataSource;

    int isGimbalLockOn;
} Controller_t;

void ControllerTask(void const *argument);
uint8_t Controller_IsNormalControlEnabled(void);

extern Controller_t Controller;

#endif
