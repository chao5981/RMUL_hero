#ifndef _SHOOTING_TASK_H_
#define _SHOOTING_TASK_H_

/**
 * @attention   采用UTF-8字符集编码
 */

#include "stdint.h"
#include "cmsis_os.h"

#include "DjiMotor.h"
#include "UniversalPID.h"

#define CALIBRATING_SPEED        1000.f
#define CALIBRATING_CURRENT      3000
#define CALIBRATING_TIMEOUT      5000
#define CALIBRATING_OFFSET_ANGLE 52.0f

#define STUCK_REVERSING_TIME     2000    //允许的卡弹反转时间

/**
 * @brief 从云台板接收的命令
 */
typedef enum 
{
    GIMBAL_CMD_DISABLE          = 0,    // 0. 禁用拨弹盘
    GIMBAL_CMD_ENABLE           = 1,    // 1. 使能拨弹盘
    GIMBAL_CMD_SHOOT_ONE        = 2,    // 2. 请求发射一次
    //GIMBAL_CMD_CLEAR_STUCK      = 3,    // 3. 清除卡弹计数器
    //GIMBAL_CMD_MANUAL_RESET     = 4,    // 4. 致命错误中手动复位
} GimbalCommand_e;

/**
 * @brief 拨弹盘内部状态机
 */
typedef enum
{
    FEEDER_STATE_DISABLED               = 0,    // 0. 禁用状态
    FEEDER_STATE_CALIBRATING            = 1,    // 1. 校准状态
    FEEDER_STATE_IDLE                   = 2,    // 2. 空闲状态
    FEEDER_STATE_RUNNING                = 3,    // 3. 运行状态
    FEEDER_STATE_REVERSING              = 4,    // 4. 反转状态（处理卡弹）
    FEEDER_STATE_FORWARDING_RECOVERY    = 5,    // 5. 尝试正转
    FEEDER_STATE_FATAL_ERROR            = 6,    // 6. 致命错误
} ChassishootState_e;

/// @brief LED状态
typedef enum
{
    LED_R       = 0,
    LED_G       = 1,
    LED_B       = 2,
    LED_DISABLE = 3,
} LEDState_e;

typedef struct
{
    //内部状态机
    ChassishootState_e State;
    ChassishootState_e PrevState;
    uint32_t StateChangeTick;

    //电机相关
    M3508_t Motor;
    PID_t PositionPID;
    PID_t SpeedPID;

    //发射相关
    volatile uint8_t PendingShots;       //待发射的弹丸数量
    uint32_t LastFeedingTick;            //上次发射的时间戳

    // 卡弹检测相关
    uint32_t LastStuckTick;
    uint8_t  StuckCounter;
    float    StuckPosition;      //卡弹时电机位置
    float    OriginalTarget;    //卡弹时目标位置

    // 初始化回退标志
    volatile uint8_t Calibrating_Phase;

    // 使能标志
    volatile uint8_t isEnable;

    // 错误标志
    uint8_t Errflag;

    int isFritionRealOn;

    
} ChassisShooting_t;

void Feeding_Once(void);
void ShootingTask(void const* argument);
void LEDStateChange(LEDState_e LED);
void ChassisShooting_OnCANReceive(GimbalCommand_e cmd, uint8_t* data);  // 通信接口

extern volatile ChassisShooting_t ChassisShooting;

#endif
