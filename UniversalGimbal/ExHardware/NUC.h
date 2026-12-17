#ifndef _NUC_H_
#define _NUC_H_

/**
 * @attention   采用UTF-8字符集编码
 * @brief       NUC上下位机通信
 * @version     v6.2
 */

#include "main.h"
#include "stdint.h"

extern DMA_HandleTypeDef hdma_usart1_rx;

/* ---------------- 帧格式 ---------------- */

#define NUC_FRAME_HEADER 0xCCU
#define NUC_FRAME_HEADER_LENGTH 5U
#define NUC_FRAME_OVERHEAD 9U

#define NUC_MAX_DATA_LENGTH 32U
#define NUC_MAX_FRAME_LENGTH \
    (NUC_MAX_DATA_LENGTH + NUC_FRAME_OVERHEAD)

#define NUC_DMA_BUF_SIZE 512U
#define NUC_USB_BUF_SIZE 96U
#define NUC_RX_FIFO_SIZE 4096U

#define NUC_CONTROL_TIMEOUT_MS 100U
#define NUC_LINK_TIMEOUT_MS 300U

/* ---------------- MCU发送命令码 ---------------- */

#define NUC_CMD_REF_GAME_STATUS 0x0001U
#define NUC_CMD_REF_GAME_RESULT 0x0002U
#define NUC_CMD_REF_ROBOT_HP 0x0003U
#define NUC_CMD_REF_FIELD_EVENT 0x0101U
#define NUC_CMD_REF_WARNING 0x0104U
#define NUC_CMD_REF_DART_INFO 0x0105U
#define NUC_CMD_REF_ROBOT_PERFORMANCE 0x0201U
#define NUC_CMD_REF_POWER_HEAT 0x0202U
#define NUC_CMD_REF_ROBOT_POSITION 0x0203U
#define NUC_CMD_REF_ROBOT_BUFF 0x0204U
#define NUC_CMD_REF_DAMAGE_EVENT 0x0206U
#define NUC_CMD_REF_SHOOTING_EVENT 0x0207U
#define NUC_CMD_REF_PROJECTILE_ALLOWANCE 0x0208U
#define NUC_CMD_REF_RFID_STATUS 0x0209U

#define NUC_CMD_AUTO_AIM_MODE 0xA101U
#define NUC_CMD_GIMBAL_ORIENTATION 0xAA01U
#define NUC_CMD_GIMBAL_ANGULAR_VELOCITY 0xAA02U
#define NUC_CMD_CHASSIS_ORIENTATION 0xAC01U
#define NUC_CMD_CHASSIS_LINEAR_VELOCITY 0xAC02U
#define NUC_CMD_SENTRY_NAV_ACK 0xC102U
#define NUC_CMD_HANDSHAKE_RESP 0xEE02U

/* ---------------- PC发送命令码 ---------------- */

#define NUC_CMD_GIMBAL_COMMAND 0xB101U
#define NUC_CMD_FIRE_CONTROL 0xB102U
#define NUC_CMD_KEYBOARD_INFO 0xB201U
#define NUC_CMD_MOUSE_INFO 0xB202U
#define NUC_CMD_SENTRY_NAV_COMMAND 0xC101U
#define NUC_CMD_HANDSHAKE_REQ 0xEE01U

/* 协议控制模式 */
#define NUC_POSITION_CONTROL 0U
#define NUC_SPEED_CONTROL 1U
#define NUC_POSITION_SPEED_CONTROL 2U

/* 原工程内部控制模式，保留 */
typedef enum
{
    ANGLE_CONTROL = 0xB4,
    SPEED_CONTROL = 0xF3,
    FORCE_CONTROL = 0xC5
} Yaw_Pitch_ControlMode_e;

typedef enum
{
    NUC_STATE_UNSYNC = 0,
    NUC_STATE_SYNCING,
    NUC_STATE_RUNNING
} NUC_State_t;

/* LastRxTick和ValidMask的对应顺序 */
typedef enum
{
    NUC_RX_GIMBAL = 0,
    NUC_RX_FIRE,
    NUC_RX_KEYBOARD,
    NUC_RX_MOUSE,
    NUC_RX_SENTRY,
    NUC_RX_HANDSHAKE,
    NUC_RX_COUNT
} NUC_RxType_t;

typedef struct
{
    // 0xB101
    __packed struct
    {
        uint8_t YawCtrlMode : 2; // 0位置，1速度，2组合
        uint8_t YawReserved0 : 2;
        uint8_t YawPosEnable : 1;
        uint8_t YawSpeedEnable : 1;
        uint8_t YawAccelEnable : 1;
        uint8_t YawReserved1 : 1;
        float YawPosSet;   // rad
        float YawSpeedSet; // rad/s
        float YawAccelSet; // rad/s²

        uint8_t PitchCtrlMode : 2;
        uint8_t PitchReserved0 : 2;
        uint8_t PitchPosEnable : 1;
        uint8_t PitchSpeedEnable : 1;
        uint8_t PitchAccelEnable : 1;
        uint8_t PitchReserved1 : 1;
        float PitchPosSet;   // rad
        float PitchSpeedSet; // rad/s
        float PitchAccelSet; // rad/s²
    } GimbalCommand;

    // 0xB102
    __packed struct
    {
        uint8_t isLocked : 1;
        uint8_t isFireAllowed : 1; // 0禁止，1允许
        uint8_t Reserved : 6;
    } FireCtrl;

    // 0xB201
    __packed union
    {
        __packed struct
        {
            uint16_t W : 1;
            uint16_t S : 1;
            uint16_t A : 1;
            uint16_t D : 1;
            uint16_t Shift : 1;
            uint16_t Ctrl : 1;
            uint16_t Q : 1;
            uint16_t E : 1;
            uint16_t R : 1;
            uint16_t F : 1;
            uint16_t G : 1;
            uint16_t Z : 1;
            uint16_t X : 1;
            uint16_t C : 1;
            uint16_t V : 1;
            uint16_t B : 1;
        } Keys;
        uint16_t Raw;
    } KeyboardInfo;

    // 0xB202
    __packed struct
    {
        int16_t X;
        int16_t Y;
        int16_t Z;
        uint8_t L : 1;
        uint8_t R : 1;
        uint8_t M : 1;
        uint8_t Reserved : 5;
    } MouseInfo;

    // 0xC101
    __packed struct
    {
        uint8_t ChassisMode : 2;
        uint8_t GimbalMode : 2;
        uint8_t Posture : 2;
        uint8_t Level : 2;
    } SentryNavCMD;

    // 0xEE01
    __packed struct
    {
        uint8_t Sequence;
        uint64_t LastPCSendTick; // T1，us
    } HandshakeReq;

    /* 本地状态，不属于协议负载 */
    /* 旧接口保留字段，当前不参与协议解析和超时处理 */
  

    uint64_t MCUReceiveTick; // T2，us
    uint8_t EnableKeyBoardCtrl;
    uint8_t isOnline;
    uint8_t ValidMask;

    int PackageCount;
    int ErrorCount;
    int TxErrorCount;

    uint32_t RxOverflowCount; // 接收FIFO或时间戳队列溢出次数
    uint32_t RxDroppedBytes;  // 溢出或错误恢复时丢弃的排队字节
    uint32_t RxFifoHighWater; // 接收FIFO历史最高占用
    uint32_t RxRestartCount;  // UART接收恢复成功次数
    uint32_t RxUartErrorCount;

    int UpdateCounter;
    uint32_t LastFreqUpdateTick;
    int Freq;

    uint32_t LastRxTick[NUC_RX_COUNT];

    uint32_t LastOnlineTick; // 最近云台指令时间
    uint32_t LastLinkTick;   // 最近任意有效消息时间
    uint64_t LastRxTimeUs;

    uint64_t NUC_RXNUM;
    uint64_t NUC_TXNUM;

    NUC_State_t State;
    volatile uint8_t NucRxNeedRestart;
} NUC_t;

/* 原有接口 */
void NUC_Init(void);

void NUC_SendConfig(
    float Gimbal_Q[4],
    float Chassis_Q[4],
    float Robot_X_Velocity,
    float Robot_Y_Velocity);

/* 接收入口只复制数据，解析由NUC_Process执行。 */
void NUC_RxCallback(uint8_t *rxBuf, int rxSize);
void NUC_UART_RxCallback(void);
void NUC_RC_RxCallback(void);
void NUC_TimeoutCheck(void);

void Float32ToUint8Array(float data, uint8_t *buf);
void Uint8ArrayToFloat32(float *data, uint8_t *buf);

/* 解析返回值：1表示完整帧已消费，0表示帧校验失败 */
uint8_t NUC_RxCallback_parsing(uint8_t *rxBuf, int frameLength);

/* 新增：由单个任务约每1ms调用，不可在中断中调用 */
void NUC_Process(void);

/* 新增：复制负载到发送队列，同一命令码只保留最新数据 */
HAL_StatusTypeDef NUC_SendData(
    uint16_t cmdId,
    const void *data,
    uint16_t dataLength);

extern uint8_t NucRxBuf[NUC_MAX_FRAME_LENGTH];
extern uint8_t NucTxBuf[NUC_MAX_FRAME_LENGTH];

extern uint8_t NucDmaBuf[NUC_DMA_BUF_SIZE];
extern uint8_t NucUsbRxBuf[NUC_USB_BUF_SIZE];

extern NUC_t NUC;

#endif
