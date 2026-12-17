/**
 * @attention   采用UTF-8字符集编码
 * @brief       NUC上下位机通信
 * @version     v6.2
 */

#include "header.h"
#include <string.h>
#include <float.h>

NUC_t NUC;

uint8_t NucRxBuf[NUC_MAX_FRAME_LENGTH];
uint8_t NucTxBuf[NUC_MAX_FRAME_LENGTH];
__ALIGNED(32)
uint8_t NucDmaBuf[NUC_DMA_BUF_SIZE];
uint8_t NucUsbRxBuf[NUC_USB_BUF_SIZE];

extern osThreadId VisionHandle;

/* 每个发送命令码一个待发送位置，优先级数字越小越优先 */
typedef struct
{
    uint16_t CmdId;
    uint8_t Length;
    uint8_t Priority;
    uint8_t Pending;
    uint32_t Order;
    uint8_t Data[24];
} NUC_TxMail_t;

static NUC_TxMail_t TxMail[] =
    {
        {NUC_CMD_REF_GAME_STATUS, 11, 2},
        {NUC_CMD_REF_GAME_RESULT, 1, 2},
        {NUC_CMD_REF_ROBOT_HP, 24, 2},
        {NUC_CMD_REF_FIELD_EVENT, 8, 2},
        {NUC_CMD_REF_WARNING, 3, 2},
        {NUC_CMD_REF_DART_INFO, 3, 2},
        {NUC_CMD_REF_ROBOT_PERFORMANCE, 17, 2},
        {NUC_CMD_REF_POWER_HEAT, 14, 2},
        {NUC_CMD_REF_ROBOT_POSITION, 12, 2},
        {NUC_CMD_REF_ROBOT_BUFF, 7, 2},
        {NUC_CMD_REF_DAMAGE_EVENT, 7, 2},
        {NUC_CMD_REF_SHOOTING_EVENT, 7, 2},
        {NUC_CMD_REF_PROJECTILE_ALLOWANCE, 8, 2},
        {NUC_CMD_REF_RFID_STATUS, 6, 2},
        {NUC_CMD_AUTO_AIM_MODE, 1, 1},
        {NUC_CMD_GIMBAL_ORIENTATION, 16, 0},
        {NUC_CMD_GIMBAL_ANGULAR_VELOCITY, 12, 0},
        {NUC_CMD_CHASSIS_ORIENTATION, 16, 1},
        {NUC_CMD_CHASSIS_LINEAR_VELOCITY, 8, 1},
        {NUC_CMD_SENTRY_NAV_ACK, 1, 1},
        {NUC_CMD_HANDSHAKE_RESP, 17, 1}};

static const uint16_t RxCmd[NUC_RX_COUNT] =
    {
        NUC_CMD_GIMBAL_COMMAND, NUC_CMD_FIRE_CONTROL,
        NUC_CMD_KEYBOARD_INFO, NUC_CMD_MOUSE_INFO,
        NUC_CMD_SENTRY_NAV_COMMAND, NUC_CMD_HANDSHAKE_REQ};

static const uint8_t RxLength[NUC_RX_COUNT] = {26, 1, 2, 7, 1, 9};

#define TX_COUNT (sizeof(TxMail) / sizeof(TxMail[0]))

#define NUC_RX_STAMP_COUNT 64U

typedef struct
{
    uint32_t End;
    uint32_t Tick;
    uint64_t TimeUs;
} NUC_RxStamp_t;

static uint8_t RxFifo[NUC_RX_FIFO_SIZE];
static NUC_RxStamp_t RxStamps[NUC_RX_STAMP_COUNT];
static uint32_t RxWrite, RxRead;
static uint16_t RxStampRead, RxStampWrite, RxStampCount, RxDmaPos;
static uint8_t RxNeedReset, RxHasStamp;
static uint32_t RxParseTick;
static uint64_t RxParseTimeUs;
static uint16_t RxUsed;
static uint8_t TxSequence;
static uint32_t TxOrder;
static uint32_t LastRcSendTick;
static uint32_t LastModeTick;
static uint8_t LastMode;
static uint8_t ModeSent;

static uint32_t NUC_Lock(void)
{
    uint32_t state = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return state;
}

static void NUC_Unlock(uint32_t state)
{
    __DMB();
    __set_PRIMASK(state);
}

void Float32ToUint8Array(float data, uint8_t *buf)
{
    memcpy(buf, &data, sizeof(float));
}

void Uint8ArrayToFloat32(float *data, uint8_t *buf)
{
    memcpy(data, buf, sizeof(float));
}

static uint64_t NUC_TimeUs(void)
{
    uint32_t state = NUC_Lock();
    uint64_t result = DWT_GetTimeline_us();
    NUC_Unlock(state);
    return result;
}

static HAL_StatusTypeDef NUC_UART_StartRx(void)
{
#if USE_NUC_UART == 1
    HAL_StatusTypeDef result;
    NUC.NucRxNeedRestart = 0;
    result = HAL_UARTEx_ReceiveToIdle_DMA(
        &huart1, NucDmaBuf, sizeof(NucDmaBuf));
    /* 循环接收保留HT/TC/IDLE事件，不在正常回调中重启。 */
    if (result != HAL_OK)
        NUC.NucRxNeedRestart = 1;
    return result;
#else
    return HAL_OK;
#endif
}

void NUC_Init(void)
{
    uint32_t i;

    memset(&NUC, 0, sizeof(NUC));
    for (i = 0; i < TX_COUNT; i++)
        TxMail[i].Pending = 0;

    RxUsed = 0;
    RxWrite = RxRead = 0;
    RxStampRead = RxStampWrite = RxStampCount = RxDmaPos = 0;
    RxNeedReset = RxHasStamp = 0;
    TxSequence = 0;
    TxOrder = 0;
    ModeSent = 0;
    LastRcSendTick = HAL_GetTick();
    LastModeTick = HAL_GetTick();

    NUC.EnableKeyBoardCtrl = 1;
    NUC.State = NUC_STATE_UNSYNC;

    DWT_Init(SystemCoreClock / 1000000U);
    NUC_UART_StartRx();
}

/* 入队时复制负载，调用者的局部数组可以安全退出作用域 */
HAL_StatusTypeDef NUC_SendData(
    uint16_t cmdId, const void *data, uint16_t dataLength)
{
    uint32_t i, state;

    if (data == NULL)
        return HAL_ERROR;

    for (i = 0; i < TX_COUNT; i++)
    {
        if (TxMail[i].CmdId != cmdId)
            continue;
        if (TxMail[i].Length != dataLength)
            return HAL_ERROR;

        state = NUC_Lock();
        if (!TxMail[i].Pending)
            TxMail[i].Order = TxOrder++;

        memcpy(TxMail[i].Data, data, dataLength);
        TxMail[i].Pending = 1;
        NUC_Unlock(state);
        return HAL_OK;
    }
    return HAL_ERROR;
}

static HAL_StatusTypeDef NUC_SendOneFrame(void)
{
    int selected = -1;
    uint32_t i, state;
    uint16_t frameLength;
    uint64_t sendTime;
    NUC_TxMail_t mail;
    HAL_StatusTypeDef result;

#if USE_NUC_UART == 0
    USBD_CDC_HandleTypeDef *cdc =
        (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    /* USB仍在使用NucTxBuf时，不允许覆盖 */
    if (cdc == NULL || cdc->TxState != 0)
        return HAL_BUSY;
#endif

    state = NUC_Lock();
    for (i = 0; i < TX_COUNT; i++)
    {
        if (!TxMail[i].Pending)
            continue;

        if (selected < 0 ||
            TxMail[i].Priority < TxMail[selected].Priority ||
            (TxMail[i].Priority == TxMail[selected].Priority &&
             (int32_t)(TxMail[i].Order -
                       TxMail[selected].Order) < 0))
        {
            selected = (int)i;
        }
    }

    if (selected < 0)
    {
        NUC_Unlock(state);
        return HAL_BUSY;
    }

    mail = TxMail[selected];
    TxMail[selected].Pending = 0;
    NUC_Unlock(state);

    frameLength = mail.Length + NUC_FRAME_OVERHEAD;
    NucTxBuf[0] = NUC_FRAME_HEADER;
    NucTxBuf[1] = mail.Length;
    NucTxBuf[2] = 0;
    NucTxBuf[3] = TxSequence;
    CRC8_AppendChecksum(NucTxBuf, 5);

    NucTxBuf[5] = (uint8_t)mail.CmdId;
    NucTxBuf[6] = (uint8_t)(mail.CmdId >> 8);
    memcpy(&NucTxBuf[7], mail.Data, mail.Length);

    if (mail.CmdId == NUC_CMD_HANDSHAKE_RESP)
    {
        sendTime = NUC_TimeUs();
        memcpy(&NucTxBuf[16], &sendTime, 8); // T3
    }

    /* Checksum接口的长度包括末尾CRC16 */
    CRC16_AppendChecksum(NucTxBuf, frameLength);

#if USE_NUC_UART == 1
    result = HAL_UART_Transmit(
        &huart1, NucTxBuf, frameLength, 10);
#else
    result = CDC_Transmit_FS(NucTxBuf, frameLength) == USBD_OK ? HAL_OK : HAL_BUSY;
#endif

    state = NUC_Lock();
    if (result == HAL_OK)
    {
        TxSequence++;
        NUC.NUC_TXNUM++;
    }
    else
    {
        NUC.TxErrorCount++;
        if (!TxMail[selected].Pending)
        {
            TxMail[selected] = mail;
            TxMail[selected].Pending = 1;
        }
    }
    NUC_Unlock(state);
    return result;
}

/* 保留原四参数接口。传入的XY速度必须符合协议的RFU坐标系 */
void NUC_SendConfig(
    float Gimbal_Q[4], float Chassis_Q[4],
    float Robot_X_Velocity, float Robot_Y_Velocity)
{
    uint8_t rates[12], velocity[8], mode;
    uint32_t now = HAL_GetTick();

    if (Gimbal_Q != NULL)
        NUC_SendData(NUC_CMD_GIMBAL_ORIENTATION, Gimbal_Q, 16);

    Float32ToUint8Array(
        Inertial.Gyro[AZ], &rates[0]);
    Float32ToUint8Array(
        Inertial.Gyro[AX], &rates[4]);
    Float32ToUint8Array(
        Inertial.Gyro[AY], &rates[8]);
    NUC_SendData(NUC_CMD_GIMBAL_ANGULAR_VELOCITY, rates, 12);

    if (Chassis_Q != NULL)
        NUC_SendData(NUC_CMD_CHASSIS_ORIENTATION, Chassis_Q, 16);

    Float32ToUint8Array(Robot_X_Velocity, &velocity[0]);
    Float32ToUint8Array(Robot_Y_Velocity, &velocity[4]);
    NUC_SendData(NUC_CMD_CHASSIS_LINEAR_VELOCITY, velocity, 8);

    /* 未取得裁判ID时沿用旧版的红方默认值，仍然上报工作模式。 */
    mode = (uint8_t)(((uint8_t)Vision.VisionMode & 0x07U) |
                     (((uint8_t)Vision.DecisionMode & 0x03U) << 4) |
                     ((Referee.RobotStatus.RobotId >= 100 ? 1U : 0U) << 6));

    if (!ModeSent || mode != LastMode ||
        (uint32_t)(now - LastModeTick) >= 100U)
    {
        NUC_SendData(NUC_CMD_AUTO_AIM_MODE, &mode, 1);
        LastMode = mode;
        LastModeTick = now;
        ModeSent = 1;
    }
}

uint8_t NUC_RxCallback_parsing(uint8_t *rxBuf, int frameLength)
{
    uint16_t dataLength, cmdId;
    uint8_t *data, response[17] = {0};
    uint8_t mode;
    float value;
    uint32_t i, j, state;
    uint32_t now = RxHasStamp ? RxParseTick : HAL_GetTick();
    uint64_t receiveTime = RxHasStamp ? RxParseTimeUs : NUC_TimeUs();
    int index = -1;

    if (rxBuf == NULL || frameLength < 9)
        return 0;

    if (rxBuf[0] != NUC_FRAME_HEADER ||
        !CRC8_VerifyChecksum(rxBuf, 5))
        return 0;

    dataLength = rxBuf[1] | ((uint16_t)rxBuf[2] << 8);
    if (dataLength > NUC_MAX_DATA_LENGTH ||
        frameLength != (int)(dataLength + 9) ||
        !CRC16_VerifyChecksum(rxBuf, frameLength))
        return 0;

    cmdId = rxBuf[5] | ((uint16_t)rxBuf[6] << 8);
    data = &rxBuf[7];

    for (i = 0; i < NUC_RX_COUNT; i++)
        if (RxCmd[i] == cmdId)
            index = (int)i;

    if (index < 0 || dataLength != RxLength[index])
    {
        NUC.ErrorCount++;
        return 1; // CRC正确，整帧消费，不搜索其内部字节
    }

    if (cmdId == NUC_CMD_GIMBAL_COMMAND)
    {
        for (i = 0; i < 2; i++)
        {
            mode = data[i * 13] & 3U;

            if (mode > NUC_POSITION_SPEED_CONTROL)
            {
                NUC.ErrorCount++;
                return 1;
            }

            for (j = 0; j < 3; j++)
            {
                Uint8ArrayToFloat32(
                    &value, &data[i * 13 + 1 + j * 4]);

                if (!(value == value &&
                      value <= FLT_MAX &&
                      value >= -FLT_MAX))
                {
                    NUC.ErrorCount++;
                    return 1;
                }
            }

        }
    }

    if (cmdId == NUC_CMD_SENTRY_NAV_COMMAND &&
        ((data[0] & 3U) > 2U ||
         ((data[0] >> 2) & 3U) > 2U ||
         ((data[0] >> 6) & 3U) != 0U))
    {
        NUC.ErrorCount++;
        return 1;
    }

    state = NUC_Lock();
    switch (cmdId)
    {
    case NUC_CMD_GIMBAL_COMMAND:
        memcpy(&NUC.GimbalCommand, data, sizeof(NUC.GimbalCommand));

        NUC.LastOnlineTick = now;
        NUC.State = NUC_STATE_RUNNING;
        break;

    case NUC_CMD_FIRE_CONTROL:
        memcpy(&NUC.FireCtrl, data, sizeof(NUC.FireCtrl));
        break;

    case NUC_CMD_KEYBOARD_INFO:
        memcpy(&NUC.KeyboardInfo, data, sizeof(NUC.KeyboardInfo));
        break;

    case NUC_CMD_MOUSE_INFO:
        memcpy(&NUC.MouseInfo, data, sizeof(NUC.MouseInfo));
        break;

    case NUC_CMD_SENTRY_NAV_COMMAND:
        memcpy(&NUC.SentryNavCMD, data, sizeof(NUC.SentryNavCMD));
        break;

    case NUC_CMD_HANDSHAKE_REQ:
        memcpy(&NUC.HandshakeReq, data, sizeof(NUC.HandshakeReq));
        NUC.MCUReceiveTick = receiveTime;
        response[0] = data[0];
        memcpy(&response[1], &receiveTime, 8);
        if (NUC.State == NUC_STATE_UNSYNC)
            NUC.State = NUC_STATE_SYNCING;
        break;
    }

    NUC.ValidMask |= (uint8_t)(1U << index);
    NUC.LastRxTick[index] = now;
    NUC.LastLinkTick = now;
    NUC.LastRxTimeUs = receiveTime;
    NUC.isOnline = 1;
    NUC.PackageCount++;
    NUC.NUC_RXNUM++;
    NUC.UpdateCounter++;

    if ((uint32_t)(now - NUC.LastFreqUpdateTick) >= 500U)
    {
        NUC.Freq = (int)((uint32_t)NUC.UpdateCounter * 1000U /
                         (uint32_t)(now - NUC.LastFreqUpdateTick));
        NUC.UpdateCounter = 0;
        NUC.LastFreqUpdateTick = now;
    }
    NUC_Unlock(state);

    if (cmdId == NUC_CMD_HANDSHAKE_REQ)
        NUC_SendData(NUC_CMD_HANDSHAKE_RESP, response, 17);

    return 1;
}

static void NUC_RemoveRx(uint16_t length)
{
    if (length >= RxUsed)
        RxUsed = 0;
    else
    {
        RxUsed -= length;
        memmove(NucRxBuf, &NucRxBuf[length], RxUsed);
    }
}

/* 调用者持锁；出现数据间隙后丢弃半帧，禁止跨间隙拼接。 */
static void NUC_ClearQueuedRx(void)
{
    NUC.RxDroppedBytes += RxWrite - RxRead;
    RxRead = RxWrite;
    RxStampRead = RxStampWrite = RxStampCount = 0;
    RxNeedReset = 1;
}

/* 每个接收事件保存一个到达时间，供任务解析后的握手T2使用。 */
static void NUC_QueueRx(const uint8_t *first, uint32_t firstLength,
                        const uint8_t *second, uint32_t secondLength)
{
    uint32_t i, count, pos, part, used;
    uint32_t length = firstLength + secondLength;
    uint32_t tick = HAL_GetTick();
    uint64_t timeUs = NUC_TimeUs();
    uint32_t state = NUC_Lock();
    const uint8_t *data;

    used = RxWrite - RxRead;
    if (length > NUC_RX_FIFO_SIZE - used || RxStampCount == NUC_RX_STAMP_COUNT)
    {
        NUC.RxOverflowCount++;
        NUC_ClearQueuedRx();
        NUC.RxDroppedBytes += length;
        NUC_Unlock(state);
        return;
    }

    for (i = 0; i < 2; i++)
    {
        data = i == 0 ? first : second;
        count = i == 0 ? firstLength : secondLength;
        if (count == 0)
            continue;
        pos = RxWrite % NUC_RX_FIFO_SIZE;
        part = NUC_RX_FIFO_SIZE - pos;
        if (part > count)
            part = count;
        memcpy(&RxFifo[pos], data, part);
        if (count > part)
            memcpy(RxFifo, &data[part], count - part);
        RxWrite += count;
    }
    RxStamps[RxStampWrite].End = RxWrite;
    RxStamps[RxStampWrite].Tick = tick;
    RxStamps[RxStampWrite].TimeUs = timeUs;
    RxStampWrite = (RxStampWrite + 1U) % NUC_RX_STAMP_COUNT;
    RxStampCount++;
    used += length;
    if (used > NUC.RxFifoHighWater)
        NUC.RxFifoHighWater = used;
    NUC_Unlock(state);
}

/* USB等按长度提交的入口：立即复制，不在中断中解包。 */
void NUC_RxCallback(uint8_t *rxBuf, int rxSize)
{
    if (rxBuf == NULL || rxSize <= 0)
        return;
    NUC_QueueRx(rxBuf, (uint32_t)rxSize, NULL, 0);
    if (VisionHandle != NULL)
        osSignalSet(VisionHandle, 0x0001);
}

void NUC_UART_RxCallback(void)
{
#if USE_NUC_UART == 1
    uint16_t pos;
    uint32_t state = NUC_Lock();
    if (NUC.NucRxNeedRestart)
    {
        NUC_Unlock(state);
        return;
    }
    /* 读取实际写位置，避免迟到的HT/TC事件携带旧Size导致重复搬运。 */
    pos = (NUC_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx)) % NUC_DMA_BUF_SIZE;
    if (pos > RxDmaPos)
        NUC_QueueRx(&NucDmaBuf[RxDmaPos], pos - RxDmaPos, NULL, 0);
    else if (pos < RxDmaPos)
        NUC_QueueRx(&NucDmaBuf[RxDmaPos], NUC_DMA_BUF_SIZE - RxDmaPos, NucDmaBuf, pos);
    RxDmaPos = pos;
    NUC_Unlock(state);
    if (VisionHandle != NULL)
        osSignalSet(VisionHandle, 0x0001);
#endif
}

/* 任务内流式解析，保留跨DMA事件的半帧。 */
static void NUC_ParseRx(uint8_t *rxBuf, int rxSize)
{
    int i;
    uint16_t dataLength, frameLength;

    if (rxBuf != NULL && rxSize > 0)
    {
        for (i = 0; i < rxSize; i++)
        {
            if (RxUsed >= sizeof(NucRxBuf))
                NUC_RemoveRx(1);

            NucRxBuf[RxUsed++] = rxBuf[i];
            for (;;)
            {
                while (RxUsed && NucRxBuf[0] != NUC_FRAME_HEADER)
                    NUC_RemoveRx(1);
                if (RxUsed < 5)
                    break;

                if (!CRC8_VerifyChecksum(NucRxBuf, 5))
                {
                    NUC.ErrorCount++;
                    NUC_RemoveRx(1);
                    continue;
                }

                dataLength = NucRxBuf[1] |
                             ((uint16_t)NucRxBuf[2] << 8);
                if (dataLength > NUC_MAX_DATA_LENGTH)
                {
                    NUC.ErrorCount++;
                    NUC_RemoveRx(1);
                    continue;
                }

                frameLength = dataLength + NUC_FRAME_OVERHEAD;
                if (RxUsed < frameLength)
                    break;

                if (NUC_RxCallback_parsing(NucRxBuf, frameLength))
                    NUC_RemoveRx(frameLength);
                else
                {
                    NUC.ErrorCount++;
                    NUC_RemoveRx(1);
                }
            }
        }
    }
}

void NUC_RC_RxCallback(void)
{
    uint32_t state;
    uint16_t keys;
    int16_t x, y, z;
    uint8_t left, right;

    if (!NUC.EnableKeyBoardCtrl)
        return;

    state = NUC_Lock();
    keys = NUC.KeyboardInfo.Raw;
    x = NUC.MouseInfo.X;
    y = NUC.MouseInfo.Y;
    z = NUC.MouseInfo.Z;
    left = NUC.MouseInfo.L;
    right = NUC.MouseInfo.R;
    NUC_Unlock(state);

    Mouse.X = x;
    Mouse.Y = y;
    Mouse.Z = z;
    Mouse.L.Value = left;
    Mouse.R.Value = right;

    Keyboard.W.Value = (keys >> 0) & 1U;
    Keyboard.S.Value = (keys >> 1) & 1U;
    Keyboard.A.Value = (keys >> 2) & 1U;
    Keyboard.D.Value = (keys >> 3) & 1U;
    Keyboard.Shift.Value = (keys >> 4) & 1U;
    Keyboard.Ctrl.Value = (keys >> 5) & 1U;
    Keyboard.Q.Value = (keys >> 6) & 1U;
    Keyboard.E.Value = (keys >> 7) & 1U;
    Keyboard.R.Value = (keys >> 8) & 1U;
    Keyboard.F.Value = (keys >> 9) & 1U;
    Keyboard.G.Value = (keys >> 10) & 1U;
    Keyboard.Z.Value = (keys >> 11) & 1U;
    Keyboard.X.Value = (keys >> 12) & 1U;
    Keyboard.C.Value = (keys >> 13) & 1U;
    Keyboard.V.Value = (keys >> 14) & 1U;
    Keyboard.B.Value = (keys >> 15) & 1U;
}

void NUC_TimeoutCheck(void)
{
    uint32_t i, timeout, now = HAL_GetTick();
    uint32_t state = NUC_Lock();

    if ((uint32_t)(now - NUC.LastLinkTick) >= NUC_LINK_TIMEOUT_MS)
    {
        NUC.isOnline = 0;
        NUC.State = NUC_STATE_UNSYNC;
    }

    for (i = 0; i < NUC_RX_COUNT; i++)
    {
        timeout = i == NUC_RX_HANDSHAKE ? NUC_LINK_TIMEOUT_MS : NUC_CONTROL_TIMEOUT_MS;

        if (!(NUC.ValidMask & (1U << i)) ||
            (uint32_t)(now - NUC.LastRxTick[i]) < timeout)
            continue;

        NUC.ValidMask &= (uint8_t)~(1U << i);
        switch (i)
        {
        case NUC_RX_GIMBAL:
            NUC.GimbalCommand.YawPosEnable = 0;
            NUC.GimbalCommand.YawSpeedEnable = 0;
            NUC.GimbalCommand.YawAccelEnable = 0;
            NUC.GimbalCommand.PitchPosEnable = 0;
            NUC.GimbalCommand.PitchSpeedEnable = 0;
            NUC.GimbalCommand.PitchAccelEnable = 0;
            NUC.State = NUC_STATE_UNSYNC;
            break;
        case NUC_RX_FIRE:
            memset(&NUC.FireCtrl, 0, sizeof(NUC.FireCtrl));
            break;
        case NUC_RX_KEYBOARD:
            NUC.KeyboardInfo.Raw = 0;
            break;
        case NUC_RX_MOUSE:
            memset(&NUC.MouseInfo, 0, sizeof(NUC.MouseInfo));
            break;
        default:
            break;
        }
    }
    NUC_Unlock(state);
}

/* 有界批量解析，让发送与其他任务也能获得执行机会。 */
static void NUC_ProcessRx(void)
{
    uint8_t bytes[64];
    uint32_t budget, count, pos, part, state;
    NUC_RxStamp_t stamp;

    state = NUC_Lock();
    budget = RxWrite - RxRead;
    if (RxNeedReset)
    {
        RxUsed = 0;
        RxNeedReset = 0;
    }
    NUC_Unlock(state);

    while (budget != 0)
    {
        state = NUC_Lock();
        if (RxNeedReset)
        {
            RxUsed = 0;
            RxNeedReset = 0;
        }
        if (RxStampCount == 0)
        {
            NUC_Unlock(state);
            break;
        }
        stamp = RxStamps[RxStampRead];
        count = stamp.End - RxRead;
        if (count > sizeof(bytes))
            count = sizeof(bytes);
        if (count > budget)
            count = budget;
        pos = RxRead % NUC_RX_FIFO_SIZE;
        part = NUC_RX_FIFO_SIZE - pos;
        if (part > count)
            part = count;
        memcpy(bytes, &RxFifo[pos], part);
        if (count > part)
            memcpy(&bytes[part], RxFifo, count - part);
        RxRead += count;
        if (RxRead == stamp.End)
        {
            RxStampRead = (RxStampRead + 1U) % NUC_RX_STAMP_COUNT;
            RxStampCount--;
        }
        NUC_Unlock(state);
        RxParseTick = stamp.Tick;
        RxParseTimeUs = stamp.TimeUs;
        RxHasStamp = 1;
        NUC_ParseRx(bytes, (int)count);
        RxHasStamp = 0;
        budget -= count;
    }
}

void NUC_Process(void)
{
    uint32_t i, now;

#if USE_NUC_UART == 1
    if (NUC.NucRxNeedRestart || huart1.RxState != HAL_UART_STATE_BUSY_RX)
    {
        NUC.NucRxNeedRestart = 1;
        HAL_UART_AbortReceive(&huart1);
        __HAL_UART_CLEAR_PEFLAG(&huart1);
        i = NUC_Lock();
        NUC_ClearQueuedRx();
        RxUsed = RxDmaPos = 0;
        NUC.State = NUC_STATE_UNSYNC;
        NUC_Unlock(i);
        if (NUC_UART_StartRx() == HAL_OK)
            NUC.RxRestartCount++;
    }
#endif
    NUC_ProcessRx();
    NUC_TimeoutCheck();
    NUC_RC_RxCallback();

    now = HAL_GetTick();
    if ((uint32_t)(now - LastRcSendTick) >= 10U)
    {
        LastRcSendTick = now;
        if (BoardCommTxMailQueue != NULL)
            ChassisBoard_SendRcVision();
    }

    for (i = 0; i < 8; i++)
        if (NUC_SendOneFrame() != HAL_OK)
            break;
}
