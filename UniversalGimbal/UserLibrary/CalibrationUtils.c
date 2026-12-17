/**
 * @attention   采用UTF-8字符集编码
 * @brief       参数校准数据通用工具
 * @authors     北工大PIP战队 李岢锦
 * @version     v1.0
 * @date        2026-09-23
 * @details     实现浮点数有效性检查和校准数据CRC16校验
 */

#include "header.h"

/// @brief 判断浮点数是否为有限值
/// @param Value 待检查的浮点数
/// @return 1表示有效 0表示NaN或无穷大
uint8_t Calibration_IsFinite(float Value)
{
    // NaN是唯一不等于自身的浮点数
    if (Value != Value)
        return 0;

    // 正负无穷大会超过float有限值范围
    if (Value > FLOAT_MAX_VAL || Value < -FLOAT_MAX_VAL)
        return 0;

    return 1;
}

/// @brief 判断浮点数组中的数据是否全部为有限值
/// @param Data 浮点数组
/// @param Length 数组元素数量
/// @return 1表示全部有效 0表示存在无效数据
uint8_t Calibration_IsFiniteArray(const float* Data, uint32_t Length)
{
    if (Data == NULL)
        return 0;

    for (uint32_t i = 0; i < Length; i++)
    {
        if (!Calibration_IsFinite(Data[i]))
            return 0;
    }

    return 1;
}

/// @brief 使用CRC16-CCITT计算校准数据校验值
/// @param Data 数据起始地址
/// @param Length 参与校验的字节数
/// @return CRC16校验值 输入无效时返回0
uint16_t Calibration_GetChecksum(const void* Data, uint16_t Length)
{
    if (Data == NULL || Length == 0)
        return 0;

    return CRC16_Calculate((const uint8_t*)Data, Length, CRC16_CCITT);
}
