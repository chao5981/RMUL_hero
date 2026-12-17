/**
 * @attention   采用UTF-8字符集编码
 * @brief       通用函数库
 * @authors     北工大PIP战队 樊郡捷
 * @version     v1.1
 * @date        2025-02-27
 * @details
 */

#include "header.h"

int Constrain(int val, int max, int min)
{
    return val > max ? max : val < min ? min
                                       : val;
}

float ConstrainF(float val, float max, float min)
{
    return val > max ? max : val < min ? min
                                       : val;
}

/// @brief 相位卷绕
/// @param val 角度值
/// @param max 一圈对应的值
/// @return 卷绕后的角度值 例:AngleWrap(361, 360)=>1
int AngleWrap(int val, int max)
{
    return val > max ? val % max : (val < 0 ? val % max + max : val);
}

/// @brief 相位卷绕
/// @param val 角度值
/// @param max 一圈对应的值
/// @return 卷绕后的角度值 例:AngleWrap(361, 360)=>1
float AngleWrapF(float val, float max)
{
    return val > max ? fmodf(val, max) : (val < 0 ? fmodf(val, max) + max : val);
}

/// @brief 计算两角之间的角度差a-b 返回劣弧
/// @param a    被减数
/// @param b    减数
/// @param max  一圈对应的值
/// @return a-b 劣弧
int AngleDiff(int a, int b, int max)
{
    int err = AngleWrap(a, max) - AngleWrap(b, max);
    int halfMax = max / 2;
    if (err > halfMax)
        err -= max;
    else if (err < -halfMax)
        err += max;
    return err;
}

/// @brief 计算两角之间的角度差a-b 返回劣弧
/// @param a    被减数
/// @param b    减数
/// @param max  一圈对应的值
/// @return a-b 劣弧
float AngleDiffF(float a, float b, float max)
{
    float err = AngleWrapF(a, max) - AngleWrapF(b, max);
    float halfMax = max / 2;
    if (err > halfMax)
        err -= max;
    else if (err < -halfMax)
        err += max;
    return err;
}

/// @brief 生成汉宁窗
/// @param out  输出
/// @param n    长度
void HanningWindow_Init(float *out, int n)
{
    for (int i = 0; i < n; i++)
        out[i] = 0.5f - 0.5f * arm_cos_f32(2 * PI * i / (n - 1));
}

void AngleUnwrap_Init(AngleUnwrap_t *angleUnwrap, float value, float circle)
{
    angleUnwrap->Value = value;
    angleUnwrap->Unwraped = value;
    angleUnwrap->PrevVal = value;
    angleUnwrap->Circle = circle;
}

float AngleUnwrap_Update(AngleUnwrap_t *angleUnwrap, float value)
{
    angleUnwrap->Value = value;
    float DeltaAngle = angleUnwrap->Value - angleUnwrap->PrevVal;
    angleUnwrap->PrevVal = value;

    // 过零点时计算劣弧
    float HalfCircle = angleUnwrap->Circle / 2;
    if (DeltaAngle > HalfCircle)
        DeltaAngle -= angleUnwrap->Circle;
    else if (DeltaAngle < -HalfCircle)
        DeltaAngle += angleUnwrap->Circle;

    angleUnwrap->Unwraped += DeltaAngle;

    return angleUnwrap->Unwraped;
}
/// @brief 将RPM转换为弧度每秒
/// @param rpm RPM
/// @return rads 弧度每秒
float RPM2Rads(float rpm)
{
    return rpm * 2 * PI / 60;
}

/// @brief 将RPM转换为弧度每秒同时过减速箱
/// @param rpm RPM
/// @return rads 弧度每秒
float RPM2RadsAfterGear(float rpm, Motor_t *motor)
{
    return rpm * 2 * PI / 60 / motor->GearRatio;
}

/// @brief 浮点数转换成整数
/// @param val 浮点数
/// @param val 浮点数范围
/// @param val 正数范围
int32_t Float2Int32(float val, float float_range, int32_t int_range)
{
    if (val > float_range)
        val = float_range;
    else if (val < -float_range)
        val = -float_range;
    return (int32_t)(val / float_range * int_range);
}

/// @brief 整数转换成浮点数
/// @param val 整数数
/// @param val 整数范围
/// @param val 浮点数范围
float Int32ToFloat(int32_t val, int32_t int_range, float float_range)
{
    if (val > int_range)
        val = int_range;
    else if (val < -int_range)
        val = -int_range;
    return ((float)val / (float)int_range) * float_range;
}

void Ramp(int16_t input, int16_t *rev, int16_t step)
{
    if (input - *rev > 0)
    {
        if (input - *rev > step)
            *rev += step;
        else
            *rev = input;
    }
    else if (input - *rev < 0)
    {
        if (*rev - input > step)
            *rev -= step;
        else
            *rev = input;
    }
}

void RampF(float input, float *rev, float step)
{
    if (input - *rev > 0)
    {
        if (input - *rev > step)
            *rev += step;
        else
            *rev = input;
    }
    else if (input - *rev < 0)
    {
        if (*rev - input > step)
            *rev -= step;
        else
            *rev = input;
    }
}

/// @brief 浮点映射到 0..(2^bits-1)，用于 DM4310 MIT 协议打包
uint16_t float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    if (x > x_max)
        x = x_max;
    if (x < x_min)
        x = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

/// @brief 从 MIT 协议的无符号还原浮点
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int * span / (float)((1 << bits) - 1)) + offset;
}
