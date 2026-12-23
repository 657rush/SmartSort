#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "biquad_filter.h"
#include "filter_math.h"

/** 双二阶Butterworth低通滤波器默认品质因数 Q = 1/sqrt(2) ≈ 0.707 */
#define BIQUAD_Q 1.0f / sqrtf(2.0f)     /* quality factor - 2nd order butterworth*/

// ======================== NULL 滤波器 ========================

/** 空滤波器：不做任何处理，直接返回输入值 */
float nullFilterApply(filter_t *filter, float input)
{
    (void) (filter);
    return input;
}


// ======================== PT1 一阶低通滤波器 ========================

/** 计算一阶低通滤波器增益系数
 *  k = dT / (RC + dT)，其中 RC = 1/(2*π*f_cut)
 *  @param f_cut 截止频率(Hz)
 *  @param dT 采样周期(秒)
 *  @return 增益系数 k
 */
float pt1FilterGain(float f_cut, float dT)
{
    float RC = 1 / (2 * M_PIf * f_cut);
    return dT / (RC + dT);
}

/** 初始化一阶低通滤波器 */
void pt1FilterInit(pt1Filter_t *filter, float k)
{
    filter->state = 0.0f;
    filter->k = k;
}

/** 更新一阶低通滤波器截止频率 */
void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k)
{
    filter->k = k;
}

/** 一阶低通滤波：y[n] = y[n-1] + k * (x[n] - y[n-1])
 *  等效于一阶RC低通滤波器的离散差分方程
 */
float pt1FilterApply(pt1Filter_t *filter, float input)
{
    filter->state = filter->state + filter->k * (input - filter->state);
    return filter->state;
}

// ======================== PT2 二阶低通滤波器 ========================

/** 计算二阶低通滤波器增益系数
 *  使用截止频率校正因子 orderCutoffCorrection = 1/sqrt(2^(1/2)-1) ≈ 1.554
 *  确保在-3dB处精确截止
 */
float pt2FilterGain(float f_cut, float dT)
{
    const float order = 2.0f;
    const float orderCutoffCorrection = 1 / sqrtf(powf(2, 1.0f / order) - 1);
    float RC = 1 / (2 * orderCutoffCorrection * M_PIf * f_cut);
    // float RC = 1 / (2 * 1.553773974f * M_PIf * f_cut);
    // where 1.553773974 = 1 / sqrt( (2^(1 / order) - 1) ) and order is 2
    return dT / (RC + dT);
}

/** 初始化二阶低通滤波器，两个级联状态清零 */
void pt2FilterInit(pt2Filter_t *filter, float k)
{
    filter->state = 0.0f;
    filter->state1 = 0.0f;
    filter->k = k;
}

/** 更新二阶低通滤波器截止频率 */
void pt2FilterUpdateCutoff(pt2Filter_t *filter, float k)
{
    filter->k = k;
}

/** 二阶低通滤波：两个PT1级联
 *  state1 = PT1(input), state = PT1(state1)
 */
float pt2FilterApply(pt2Filter_t *filter, float input)
{
    filter->state1 = filter->state1 + filter->k * (input - filter->state1);
    filter->state = filter->state + filter->k * (filter->state1 - filter->state);
    return filter->state;
}

// ======================== PT3 三阶低通滤波器 ========================

/** 计算三阶低通滤波器增益系数
 *  使用截止频率校正因子 orderCutoffCorrection = 1/sqrt(2^(1/3)-1) ≈ 1.961
 */
float pt3FilterGain(float f_cut, float dT)
{
    const float order = 3.0f;
    const float orderCutoffCorrection = 1 / sqrtf(powf(2, 1.0f / order) - 1);
    float RC = 1 / (2 * orderCutoffCorrection * M_PIf * f_cut);
    // float RC = 1 / (2 * 1.961459177f * M_PIf * f_cut);
    // where 1.961459177 = 1 / sqrt( (2^(1 / order) - 1) ) and order is 3
    return dT / (RC + dT);
}

/** 初始化三阶低通滤波器，三个级联状态清零 */
void pt3FilterInit(pt3Filter_t *filter, float k)
{
    filter->state = 0.0f;
    filter->state1 = 0.0f;
    filter->state2 = 0.0f;
    filter->k = k;
}

/** 更新三阶低通滤波器截止频率 */
void pt3FilterUpdateCutoff(pt3Filter_t *filter, float k)
{
    filter->k = k;
}

/** 三阶低通滤波：三个PT1级联
 *  state1 = PT1(input), state2 = PT1(state1), state = PT1(state2)
 */
float pt3FilterApply(pt3Filter_t *filter, float input)
{
    filter->state1 = filter->state1 + filter->k * (input - filter->state1);
    filter->state2 = filter->state2 + filter->k * (filter->state1 - filter->state2);
    filter->state = filter->state + filter->k * (filter->state2 - filter->state);
    return filter->state;
}


// ======================== 斜率限制滤波器 (Slew Filter) ========================

/** 初始化斜率限制滤波器
 *  当输出超过阈值(threshold)时，限制输出变化率不超过slewLimit
 */
void slewFilterInit(slewFilter_t *filter, float slewLimit, float threshold)
{
    filter->state = 0.0f;
    filter->slewLimit = slewLimit;
    filter->threshold = threshold;
}

/** 斜率限制滤波器应用
 *  - 当输出超过阈值且输入在允许范围内时，直接采用输入
 *  - 当输出超过阈值且输入超出允许范围时，受限输出
 *  - 当输出在阈值内时，直接采用输入
 */
float slewFilterApply(slewFilter_t *filter, float input)
{
    if (filter->state >= filter->threshold)
    {
        if (input >= filter->state - filter->slewLimit)
        {
            filter->state = input;
        }
    } else if (filter->state <= -filter->threshold)
    {
        if (input <= filter->state + filter->slewLimit)
        {
            filter->state = input;
        }
    } else
    {
        filter->state = input;
    }
    return filter->state;
}

// ======================== 陷波滤波器品质因数计算 ========================

/** 计算陷波滤波器品质因数Q
 *  Q = f0 / (f2 - f1)，其中 f2 = f0^2 / f1
 *  @param centerFreq 中心频率 f0 (Hz)
 *  @param cutoffFreq 截止频率 f1 (Hz)
 *  @return 品质因数 Q
 */
float filterGetNotchQ(float centerFreq, float cutoffFreq)
{
    return centerFreq * cutoffFreq / (centerFreq * centerFreq - cutoffFreq * cutoffFreq);
}

// ======================== 双二阶滤波器 (Biquad) ========================

/** 初始化双二阶低通滤波器（2阶Butterworth LPF） */
void biquadFilterInitLPF(BiquadFilter_t *filter, float _filterCallFreq, float _cutoffFreq)
{
    biquadFilterInit(filter, _filterCallFreq, _cutoffFreq, BIQUAD_Q, FILTER_LPF);
}

/** 初始化双二阶滤波器（通用）
 *  计算滤波器系数后清零历史样本
 */
void
biquadFilterInit(BiquadFilter_t *filter, float _filterCallFreq, float _cutoffFreq, float Q,
                 biquadFilterType_e filterType)
{
    biquadFilterUpdate(filter, _filterCallFreq, _cutoffFreq, Q, filterType);

    // zero initial samples
    filter->x1 = filter->x2 = 0;
    filter->y1 = filter->y2 = 0;
}

/** 更新双二阶滤波器系数
 *  基于双线性变换法(Bilinear Transform)从模拟滤波器设计数字滤波器
 *  模拟原型：H(s) = (b0*s² + b1*s + b2) / (s² + (ω/Q)*s + ω²)
 *  其中 ω = 2*π*f_cut
 */
void biquadFilterUpdate(BiquadFilter_t *filter, float _filterCallFreq, float _cutoffFreq, float Q,
                        biquadFilterType_e filterType)
{
    // 计算角频率 omega = 2*PI*f_cut / f_sample
    const float omega = 2.0f * M_PIf * _filterCallFreq * _cutoffFreq * 0.000001f;
    const float sn = sin_approx(omega);
    const float cs = cos_approx(omega);
    const float alpha = sn / (2.0f * Q);

    switch (filterType)
    {
        case FILTER_LPF:
            // 2nd order Butterworth (with Q=1/sqrt(2)) / Butterworth biquad section with Q
            // described in http://www.ti.com/lit/an/slaa447/slaa447.pdf
            filter->b1 = 1 - cs;
            filter->b0 = filter->b1 * 0.5f;
            filter->b2 = filter->b0;
            filter->a1 = -2 * cs;
            filter->a2 = 1 - alpha;
            break;
        case FILTER_NOTCH:
            filter->b0 = 1;
            filter->b1 = -2 * cs;
            filter->b2 = 1;
            filter->a1 = filter->b1;
            filter->a2 = 1 - alpha;
            break;
        case FILTER_BPF:
            filter->b0 = alpha;
            filter->b1 = 0;
            filter->b2 = -alpha;
            filter->a1 = -2 * cs;
            filter->a2 = 1 - alpha;
            break;
    }

    const float a0 = 1 + alpha;

    // 用a0归一化所有系数，确保a0=1
    filter->b0 /= a0;
    filter->b1 /= a0;
    filter->b2 /= a0;
    filter->a1 /= a0;
    filter->a2 /= a0;
}

/** 更新双二阶低通滤波器系数 */
void biquadFilterUpdateLPF(BiquadFilter_t *filter, float filterFreq, float refreshRate)
{
    biquadFilterUpdate(filter, filterFreq, refreshRate, BIQUAD_Q, FILTER_LPF);
}

/** 双二阶滤波器直接I型实现 (DF1)
 *  y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 *  精度略低于DF2，但支持动态系数更新
 */
float biquadFilterApplyDF1(BiquadFilter_t *filter, float input)
{
    /* compute result */
    const float result =
        filter->b0 * input + filter->b1 * filter->x1 + filter->b2 * filter->x2 - filter->a1 * filter->y1 -
        filter->a2 * filter->y2;

    /* shift x1 to x2, input to x1 */
    filter->x2 = filter->x1;
    filter->x1 = input;

    /* shift y1 to y2, result to y1 */
    filter->y2 = filter->y1;
    filter->y1 = result;

    return result;
}

/** 双二阶滤波器直接II型实现 (DF2)
 *  精度更高，但需要固定系数（动态更新系数时会在状态变量中产生跳变）
 *  y[n] = b0*x[n] + s1[n-1]
 *  s1[n] = b1*x[n] - a1*y[n] + s2[n-1]
 *  s2[n] = b2*x[n] - a2*y[n]
 */
float biquadFilterApply(BiquadFilter_t *filter, float input)
{
    const float result = filter->b0 * input + filter->x1;
    filter->x1 = filter->b1 * input - filter->a1 * result + filter->x2;
    filter->x2 = filter->b2 * input - filter->a2 * result;
    return result;
}

// ======================== 滞后移动平均滤波器 ========================

/** 初始化滞后移动平均滤波器
 *  使用外部提供的环形缓冲区，初始值为0
 */
void laggedMovingAverageInit(laggedMovingAverage_t *filter, uint16_t windowSize, float *buf)
{
    filter->movingWindowIndex = 0;
    filter->windowSize = windowSize;
    filter->buf = buf;
    filter->movingSum = 0;
    memset(filter->buf, 0, windowSize * sizeof(float));
    filter->primed = false;
}

/** 更新滞后移动平均滤波器
 *  sum = sum - oldest + new，均值 = sum / 有效样本数
 *  在缓冲区填满前，使用实际样本数计算均值
 */
float laggedMovingAverageUpdate(laggedMovingAverage_t *filter, float input)
{
    filter->movingSum -= filter->buf[filter->movingWindowIndex];
    filter->buf[filter->movingWindowIndex] = input;
    filter->movingSum += input;

    if (++filter->movingWindowIndex == filter->windowSize)
    {
        filter->movingWindowIndex = 0;
        filter->primed = true;
    }

    const uint16_t denom = filter->primed ? filter->windowSize : filter->movingWindowIndex;
    return filter->movingSum / denom;
}
