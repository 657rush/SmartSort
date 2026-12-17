#ifndef __FILTER_H
#define __FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

/** 滤波器结构体前向声明 */
struct filter_s;
typedef struct filter_s filter_t;

/** 一阶低通滤波器结构体 (PT1)
 *  state: 滤波器当前输出状态
 *  k: 滤波器增益系数
 */
typedef struct pt1Filter_s
{
    float state;
    float k;
} pt1Filter_t;

/** 二阶低通滤波器结构体 (PT2)
 *  state: 第二级输出状态
 *  state1: 第一级输出状态
 *  k: 滤波器增益系数
 */
typedef struct pt2Filter_s
{
    float state;
    float state1;
    float k;
} pt2Filter_t;

/** 三阶低通滤波器结构体 (PT3)
 *  state: 第三级输出状态
 *  state1: 第一级输出状态
 *  state2: 第二级输出状态
 *  k: 滤波器增益系数
 */
typedef struct pt3Filter_s
{
    float state;
    float state1;
    float state2;
    float k;
} pt3Filter_t;

/** 斜率限制滤波器（Slew Filter）
 *  state: 当前输出状态
 *  slewLimit: 斜率限制值
 *  threshold: 阈值，超过此值才启用斜率限制
 */
typedef struct slewFilter_s
{
    float state;
    float slewLimit;
    float threshold;
} slewFilter_t;

/** 双二阶滤波器结构体 (Biquad)
 *  支持低通(LPF)、带通(BPF)、陷波(Notch)等多种滤波器类型
 *  b0,b1,b2: 前馈系数（分子）
 *  a1,a2: 反馈系数（分母，a0归一化为1）
 *  x1,x2: 输入历史值
 *  y1,y2: 输出历史值
 */
typedef struct biquadFilter_s
{
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
} BiquadFilter_t;

/** 滞后移动平均滤波器结构体
 *  使用环形缓冲区实现高效移动平均
 */
typedef struct laggedMovingAverage_s
{
    uint16_t movingWindowIndex;  ///< 环形缓冲区当前索引
    uint16_t windowSize;         ///< 窗口大小
    float movingSum;             ///< 当前窗口内所有值的和
    float *buf;                  ///< 环形缓冲区指针
    uint8_t primed;              ///< 缓冲区是否已填满（首次填充完成标志）
} laggedMovingAverage_t;

/** 低通滤波器类型枚举 */
typedef enum
{
    FILTER_PT1 = 0,   ///< 一阶低通滤波器
    FILTER_BIQUAD,    ///< 双二阶滤波器
    FILTER_PT2,       ///< 二阶低通滤波器
    FILTER_PT3,       ///< 三阶低通滤波器
} lowpassFilterType_e;

/** 双二阶滤波器类型枚举 */
typedef enum
{
    FILTER_LPF,    ///< 低通滤波器（2阶Butterworth）
    FILTER_NOTCH,  ///< 陷波滤波器
    FILTER_BPF,    ///< 带通滤波器
} biquadFilterType_e;

/** 滤波器应用函数指针类型 */
typedef float (*filterApplyFnPtr)(filter_t *filter, float input);

/** 空滤波器：直接返回输入值，不做任何处理
 *  @param filter 滤波器指针（未使用）
 *  @param input 输入值
 *  @return 原样返回输入值
 */
float nullFilterApply(filter_t *filter, float input);

/** 初始化双二阶低通滤波器（Butterworth LPF）
 *  @param filter 滤波器结构体指针
 *  @param _filterCallFreq 滤波器调用频率(Hz)
 *  @param _cutoffFreq 截止频率(Hz)
 */
void biquadFilterInitLPF(BiquadFilter_t *filter, float _filterCallFreq, float _cutoffFreq);

/** 初始化双二阶滤波器（通用）
 *  @param filter 滤波器结构体指针
 *  @param _filterCallFreq 滤波器调用频率(Hz)
 *  @param _cutoffFreq 截止频率(Hz)
 *  @param Q 品质因数
 *  @param filterType 滤波器类型(LPF/NOTCH/BPF)
 */
void biquadFilterInit(BiquadFilter_t *filter, float _filterCallFreq, float _cutoffFreq, float Q,
                      biquadFilterType_e filterType);

/** 更新双二阶滤波器系数
 *  @param filter 滤波器结构体指针
 *  @param _filterCallFreq 新的滤波器调用频率(Hz)
 *  @param _cutoffFreq 新的截止频率(Hz)
 *  @param Q 品质因数
 *  @param filterType 滤波器类型
 */
void biquadFilterUpdate(BiquadFilter_t *filter,float _filterCallFreq, float _cutoffFreq, float Q,
                        biquadFilterType_e filterType);

/** 更新双二阶低通滤波器系数
 *  @param filter 滤波器结构体指针
 *  @param filterFreq 滤波器调用频率(Hz)
 *  @param refreshRate 截止频率(Hz)
 */
void biquadFilterUpdateLPF(BiquadFilter_t *filter, float filterFreq, float refreshRate);

/** 双二阶滤波器直接I型实现（精度略低但支持动态系数更新）
 *  @param filter 滤波器结构体指针
 *  @param input 输入样本
 *  @return 滤波后的输出值
 */
float biquadFilterApplyDF1(BiquadFilter_t *filter, float input);

/** 双二阶滤波器直接II型实现（精度更高，用于固定系数）
 *  @param filter 滤波器结构体指针
 *  @param input 输入样本
 *  @return 滤波后的输出值
 */
float biquadFilterApply(BiquadFilter_t *filter, float input);

/** 计算陷波滤波器的品质因数Q
 *  Q = f0 / (f2 - f1)，其中 f2 = f0^2 / f1
 *  @param centerFreq 中心频率(Hz)
 *  @param cutoffFreq 截止频率(Hz)
 *  @return 品质因数Q
 */
float filterGetNotchQ(float centerFreq, float cutoffFreq);

/** 初始化滞后移动平均滤波器
 *  @param filter 滤波器结构体指针
 *  @param windowSize 窗口大小
 *  @param buf 外部提供的环形缓冲区
 */
void laggedMovingAverageInit(laggedMovingAverage_t *filter, uint16_t windowSize, float *buf);

/** 更新滞后移动平均滤波器
 *  @param filter 滤波器结构体指针
 *  @param input 输入样本
 *  @return 移动平均值
 */
float laggedMovingAverageUpdate(laggedMovingAverage_t *filter, float input);

/** 计算一阶低通滤波器增益系数
 *  @param f_cut 截止频率(Hz)
 *  @param dT 采样周期(秒)
 *  @return 增益系数 k = dT / (RC + dT)
 */
float pt1FilterGain(float f_cut, float dT);

/** 初始化一阶低通滤波器
 *  @param filter 滤波器结构体指针
 *  @param k 增益系数
 */
void pt1FilterInit(pt1Filter_t *filter, float k);

/** 更新一阶低通滤波器截止频率
 *  @param filter 滤波器结构体指针
 *  @param k 新的增益系数
 */
void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k);

/** 一阶低通滤波器应用
 *  @param filter 滤波器结构体指针
 *  @param input 输入样本
 *  @return 滤波后的输出值
 */
float pt1FilterApply(pt1Filter_t *filter, float input);

/** 计算二阶低通滤波器增益系数
 *  @param f_cut 截止频率(Hz)
 *  @param dT 采样周期(秒)
 *  @return 增益系数
 */
float pt2FilterGain(float f_cut, float dT);

/** 初始化二阶低通滤波器
 *  @param filter 滤波器结构体指针
 *  @param k 增益系数
 */
void pt2FilterInit(pt2Filter_t *filter, float k);

/** 更新二阶低通滤波器截止频率
 *  @param filter 滤波器结构体指针
 *  @param k 新的增益系数
 */
void pt2FilterUpdateCutoff(pt2Filter_t *filter, float k);

/** 二阶低通滤波器应用
 *  @param filter 滤波器结构体指针
 *  @param input 输入样本
 *  @return 滤波后的输出值
 */
float pt2FilterApply(pt2Filter_t *filter, float input);

/** 计算三阶低通滤波器增益系数
 *  @param f_cut 截止频率(Hz)
 *  @param dT 采样周期(秒)
 *  @return 增益系数
 */
float pt3FilterGain(float f_cut, float dT);

/** 初始化三阶低通滤波器
 *  @param filter 滤波器结构体指针
 *  @param k 增益系数
 */
void pt3FilterInit(pt3Filter_t *filter, float k);

/** 更新三阶低通滤波器截止频率
 *  @param filter 滤波器结构体指针
 *  @param k 新的增益系数
 */
void pt3FilterUpdateCutoff(pt3Filter_t *filter, float k);

/** 三阶低通滤波器应用
 *  @param filter 滤波器结构体指针
 *  @param input 输入样本
 *  @return 滤波后的输出值
 */
float pt3FilterApply(pt3Filter_t *filter, float input);

/** 初始化斜率限制滤波器
 *  @param filter 滤波器结构体指针
 *  @param slewLimit 斜率限制值
 *  @param threshold 阈值
 */
void slewFilterInit(slewFilter_t *filter, float slewLimit, float threshold);

/** 斜率限制滤波器应用
 *  @param filter 滤波器结构体指针
 *  @param input 输入样本
 *  @return 限制后的输出值
 */
float slewFilterApply(slewFilter_t *filter, float input);


#ifdef __cplusplus
}
#endif
#endif
