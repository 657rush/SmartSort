#include <stdint.h>
#include <math.h>

#include "filter_math.h"

#if defined(FAST_MATH) || defined(VERY_FAST_MATH)
#if defined(VERY_FAST_MATH)

// 快速三角函数多项式逼近系数
// 使用7阶Chebyshev多项式逼近，精度高、速度快
// sin_approx 最大绝对误差 = 2.305023e-06
// cos_approx 最大绝对误差 = 2.857298e-06
#define sinPolyCoef3 -1.666568107e-1f
#define sinPolyCoef5  8.312366210e-3f
#define sinPolyCoef7 -1.849218155e-4f
#define sinPolyCoef9  0
#else
// 9阶多项式逼近系数（更高精度版本）
#define sinPolyCoef3 -1.666665710e-1f
#define sinPolyCoef5  8.333017292e-3f
#define sinPolyCoef7 -1.980661520e-4f
#define sinPolyCoef9  2.600054768e-6f
#endif

/** 快速正弦近似函数
 *  使用多项式逼近计算sin(x)，先将输入角度规约到[-PI/2, PI/2]范围
 *  @param x 输入角度（弧度）
 *  @return sin(x) 近似值
 */
float sin_approx(float x)
{
    int32_t xint = x;
    if (xint < -32 || xint > 32) return 0.0f;                               // 输入异常时返回0
    while (x > M_PIf) x -= (2.0f * M_PIf);                                 // 将角度规约到[-PI, PI]
    while (x < -M_PIf) x += (2.0f * M_PIf);
    if (x > (0.5f * M_PIf)) x = (0.5f * M_PIf) - (x - (0.5f * M_PIf));   // 规约到[-90°, 90°]
    else if (x < -(0.5f * M_PIf)) x = -(0.5f * M_PIf) - ((0.5f * M_PIf) + x);
    float x2 = x * x;
    return x + x * x2 * (sinPolyCoef3 + x2 * (sinPolyCoef5 + x2 * (sinPolyCoef7 + x2 * sinPolyCoef9)));
}

/** 快速余弦近似函数，通过 sin(x + PI/2) 实现
 *  @param x 输入角度（弧度）
 *  @return cos(x) 近似值
 */
float cos_approx(float x)
{
    return sin_approx(x + (0.5f * M_PIf));
}

/** 快速反正切近似函数 atan2(y, x)
 *  使用有理多项式逼近，最大绝对误差 = 7.152557e-07 rad
 *  @param y Y分量
 *  @param x X分量
 *  @return atan2(y,x) 近似值（弧度）
 */
float atan2_approx(float y, float x)
{
#define atanPolyCoef1  3.14551665884836e-07f
#define atanPolyCoef2  0.99997356613987f
#define atanPolyCoef3  0.14744007058297684f
#define atanPolyCoef4  0.3099814292351353f
#define atanPolyCoef5  0.05030176425872175f
#define atanPolyCoef6  0.1471039133652469f
#define atanPolyCoef7  0.6444640676891548f

    float res, absX, absY;
    absX = fabsf(x);
    absY = fabsf(y);
    res = MAX(absX, absY);
    if (res) res = MIN(absX, absY) / res;
    else res = 0.0f;
    res =
        -((((atanPolyCoef5 * res - atanPolyCoef4) * res - atanPolyCoef3) * res - atanPolyCoef2) * res - atanPolyCoef1) /
        ((atanPolyCoef7 * res + atanPolyCoef6) * res + 1.0f);
    if (absY > absX) res = (M_PIf / 2.0f) - res;
    if (x < 0) res = M_PIf - res;
    if (y < 0) res = -res;
    return res;
}

/** 快速反余弦近似函数
 *  基于NVIDIA Cg手册的acos近似，最大绝对误差 = 6.760856e-05 rad
 *  @param x 输入值 [-1, 1]
 *  @return acos(x) 近似值（弧度）
 */
float acos_approx(float x)
{
    float xa = fabsf(x);
    float result = sqrtf(1.0f - xa) * (1.5707288f + xa * (-0.2121144f + xa * (0.0742610f + (-0.0187293f * xa))));
    if (x < 0.0f)
        return M_PIf - result;
    else
        return result;
}

#endif

/** 计算最大公约数（欧几里得算法）
 *  @param num 数值1
 *  @param denom 数值2
 *  @return 最大公约数
 */
int gcd(int num, int denom)
{
    if (denom == 0)
    {
        return num;
    }

    return gcd(denom, num % denom);
}

/** 对32位整数应用死区，消除小信号噪声
 *  @param value 输入值
 *  @param deadband 死区宽度
 *  @return 处理后的值
 */
int32_t applyDeadband(const int32_t value, const int32_t deadband)
{
    if (ABS(value) < deadband)
    {
        return 0;
    }

    return value >= 0 ? value - deadband : value + deadband;
}

/** 对浮点数应用死区
 *  @param value 输入值
 *  @param deadband 死区宽度
 *  @return 处理后的值
 */
float fapplyDeadband(const float value, const float deadband)
{
    if (fabsf(value) < deadband)
    {
        return 0;
    }

    return value >= 0 ? value - deadband : value + deadband;
}

/** 清零标准差计算器，重置所有状态
 *  @param dev 标准差结构体指针
 */
void devClear(stdev_t *dev)
{
    dev->m_n = 0;
}

/** 向标准差计算器推送新样本（Welford算法）
 *  @param dev 标准差结构体指针
 *  @param x 新样本值
 */
void devPush(stdev_t *dev, float x)
{
    dev->m_n++;
    if (dev->m_n == 1)
    {
        dev->m_oldM = dev->m_newM = x;
        dev->m_oldS = 0.0f;
    } else
    {
        dev->m_newM = dev->m_oldM + (x - dev->m_oldM) / dev->m_n;
        dev->m_newS = dev->m_oldS + (x - dev->m_oldM) * (x - dev->m_newM);
        dev->m_oldM = dev->m_newM;
        dev->m_oldS = dev->m_newS;
    }
}

/** 获取当前方差
 *  @param dev 标准差结构体指针
 *  @return 方差值
 */
float devVariance(stdev_t *dev)
{
    return ((dev->m_n > 1) ? dev->m_newS / (dev->m_n - 1) : 0.0f);
}

/** 获取当前标准差
 *  @param dev 标准差结构体指针
 *  @return 标准差值
 */
float devStandardDeviation(stdev_t *dev)
{
    return sqrtf(devVariance(dev));
}

/** 十分之一度转角度的弧度值
 *  @param degrees 十分之一度值
 *  @return 弧度值
 */
float degreesToRadians(int16_t degrees)
{
    return degrees * RAD;
}

/** 整数线性映射，将x从[srcFrom, srcTo]映射到[destFrom, destTo]
 *  @param x 输入值
 *  @param srcFrom 源范围下限
 *  @param srcTo 源范围上限
 *  @param destFrom 目标范围下限
 *  @param destTo 目标范围上限
 *  @return 映射后的值
 */
int scaleRange(int x, int srcFrom, int srcTo, int destFrom, int destTo)
{
    long int a = ((long int) destTo - (long int) destFrom) * ((long int) x - (long int) srcFrom);
    long int b = (long int) srcTo - (long int) srcFrom;
    return (a / b) + destFrom;
}

/** 浮点数线性映射
 *  @param x 输入值
 *  @param srcFrom 源范围下限
 *  @param srcTo 源范围上限
 *  @param destFrom 目标范围下限
 *  @param destTo 目标范围上限
 *  @return 映射后的值
 */
float scaleRangef(float x, float srcFrom, float srcTo, float destFrom, float destTo)
{
    float a = (destTo - destFrom) * (x - srcFrom);
    float b = srcTo - srcFrom;
    return (a / b) + destFrom;
}

// Quick median filter implementation
// (c) N. Devillard - 1998
// http://ndevilla.free.fr/median/median.pdf
/** 中值滤波排序宏（整数） */
#define QMF_SORT(a, b) { if ((a)>(b)) QMF_SWAP((a),(b)); }
/** 中值滤波交换宏（整数） */
#define QMF_SWAP(a, b) { int32_t temp=(a);(a)=(b);(b)=temp; }
/** 中值滤波数组拷贝宏（整数） */
#define QMF_COPY(p, v, n) { int32_t i; for (i=0; i<n; i++) p[i]=v[i]; }
/** 中值滤波排序宏（浮点） */
#define QMF_SORTF(a, b) { if ((a)>(b)) QMF_SWAPF((a),(b)); }
/** 中值滤波交换宏（浮点） */
#define QMF_SWAPF(a, b) { float temp=(a);(a)=(b);(b)=temp; }

/** 3点快速中值滤波（使用排序网络，无分支）
 *  @param v 输入数组(3个元素)
 *  @return 中值
 */
int32_t quickMedianFilter3(int32_t *v)
{
    int32_t p[3];
    QMF_COPY(p, v, 3);

    QMF_SORT(p[0], p[1]);
    QMF_SORT(p[1], p[2]);
    QMF_SORT(p[0], p[1]);
    return p[1];
}

/** 5点快速中值滤波（使用排序网络）
 *  @param v 输入数组(5个元素)
 *  @return 中值
 */
int32_t quickMedianFilter5(int32_t *v)
{
    int32_t p[5];
    QMF_COPY(p, v, 5);

    QMF_SORT(p[0], p[1]);
    QMF_SORT(p[3], p[4]);
    QMF_SORT(p[0], p[3]);
    QMF_SORT(p[1], p[4]);
    QMF_SORT(p[1], p[2]);
    QMF_SORT(p[2], p[3]);
    QMF_SORT(p[1], p[2]);
    return p[2];
}

/** 7点快速中值滤波（使用排序网络）
 *  @param v 输入数组(7个元素)
 *  @return 中值
 */
int32_t quickMedianFilter7(int32_t *v)
{
    int32_t p[7];
    QMF_COPY(p, v, 7);

    QMF_SORT(p[0], p[5]);
    QMF_SORT(p[0], p[3]);
    QMF_SORT(p[1], p[6]);
    QMF_SORT(p[2], p[4]);
    QMF_SORT(p[0], p[1]);
    QMF_SORT(p[3], p[5]);
    QMF_SORT(p[2], p[6]);
    QMF_SORT(p[2], p[3]);
    QMF_SORT(p[3], p[6]);
    QMF_SORT(p[4], p[5]);
    QMF_SORT(p[1], p[4]);
    QMF_SORT(p[1], p[3]);
    QMF_SORT(p[3], p[4]);
    return p[3];
}

/** 9点快速中值滤波（使用排序网络）
 *  @param v 输入数组(9个元素)
 *  @return 中值
 */
int32_t quickMedianFilter9(int32_t *v)
{
    int32_t p[9];
    QMF_COPY(p, v, 9);

    QMF_SORT(p[1], p[2]);
    QMF_SORT(p[4], p[5]);
    QMF_SORT(p[7], p[8]);
    QMF_SORT(p[0], p[1]);
    QMF_SORT(p[3], p[4]);
    QMF_SORT(p[6], p[7]);
    QMF_SORT(p[1], p[2]);
    QMF_SORT(p[4], p[5]);
    QMF_SORT(p[7], p[8]);
    QMF_SORT(p[0], p[3]);
    QMF_SORT(p[5], p[8]);
    QMF_SORT(p[4], p[7]);
    QMF_SORT(p[3], p[6]);
    QMF_SORT(p[1], p[4]);
    QMF_SORT(p[2], p[5]);
    QMF_SORT(p[4], p[7]);
    QMF_SORT(p[4], p[2]);
    QMF_SORT(p[6], p[4]);
    QMF_SORT(p[4], p[2]);
    return p[4];
}

/** 3点快速中值滤波（浮点版本）
 *  @param v 输入数组(3个元素)
 *  @return 中值
 */
float quickMedianFilter3f(float *v)
{
    float p[3];
    QMF_COPY(p, v, 3);

    QMF_SORTF(p[0], p[1]);
    QMF_SORTF(p[1], p[2]);
    QMF_SORTF(p[0], p[1]);
    return p[1];
}

/** 5点快速中值滤波（浮点版本）
 *  @param v 输入数组(5个元素)
 *  @return 中值
 */
float quickMedianFilter5f(float *v)
{
    float p[5];
    QMF_COPY(p, v, 5);

    QMF_SORTF(p[0], p[1]);
    QMF_SORTF(p[3], p[4]);
    QMF_SORTF(p[0], p[3]);
    QMF_SORTF(p[1], p[4]);
    QMF_SORTF(p[1], p[2]);
    QMF_SORTF(p[2], p[3]);
    QMF_SORTF(p[1], p[2]);
    return p[2];
}

/** 7点快速中值滤波（浮点版本）
 *  @param v 输入数组(7个元素)
 *  @return 中值
 */
float quickMedianFilter7f(float *v)
{
    float p[7];
    QMF_COPY(p, v, 7);

    QMF_SORTF(p[0], p[5]);
    QMF_SORTF(p[0], p[3]);
    QMF_SORTF(p[1], p[6]);
    QMF_SORTF(p[2], p[4]);
    QMF_SORTF(p[0], p[1]);
    QMF_SORTF(p[3], p[5]);
    QMF_SORTF(p[2], p[6]);
    QMF_SORTF(p[2], p[3]);
    QMF_SORTF(p[3], p[6]);
    QMF_SORTF(p[4], p[5]);
    QMF_SORTF(p[1], p[4]);
    QMF_SORTF(p[1], p[3]);
    QMF_SORTF(p[3], p[4]);
    return p[3];
}

/** 9点快速中值滤波（浮点版本）
 *  @param v 输入数组(9个元素)
 *  @return 中值
 */
float quickMedianFilter9f(float *v)
{
    float p[9];
    QMF_COPY(p, v, 9);

    QMF_SORTF(p[1], p[2]);
    QMF_SORTF(p[4], p[5]);
    QMF_SORTF(p[7], p[8]);
    QMF_SORTF(p[0], p[1]);
    QMF_SORTF(p[3], p[4]);
    QMF_SORTF(p[6], p[7]);
    QMF_SORTF(p[1], p[2]);
    QMF_SORTF(p[4], p[5]);
    QMF_SORTF(p[7], p[8]);
    QMF_SORTF(p[0], p[3]);
    QMF_SORTF(p[5], p[8]);
    QMF_SORTF(p[4], p[7]);
    QMF_SORTF(p[3], p[6]);
    QMF_SORTF(p[1], p[4]);
    QMF_SORTF(p[2], p[5]);
    QMF_SORTF(p[4], p[7]);
    QMF_SORTF(p[4], p[2]);
    QMF_SORTF(p[6], p[4]);
    QMF_SORTF(p[4], p[2]);
    return p[4];
}

/** 数组逐元素减法：dest[i] = array1[i] - array2[i]
 *  @param dest 结果数组
 *  @param array1 被减数数组
 *  @param array2 减数数组
 *  @param count 元素个数
 */
void arraySubInt32(int32_t *dest, int32_t *array1, int32_t *array2, int count)
{
    for (int i = 0; i < count; i++)
    {
        dest[i] = array1[i] - array2[i];
    }
}

/** Q12定点数转百分比
 *  @param q Q12定点数
 *  @return 百分比值
 */
int16_t qPercent(fix12_t q)
{
    return (100 * q) >> 12;
}

/** Q12定点数乘法
 *  @param q Q12定点数
 *  @param input 整数输入
 *  @return 乘法结果
 */
int16_t qMultiply(fix12_t q, int16_t input)
{
    return (input * q) >> 12;
}

/** 构造Q12定点数
 *  @param num 分子
 *  @param den 分母
 *  @return Q12定点数表示 (num/den << 12)
 */
fix12_t qConstruct(int16_t num, int16_t den)
{
    return (num << 12) / den;
}
