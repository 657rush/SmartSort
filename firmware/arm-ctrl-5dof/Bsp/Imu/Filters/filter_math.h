#ifndef __MATHS_H
#define __MATHS_H
#ifdef __cplusplus
extern "C" {
#endif

/** 平方宏：计算 (x) * (x) */
#ifndef sq
#define sq(x) ((x)*(x))
#endif
/** 立方宏：计算 (x) * (x) * (x) */
#define power3(x) ((x)*(x)*(x))

// Undefine this for use libc sinf/cosf. Keep this defined to use fast sin/cos approximations
//#define FAST_MATH             // order 9 approximation
#define VERY_FAST_MATH        // order 7 approximation

// Use floating point M_PI instead explicitly.
/** 浮点 PI 常量 */
#define M_PIf       3.14159265358979323846f
/** 浮点欧拉常数 e */
#define M_EULERf    2.71828182845904523536f

/** 角度转弧度系数：PI/180 */
#define RAD    (M_PIf / 180.0f)
/** 角度转十分之一度 */
#define DEGREES_TO_DECIDEGREES(angle) ((angle) * 10)
/** 十分之一度转角度 */
#define DECIDEGREES_TO_DEGREES(angle) ((angle) / 10)
/** 十分之一度转弧度 */
#define DECIDEGREES_TO_RADIANS(angle) ((angle) / 10.0f * 0.0174532925f)
/** 角度转弧度 */
#define DEGREES_TO_RADIANS(angle) ((angle) * 0.0174532925f)

/** 厘米/秒 转 公里/小时 */
#define CM_S_TO_KM_H(centimetersPerSecond) ((centimetersPerSecond) * 36 / 1000)
/** 厘米/秒 转 英里/小时 */
#define CM_S_TO_MPH(centimetersPerSecond) ((centimetersPerSecond) * 10000 / 5080 / 88)

/** 取最小值 */
#define MIN(a, b) \
  __extension__ ({ __typeof__ (a) _a = (a); \
  __typeof__ (b) _b = (b); \
  _a < _b ? _a : _b; })
/** 取最大值 */
#define MAX(a, b) \
  __extension__ ({ __typeof__ (a) _a = (a); \
  __typeof__ (b) _b = (b); \
  _a > _b ? _a : _b; })
/** 取绝对值 */
#define ABS(x) \
  __extension__ ({ __typeof__ (x) _x = (x); \
  _x > 0 ? _x : -_x; })

/** Q12定点数位移常量 */
#define Q12 (1 << 12)

/** 频率(Hz)转时间间隔(秒) */
#define HZ_TO_INTERVAL(x) (1.0f / (x))
/** 频率(Hz)转时间间隔(微秒) */
#define HZ_TO_INTERVAL_US(x) (1000000 / (x))

/** Q12定点数类型 */
typedef int32_t fix12_t;

/** 标准差计算结构体，使用Welford在线算法 */
typedef struct stdev_s
{
    float m_oldM, m_newM, m_oldS, m_newS;
    int m_n;
} stdev_t;

// Floating point 3 vector.
/** 浮点三维向量结构体 */
typedef struct fp_vector
{
    float X;
    float Y;
    float Z;
} t_fp_vector_def;

/** 浮点三维向量联合体，支持按数组或按名称访问 */
typedef union u_fp_vector
{
    float A[3];
    t_fp_vector_def V;
} t_fp_vector;

// Floating point Euler angles.
// Be carefull, could be either of degrees or radians.
/** 浮点欧拉角结构体（注意：单位可能是度或弧度） */
typedef struct fp_angles
{
    float roll;
    float pitch;
    float yaw;
} fp_angles_def;

/** 浮点欧拉角联合体，支持按数组或按名称访问 */
typedef union
{
    float raw[3];
    fp_angles_def angles;
} fp_angles_t;

/** 3x3浮点旋转矩阵 */
typedef struct fp_rotationMatrix_s
{
    float m[3][3];              // matrix
} fp_rotationMatrix_t;

/** 计算最大公约数
 *  @param num 数值1
 *  @param denom 数值2
 *  @return 最大公约数
 */
int gcd(int num, int denom);

/** 对32位整数应用死区
 *  @param value 输入值
 *  @param deadband 死区宽度
 *  @return 死区处理后的值，绝对值小于死区则返回0
 */
int32_t applyDeadband(int32_t value, int32_t deadband);

/** 对浮点数应用死区
 *  @param value 输入值
 *  @param deadband 死区宽度
 *  @return 死区处理后的值，绝对值小于死区则返回0
 */
float fapplyDeadband(float value, float deadband);

/** 清零标准差计算器
 *  @param dev 标准差结构体指针
 */
void devClear(stdev_t *dev);

/** 向标准差计算器推送新样本
 *  @param dev 标准差结构体指针
 *  @param x 新样本值
 */
void devPush(stdev_t *dev, float x);

/** 获取当前方差
 *  @param dev 标准差结构体指针
 *  @return 方差值
 */
float devVariance(stdev_t *dev);

/** 获取当前标准差
 *  @param dev 标准差结构体指针
 *  @return 标准差值
 */
float devStandardDeviation(stdev_t *dev);

/** 十分之一度转角度的弧度值
 *  @param degrees 十分之一度值
 *  @return 弧度值
 */
float degreesToRadians(int16_t degrees);

/** 整数线性映射
 *  @param x 输入值
 *  @param srcFrom 源范围最小值
 *  @param srcTo 源范围最大值
 *  @param destFrom 目标范围最小值
 *  @param destTo 目标范围最大值
 *  @return 映射后的值
 */
int scaleRange(int x, int srcFrom, int srcTo, int destFrom, int destTo);

/** 浮点数线性映射
 *  @param x 输入值
 *  @param srcFrom 源范围最小值
 *  @param srcTo 源范围最大值
 *  @param destFrom 目标范围最小值
 *  @param destTo 目标范围最大值
 *  @return 映射后的值
 */
float scaleRangef(float x, float srcFrom, float srcTo, float destFrom, float destTo);

/** 快速3点中值滤波(32位整数)
 *  @param v 输入数组(3个元素)
 *  @return 中值
 */
int32_t quickMedianFilter3(int32_t *v);

/** 快速5点中值滤波(32位整数)
 *  @param v 输入数组(5个元素)
 *  @return 中值
 */
int32_t quickMedianFilter5(int32_t *v);

/** 快速7点中值滤波(32位整数)
 *  @param v 输入数组(7个元素)
 *  @return 中值
 */
int32_t quickMedianFilter7(int32_t *v);

/** 快速9点中值滤波(32位整数)
 *  @param v 输入数组(9个元素)
 *  @return 中值
 */
int32_t quickMedianFilter9(int32_t *v);

/** 快速3点中值滤波(浮点)
 *  @param v 输入数组(3个元素)
 *  @return 中值
 */
float quickMedianFilter3f(float *v);

/** 快速5点中值滤波(浮点)
 *  @param v 输入数组(5个元素)
 *  @return 中值
 */
float quickMedianFilter5f(float *v);

/** 快速7点中值滤波(浮点)
 *  @param v 输入数组(7个元素)
 *  @return 中值
 */
float quickMedianFilter7f(float *v);

/** 快速9点中值滤波(浮点)
 *  @param v 输入数组(9个元素)
 *  @return 中值
 */
float quickMedianFilter9f(float *v);

#if defined(FAST_MATH) || defined(VERY_FAST_MATH)

/** 快速正弦近似（多项式逼近）
 *  @param x 输入角度（弧度）
 *  @return sin(x) 近似值
 */
float sin_approx(float x);

/** 快速余弦近似（多项式逼近）
 *  @param x 输入角度（弧度）
 *  @return cos(x) 近似值
 */
float cos_approx(float x);

/** 快速反正切近似（多项式逼近）
 *  @param y Y分量
 *  @param x X分量
 *  @return atan2(y,x) 近似值
 */
float atan2_approx(float y, float x);

/** 快速反余弦近似（多项式逼近）
 *  @param x 输入值 [-1, 1]
 *  @return acos(x) 近似值
 */
float acos_approx(float x);

/** 快速正切近似：tan(x) = sin(x)/cos(x) */
#define tan_approx(x)       (sin_approx(x) / cos_approx(x))

/** 快速指数近似
 *  @param val 输入值
 *  @return exp(val) 近似值
 */
float exp_approx(float val);

/** 快速自然对数近似
 *  @param val 输入值
 *  @return ln(val) 近似值
 */
float log_approx(float val);

/** 快速幂运算近似
 *  @param a 底数
 *  @param b 指数
 *  @return a^b 近似值
 */
float pow_approx(float a, float b);

#else
#define sin_approx(x)       sinf(x)
#define cos_approx(x)       cosf(x)
#define atan2_approx(y,x)   atan2f(y,x)
#define acos_approx(x)      acosf(x)
#define tan_approx(x)       tanf(x)
#define exp_approx(x)       expf(x)
#define log_approx(x)       logf(x)
#define pow_approx(a, b)    powf(b, a)
#endif

/** 数组逐元素减法：dest[i] = array1[i] - array2[i]
 *  @param dest 结果数组
 *  @param array1 被减数数组
 *  @param array2 减数数组
 *  @param count 数组元素个数
 */
void arraySubInt32(int32_t *dest, int32_t *array1, int32_t *array2, int count);

/** Q12定点数转百分比
 *  @param q Q12定点数
 *  @return 百分比值
 */
int16_t qPercent(fix12_t q);

/** Q12定点数乘法
 *  @param q Q12定点数
 *  @param input 整数输入
 *  @return 乘法结果
 */
int16_t qMultiply(fix12_t q, int16_t input);

/** 构造Q12定点数：num/den 的Q12表示
 *  @param num 分子
 *  @param den 分母
 *  @return Q12定点数
 */
fix12_t qConstruct(int16_t num, int16_t den);

/** 整数范围约束
 *  @param amt 输入值
 *  @param low 下限
 *  @param high 上限
 *  @return 约束后的值
 */
static inline int constrain(int amt, int low, int high)
{
    if (amt < low)
        return low;
    else if (amt > high)
        return high;
    else
        return amt;
}

/** 浮点数范围约束
 *  @param amt 输入值
 *  @param low 下限
 *  @param high 上限
 *  @return 约束后的值
 */
static inline float constrainf(float amt, float low, float high)
{
    if (amt < low)
        return low;
    else if (amt > high)
        return high;
    else
        return amt;
}

#ifdef __cplusplus
}
#endif
#endif