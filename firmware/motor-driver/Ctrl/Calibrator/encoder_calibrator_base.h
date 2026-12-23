/**
  ******************************************************************************
  * @file    encoder_calibrator_base.h
  * @brief   编码器校准器基类头文件
  * @details 实现磁编码器（如MT6816）的自动校准功能，生成校准查找表
  ******************************************************************************
  */

#ifndef STEPPER_MOTOR_DRIVER_ENCODER_CALIBRATOR_BASE_H
#define STEPPER_MOTOR_DRIVER_ENCODER_CALIBRATOR_BASE_H

#include "motor_constants.h"
#include "motor.h"

/**
  * @brief 校准器错误码枚举
  * @details 定义校准过程中可能出现的错误类型
  */
typedef enum
{
    CALI_NO_ERROR = 0x00,              /**< 无错误 */
    CALI_ERROR_AVERAGE_DIR,            /**< 平均数据方向错误 */
    CALI_ERROR_AVERAGE_CONTINUTY,      /**< 平均数据连续性错误 */
    CALI_ERROR_PHASE_STEP,             /**< 相位步进错误 */
    CALI_ERROR_ANALYSIS_QUANTITY,      /**< 分析数据量错误 */
} Calibrator_Error_t;

/**
  * @brief 校准器状态机枚举
  * @details 定义校准流程的各个阶段
  */
typedef enum
{
    CALI_DISABLE = 0x00,               /**< 禁用状态（空闲） */
    CALI_FORWARD_PREPARE,              /**< 正向准备阶段（找零点） */
    CALI_FORWARD_MEASURE,              /**< 正向测量阶段 */
    CALI_BACKWARD_RETURN,              /**< 反向返回阶段 */
    CALI_BACKWARD_GAP_DISMISS,         /**< 消除间隙阶段 */
    CALI_BACKWARD_MEASURE,             /**< 反向测量阶段 */
    CALI_CALCULATING,                  /**< 计算阶段（生成查找表） */
} Calibrator_State_t;

/**
  * @class EncoderCalibratorBase
  * @brief 编码器校准器基类
  * @details 实现编码器自动校准流程，生成校准查找表存储到Flash
  *
  * 校准原理：
  * 1. 正向旋转电机一圈，记录每个机械步进位置的编码器原始角度
  * 2. 反向旋转电机一圈，同样记录编码器角度
  * 3. 对正反向数据取平均，消除机械间隙影响
  * 4. 检测编码器零点位置和步进相位
  * 5. 生成校准查找表：原始角度 -> 校准后角度
  *
  * 关键参数：
  * - MOTOR_ONE_CIRCLE_HARD_STEPS: 电机一圈的机械步数（1.8度步进电机=200步）
  * - SAMPLE_COUNTS_PER_STEP: 每步采样次数（用于平均降噪）
  */
class EncoderCalibratorBase
{
public:
    /** @brief 电机一圈的机械步数（1.8度步进电机为200） */
    static const int32_t MOTOR_ONE_CIRCLE_HARD_STEPS = 200;

    /** @brief 每步采样次数（用于平均降噪） */
    static const uint8_t SAMPLE_COUNTS_PER_STEP = 16;

    /** @brief 自动校准速度（粗调） */
    static const uint8_t AUTO_CALIB_SPEED = 2;

    /** @brief 精细校准速度（精调） */
    static const uint8_t FINE_TUNE_CALIB_SPEED = 1;

    /**
     * @brief 构造函数
     * @param _motor 电机对象指针
     */
    explicit EncoderCalibratorBase(Motor* _motor)
    {
        motor = _motor;

        isTriggered = false;
        errorCode = CALI_NO_ERROR;
        state = CALI_DISABLE;
        goPosition = 0;
        rcdX = 0;
        rcdY = 0;
        resultNum = 0;
    }

    /** @brief 校准触发标志（设置为true启动校准） */
    bool isTriggered;

    /**
     * @brief 20kHz中断回调函数
     * @details 执行校准状态机，控制电机运动和数据采集
     */
    void Tick20kHz();

    /**
     * @brief 主循环回调函数
     * @details 在校准完成后计算校准数据并写入Flash
     */
    void TickMainLoop();

    /**
     * @brief 速度控制模式
     * @details 简单的速度控制，用于手动校准
     */
    void VelocityControl();

private:
    /** @brief 电机对象指针 */
    Motor* motor;

    /** @brief 当前错误码 */
    Calibrator_Error_t errorCode;

    /** @brief 当前校准状态 */
    Calibrator_State_t state;

    /** @brief 当前目标位置 */
    uint32_t goPosition;

    /** @brief 运动方向（true=正向，false=反向） */
    bool goDirection;

    /** @brief 当前采样计数 */
    uint16_t sampleCount = 0;

    /** @brief 单次步进的原始采样数据缓存 */
    uint16_t sampleDataRaw[SAMPLE_COUNTS_PER_STEP]{};

    /** @brief 正向测量的平均数据（每步一个值） */
    uint16_t sampleDataAverageForward[MOTOR_ONE_CIRCLE_HARD_STEPS + 1]{};

    /** @brief 反向测量的平均数据（每步一个值） */
    uint16_t sampleDataAverageBackward[MOTOR_ONE_CIRCLE_HARD_STEPS + 1]{};

    /** @brief 记录的零点位置（X坐标） */
    int32_t rcdX, rcdY;

    /** @brief 生成的校准数据数量 */
    uint32_t resultNum;

    /**
     * @brief 校准数据校验
     * @details 检查采样数据的连续性、方向和相位正确性
     */
    void CalibrationDataCheck();

    /**
     * @brief 环形模运算
     * @param _a 被除数
     * @param _b 模数
     * @return (_a + _b) % _b，确保结果非负
     */
    static uint32_t CycleMod(uint32_t _a, uint32_t _b);

    /**
     * @brief 环形减法
     * @param _a 被减数
     * @param _b 减数
     * @param _cyc 周期
     * @return 在环形空间中的差值（考虑回绕）
     */
    static int32_t CycleSubtract(int32_t _a, int32_t _b, int32_t _cyc);

    /**
     * @brief 环形平均值
     * @param _a 值1
     * @param _b 值2
     * @param _cyc 周期
     * @return 在环形空间中的平均值（考虑回绕）
     */
    static int32_t CycleAverage(int32_t _a, int32_t _b, int32_t _cyc);

    /**
     * @brief 环形数据平均值
     * @param _data 数据数组
     * @param _length 数据长度
     * @param _cyc 周期
     * @return 考虑环形回绕的平均值
     */
    static int32_t CycleDataAverage(const uint16_t* _data, uint16_t _length, int32_t _cyc);

    // ========== 平台相关虚函数（子类实现） ==========

    /**
     * @brief 开始写入Flash
     * @details 子类实现Flash写入前的准备工作
     */
    virtual void BeginWriteFlash() = 0;

    /**
     * @brief 结束写入Flash
     * @details 子类实现Flash写入后的收尾工作
     */
    virtual void EndWriteFlash() = 0;

    /**
     * @brief 清除Flash数据
     * @details 子类实现擦除Flash扇区
     */
    virtual void ClearFlash() = 0;

    /**
     * @brief 追加写入16位数据到Flash
     * @param _data 要写入的16位数据
     * @details 子类实现实际的Flash写入操作
     */
    virtual void WriteFlash16bitsAppend(uint16_t _data) = 0;
};

#endif //STEPPER_MOTOR_DRIVER_ENCODER_CALIBRATOR_BASE_H