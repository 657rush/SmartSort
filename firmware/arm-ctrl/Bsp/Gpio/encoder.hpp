/**
 * @file encoder.hpp
 * @brief 增量式编码器驱动 - 通过定时器编码器模式读取位置和角度
 *
 * 使用STM32定时器的编码器模式（Encoder Mode）读取AB相正交编码器信号。
 * 支持多圈计数和正反转配置。
 */

#ifndef REF_STM32F4_ENCODER_HPP
#define REF_STM32F4_ENCODER_HPP

#include <fibre/protocol.hpp>
#include "tim.h"

/**
 * @brief 编码器驱动类
 *
 * 通过定时器编码器模式读取增量式编码器的位置信息。
 * 提供圈数计数（软溢出处理）、角度计算和协议通信接口。
 */
class Encoder
{
private:
    const float RAD_TO_DEG = 57.295777754771045f;   /**< 弧度转角度常数 */

    TIM_HandleTypeDef *htim;    /**< 定时器句柄 */

public:
    /**
     * @brief 构造函数
     * @param _htim 定时器句柄
     * @param _cpr 编码器每圈脉冲数（CPR），默认4096
     * @param _inverse 是否反转计数方向，默认false
     */
    explicit Encoder(TIM_HandleTypeDef *_htim, uint16_t _cpr = 4096, bool _inverse = false);

    /**
     * @brief 启动编码器
     *
     * 清零圈数计数器，启动定时器编码器模式并开启中断。
     */
    void Start();

    /**
     * @brief 获取编码器累计脉冲数
     *
     * 将16位计数器值与软件圈数计数器组合，得到64位累计值。
     * 当_inverse为true时返回负值。
     *
     * @return 累计脉冲数（支持正反转）
     */
    int64_t GetCount();

    /**
     * @brief 获取当前角度（圈数）
     * @param _useRAD 是否返回弧度值，false则返回圈数值（0~N圈），默认false
     * @return 角度值（圈数或弧度）
     */
    float GetAngle(bool _useRAD = false);

    /** @brief 编码器配置结构体 */
    struct Config_t
    {
        uint16_t cpr;       /**< 每圈脉冲数（Cycles Per Revolution） */
        bool inverse;       /**< 是否反转计数方向 */
    };

    /**
     * @brief 构建通信协议定义
     *
     * 提供可远程访问的属性（config）和函数（get_count, get_angle）。
     */
    auto MakeProtocolDefinitions()
    {
        return make_protocol_member_list(
            make_protocol_object("config",
                                 make_protocol_property("cpr", &config.cpr),
                                 make_protocol_property("inverse", &config.inverse)
            ),
            make_protocol_function("get_count", *this, &Encoder::GetCount),
            make_protocol_function("get_angle", *this, &Encoder::GetAngle, "use_rad")
        );
    }

    Config_t config;    /**< 编码器配置 */
};

#endif //REF_STM32F4_ENCODER_HPP
