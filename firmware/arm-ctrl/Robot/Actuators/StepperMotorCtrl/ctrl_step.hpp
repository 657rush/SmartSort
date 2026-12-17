/**
 * @file ctrl_step.hpp
 * @brief 步进电机CAN总线控制类
 *
 * 通过CAN总线与步进电机驱动器通信，实现对步进电机的位置、速度、电流控制。
 * CAN协议使用11位标准ID，格式为 (nodeID << 7) | mode，8字节数据帧。
 *
 * 主要功能：
 * - 位置/速度/电流设定点控制
 * - 电机校准、使能、重启
 * - 角度换算（含减速比和方向反转）
 * - DCE（直接电流估计）PID参数配置
 * - 堵转保护、上电自启、EEPROM配置保存
 * - 通过fibre协议暴露为网络可访问属性/方法
 */

#ifndef DUMMY_CORE_FW_CTRL_STEP_HPP
#define DUMMY_CORE_FW_CTRL_STEP_HPP

#include "fibre/protocol.hpp"
#include "can.h"
#include "interface_can.hpp"

/** 步进电机CAN总线控制类
 *
 *  通过CAN总线与步进电机驱动器通信，封装了所有控制指令的CAN帧组装和发送。
 *  CAN协议帧格式：
 *  - StdId: (nodeID << 7) | mode，其中mode为功能码(0x01-0x7F)
 *  - Data: 8字节，根据mode不同格式不同（float或int32的二进制表示）
 *  - Data[4] = 1 表示需要保存到驱动器EEPROM
 */
class CtrlStepMotor
{
public:
    /** 电机运行状态 */
    enum State
    {
        RUNNING,  ///< 正在运行中
        FINISH,   ///< 已完成目标位置
        STOP      ///< 已停止
    };

    /** 电机每转微步数 = 200整步/转 × 256微步/整步 = 51200
     *  200: 标准1.8°步进电机每转整步数
     *  256: 驱动器微步细分倍数
     *  驱动器固件在位置环控制中使用此值进行圈数→微步换算
     */
    const uint32_t CTRL_CIRCLE_COUNT = 200 * 256;

    /** 构造函数
     *  @param _hcan CAN总线句柄指针
     *  @param _id CAN节点ID（每台驱动器唯一）
     *  @param _inverse 是否反转电机方向，默认false
     *  @param _reduction 减速比，默认1（直驱）
     *  @param _angleLimitMin 最小角度限制（度），默认-180
     *  @param _angleLimitMax 最大角度限制（度），默认180
     */
    CtrlStepMotor(CAN_HandleTypeDef* _hcan, uint8_t _id, bool _inverse = false, uint8_t _reduction = 1,
                  float _angleLimitMin = -180, float _angleLimitMax = 180);

    uint8_t nodeID;             ///< CAN节点ID
    float angle = 0;            ///< 当前角度（度），由UpdateAngleCallback更新
    float angleLimitMax;        ///< 最大角度限制
    float angleLimitMin;        ///< 最小角度限制
    uint32_t temperature = 0.0; ///< 驱动器温度
    bool inverseDirection;      ///< 是否反转方向
    uint8_t reduction;          ///< 减速比（电机转数/输出转数）
    State state = STOP;         ///< 当前运行状态

    // ======================== 在线状态（由CAN-RX回调写入，主任务读取） ========================
    volatile uint32_t lastRxTick = 0;  ///< 最后一次收到该电机回包的时间戳（ms，HAL_GetTick）
    volatile bool     isOnline   = false; ///< 在线状态：true=最近回过包，false=超时未回
    volatile uint32_t rxErrorCount = 0;   ///< 累计 RX 错误计数（CRC/格式错误等，备用）
    volatile uint32_t jointRevision = 0;  ///< ISR 样本序号，数据从 rawPos 发布
    volatile float rawPos = 0;             ///< 最近一帧 0x23 的原始位置（电机转数）
    uint32_t publishedRevision = 0;        ///< 仅任务读写
    CanTxResult lastCommandResult = CAN_TX_ERROR;
    volatile float lastCurrent = 0;        ///< 0x21 最近本次节点的电流回包
    volatile uint32_t currentRevision = 0; ///< 每次新的 0x21 回包递增

    // ======================== 角度控制 ========================

    /** 设置目标角度（度）
     *  自动转换为电机步数并考虑减速比和方向反转
     *  @param _angle 目标角度（度）
     */
    bool SetAngle(float _angle);

    /** 设置目标角度并限制最大速度
     *  @param _angle 目标角度（度）
     *  @param _vel 最大速度限制
     */
    bool SetAngleWithVelocityLimit(float _angle, float _vel);

    // ======================== CAN控制指令 ========================

    /** 使能/失能电机
     *  @param _enable true=使能，false=失能
     */
    CanTxResult SendCommand(uint8_t mode, uint32_t value, bool commit = false);
    bool SetEnable(bool _enable);

    /** 设置温度保护使能
     *  @param _enable true=使能温度保护
     */
    bool SetEnableTemp(bool _enable);

    /** 执行电机校准（寻找零位） */
    bool DoCalibration();

    /** 设置电流设定点（电流环模式）
     *  @param _val 电流设定值
     */
    bool SetCurrentSetPoint(float _val);

    /** 设置速度设定点（速度环模式）
     *  @param _val 速度设定值
     */
    bool SetVelocitySetPoint(float _val);

    /** 设置位置设定点（位置环模式）
     *  @param _val 位置设定值（电机步数）
     */
    bool SetPositionSetPoint(float _val);

    /** 设置位置设定点并限制速度
     *  @param _pos 位置设定值（电机步数）
     *  @param _vel 最大速度限制
     */
    bool SetPositionWithVelocityLimit(float _pos, float _vel);

    /** 设置CAN节点ID（需保存到EEPROM）
     *  @param _id 新节点ID
     */
    bool SetNodeID(uint32_t _id);

    /** 设置电流限制
     *  @param _val 最大电流值
     */
    bool SetCurrentLimit(float _val);

    /** 设置速度限制
     *  @param _val 最大速度值
     */
    bool SetVelocityLimit(float _val);

    /** 设置加速度
     *  @param _val 加速度值
     */
    bool SetAcceleration(float _val);

    /** 设置DCE位置环比例增益
     *  @param _val Kp值
     */
    bool SetDceKp(int32_t _val);

    /** 设置DCE速度环比例增益
     *  @param _val Kv值
     */
    bool SetDceKv(int32_t _val);

    /** 设置DCE积分增益
     *  @param _val Ki值
     */
    bool SetDceKi(int32_t _val);

    /** 设置DCE微分增益
     *  @param _val Kd值
     */
    bool SetDceKd(int32_t _val);

    /** 将当前位置设为原点（Home） */
    bool ApplyPositionAsHome();

    /** 设置上电自动使能
     *  @param _enable true=上电自动使能
     */
    bool SetEnableOnBoot(bool _enable);

    /** 设置堵转保护使能
     *  @param _enable true=使能堵转保护
     */
    bool SetEnableStallProtect(bool _enable);

    /** 重启驱动器 */
    bool Reboot();

    /** 查询驱动器温度
     *  @return 温度值
     */
    bool GetTemp(uint32_t& temperatureOut);

    /** 擦除驱动器EEPROM配置 */
    bool EraseConfigs();

    /** 请求更新当前角度（发送CAN查询帧） */
    bool UpdateAngle();

    /** 请求更新当前电流 (mode=0x21)，结果异步写入 g_last_current */
    bool UpdateCurrent();

    /** 角度更新回调（由CAN接收中断调用）
     *  @param _pos 驱动器返回的位置值（电机步数）
     *  @param _isFinished 是否已完成运动
     */
    void UpdateAngleCallback(float _pos, bool _isFinished);

    /** 构建fibre协议定义
     *  将本类的属性和方法暴露为网络可访问的协议接口
     *  @return 协议成员列表
     */
    auto MakeProtocolDefinitions()
    {
        return make_protocol_member_list(
            make_protocol_ro_property("angle", &angle)
        );
    }

private:
    CAN_HandleTypeDef* hcan;          ///< STM32 HAL CAN句柄
};

#endif //DUMMY_CORE_FW_CTRL_STEP_HPP
