#ifndef SMARTSORT_GRIPPER_CONFIG_H
#define SMARTSORT_GRIPPER_CONFIG_H

/**
 * @file gripper_config.h
 * @brief 5 轴姿态 + J6 机械夹爪集中参数配置（拿到限位器实测后只需改这里！）
 *
 * 机械假设：
 * - J6 直驱（reduction = 1），0° = 夹爪全开（回退 1/8 圈留余量），正角度 = 夹紧。
 * - 下方 4 个带 [待实测后直接替换] 标记的常量为占位默认值。
 */

namespace GripperConfig
{
    // ======================== 4 项核心机械参数 [待实测后直接替换] ========================

    /** [待实测后直接替换] 0°（全开）时两指内侧最大开口宽度 (mm) */
    constexpr float OPEN_WIDTH_MM = 40.0f;

    /** [待实测后直接替换] 每正转 360°（1 圈）两指开口缩小量 (mm/rev) */
    constexpr float MM_PER_REV = 10.0f;

    /** [待实测后直接替换] 两指刚好轻碰的安全最大闭合角 MAX_DEG (°)（建议已留 30°~60° 余量） */
    constexpr float MAX_CLOSE_DEG = 720.0f;

    /** [待实测后直接替换] J6 法兰端面到指尖抓取中心的轴向长度 L_grip (mm) */
    constexpr float LENGTH_MM = 60.0f;

    // ======================== 派生运动学参数 ========================

    /** 允许轻微负向回退余量 (°)，防止全开时触发限位 */
    constexpr float MIN_ANGLE_DEG = -30.0f;

    /** 原始法兰面腕长 L_WRIST (m)，对应 dummy_robot.cpp 初始 DH 参数 */
    constexpr float BASE_WRIST_M = 0.072f;

    /** 补偿夹爪长度后的总腕长 (m)，供 DOF6Kinematic 使用 */
    constexpr float TOTAL_WRIST_M = BASE_WRIST_M + LENGTH_MM / 1000.0f;

    // ======================== 电流环力反馈参数 ========================

    /** 松开/默认状态驱动板电流限幅 (A) */
    constexpr float DEFAULT_CURRENT_A = 1.0f;

    /** 默认夹持防损电流限幅 (A) */
    constexpr float DEFAULT_GRIP_CUR_A = 0.45f;

    /** 触件电流判定比例：|I| >= limit * GRIP_DETECT_RATIO 认为开始受力 */
    constexpr float GRIP_DETECT_RATIO = 0.75f;

    /** 堵转停夹判定时间窗 (ms) */
    constexpr uint32_t STALL_WINDOW_MS = 180U;

    /** 堵转停夹角度变化阈值 (°) */
    constexpr float STALL_DELTA_DEG = 1.5f;

    /** 抓空判定边界：距离 MAX_CLOSE_DEG 不足该角度仍未受力则判 GRIP_EMPTY (°) */
    constexpr float EMPTY_MARGIN_DEG = 15.0f;

    /** 夹紧/松开最大等待超时 (ms) */
    constexpr uint32_t GRIP_TIMEOUT_MS = 4000U;

    /** 夹爪运行默认速度限制 (rps) */
    constexpr float GRIP_VEL_RPS = 2.0f;

    // ======================== 开口宽度 ↔ 角度线性换算 ========================

    inline float WidthMmToDeg(float widthMm)
    {
        if (widthMm > OPEN_WIDTH_MM) widthMm = OPEN_WIDTH_MM;
        if (widthMm < 0.0f) widthMm = 0.0f;
        float deg = (OPEN_WIDTH_MM - widthMm) * (360.0f / MM_PER_REV);
        if (deg < 0.0f) deg = 0.0f;
        if (deg > MAX_CLOSE_DEG) deg = MAX_CLOSE_DEG;
        return deg;
    }

    inline float DegToWidthMm(float deg)
    {
        if (deg < 0.0f) deg = 0.0f;
        float w = OPEN_WIDTH_MM - deg * (MM_PER_REV / 360.0f);
        return (w < 0.0f) ? 0.0f : w;
    }
}

#endif // SMARTSORT_GRIPPER_CONFIG_H
