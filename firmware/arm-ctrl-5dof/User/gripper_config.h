#ifndef SMARTSORT_GRIPPER_CONFIG_H
#define SMARTSORT_GRIPPER_CONFIG_H

/**
 * @file gripper_config.h
 * @brief 5 轴姿态 + J6 机械夹爪集中参数配置（2026-12-24 实机标定值）
 *
 * 实测标定结果：
 * - J6 直驱（reduction = 1），0° = 全开（122mm，回退 0° 实测 120mm 约 2mm 背隙），正角 = 夹紧。
 * - 7 组实测点：0°→122mm, 180°→120mm, 360°→116mm, 720°→107mm,
 *               1800°→76mm, 3600°→20mm, 4200°→0mm（两指刚好闭合）。
 * - 逆解桌面触地实测：Z=110mm 时指尖刚好点地 → L_grip = 110.0f mm。
 */

namespace GripperConfig
{
    // ======================== 4 项核心机械参数（2026-12-24 实测） ========================

    /** 0°（全开）时两指内侧最大开口宽度 (mm) */
    constexpr float OPEN_WIDTH_MM = 122.0f;

    /** 全程平均每正转 360°（1 圈）两指开口缩小量 (mm/rev)（换算实际使用下方 7 点 LUT） */
    constexpr float MM_PER_REV = 10.46f;

    /** 安全最大闭合角 MAX_DEG (°)（距 4200° 轻碰点回退 40° 留 ~1.3mm 余量） */
    constexpr float MAX_CLOSE_DEG = 4160.0f;

    /** J6 法兰端面到指尖抓取中心的轴向长度 L_grip (mm) */
    constexpr float LENGTH_MM = 110.0f;

    // ======================== 7 点实测分段线性插值标定表 ========================

    constexpr int CAL_COUNT = 7;
    constexpr float CAL_DEGS[CAL_COUNT]   = {   0.0f, 180.0f, 360.0f, 720.0f, 1800.0f, 3600.0f, 4200.0f };
    constexpr float CAL_WIDTHS[CAL_COUNT] = { 122.0f, 120.0f, 116.0f, 107.0f,   76.0f,   20.0f,    0.0f };

    // ======================== 派生运动学参数 ========================

    /** 允许轻微负向回退余量 (°)，防止全开时触发限位 */
    constexpr float MIN_ANGLE_DEG = -30.0f;

    /** 原始法兰面腕长 L_WRIST (m)，对应 dummy_robot.cpp 初始 DH 参数 */
    constexpr float BASE_WRIST_M = 0.072f;

    /** 补偿夹爪长度后的总腕长 (m)，使 @x,y,z 的 Z 直接等于指尖离地高度 */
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
    constexpr float EMPTY_MARGIN_DEG = 30.0f;

    /** 夹紧/松开最大等待超时 (ms)（适配 11.67 圈全行程） */
    constexpr uint32_t GRIP_TIMEOUT_MS = 8000U;

    /** 夹爪运行默认速度限制 (rps)（6 rps 下全行程 11.67 圈约 2.1 秒，适配边缘 4s 超时） */
    constexpr float GRIP_VEL_RPS = 6.0f;

    // ======================== 开口宽度 ↔ 角度（7 点分段线性插值） ========================

    inline float WidthMmToDeg(float widthMm)
    {
        if (widthMm >= CAL_WIDTHS[0]) return 0.0f;
        if (widthMm <= CAL_WIDTHS[CAL_COUNT - 1]) return MAX_CLOSE_DEG;

        float deg = MAX_CLOSE_DEG;
        for (int i = 0; i < CAL_COUNT - 1; i++)
        {
            float wHi = CAL_WIDTHS[i];
            float wLo = CAL_WIDTHS[i + 1];
            if (widthMm <= wHi && widthMm >= wLo)
            {
                float t = (wHi - widthMm) / (wHi - wLo);
                deg = CAL_DEGS[i] + t * (CAL_DEGS[i + 1] - CAL_DEGS[i]);
                break;
            }
        }
        if (deg < 0.0f) deg = 0.0f;
        if (deg > MAX_CLOSE_DEG) deg = MAX_CLOSE_DEG;
        return deg;
    }

    inline float DegToWidthMm(float deg)
    {
        if (deg <= CAL_DEGS[0]) return CAL_WIDTHS[0];
        if (deg >= CAL_DEGS[CAL_COUNT - 1]) return CAL_WIDTHS[CAL_COUNT - 1];

        for (int i = 0; i < CAL_COUNT - 1; i++)
        {
            float dLo = CAL_DEGS[i];
            float dHi = CAL_DEGS[i + 1];
            if (deg >= dLo && deg <= dHi)
            {
                float t = (deg - dLo) / (dHi - dLo);
                float w = CAL_WIDTHS[i] + t * (CAL_WIDTHS[i + 1] - CAL_WIDTHS[i]);
                return (w < 0.0f) ? 0.0f : w;
            }
        }
        return 0.0f;
    }
}

#endif // SMARTSORT_GRIPPER_CONFIG_H
