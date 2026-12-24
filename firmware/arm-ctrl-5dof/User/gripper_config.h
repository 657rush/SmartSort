#ifndef SMARTSORT_GRIPPER_CONFIG_H
#define SMARTSORT_GRIPPER_CONFIG_H

#include <cstdint>

/**
 * @file gripper_config.h
 * @brief 5 轴姿态 + J6 机械夹爪集中参数配置（工业标准：0° = 两指闭合抵住，正角 = 张开）
 *
 * 实测标定结果（2026-12-24，由原全开基准 4200° - old_deg 翻转换算）：
 * - J6 直驱（reduction = 1，逻辑方向 inverse = true）：0° = 闭合抵住 (0mm)，正角度 = 张开。
 * - 7 组标定点：0°→0mm, 600°→20mm, 2400°→76mm, 3480°→107mm,
 *               3840°→116mm, 4020°→120mm, 4200°→122mm。
 * - 逆解实测校准：L_grip=110mm 时 @200,0,50 指尖位于 80mm（偏高 30mm）→ L_grip = 80.0f mm。
 */

namespace GripperConfig
{
    // ======================== 4 项核心机械参数（2026-12-24 实测） ========================

    /** 全开最大开口宽度 (mm) */
    constexpr float OPEN_WIDTH_MM = 122.0f;

    /** 全程平均每正转 360°（1 圈）两指开口变化量 (mm/rev)（换算实际使用下方 7 点 LUT） */
    constexpr float MM_PER_REV = 10.46f;

    /** 安全最大张开角 MAX_OPEN_DEG (°)（距 4200° 全开点留 40° 安全余量 ≈ 121.6mm） */
    constexpr float MAX_OPEN_DEG = 4160.0f;

    /** J6 法兰端面到指尖抓取中心的轴向长度 L_grip (mm) */
    constexpr float LENGTH_MM = 80.0f;

    // ======================== 7 点实测分段线性插值标定表（单调递增） ========================

    constexpr int CAL_COUNT = 7;
    constexpr float CAL_DEGS[CAL_COUNT]   = { 0.0f, 600.0f, 2400.0f, 3480.0f, 3840.0f, 4020.0f, 4200.0f };
    constexpr float CAL_WIDTHS[CAL_COUNT] = { 0.0f,  20.0f,   76.0f,  107.0f,  116.0f,  120.0f,  122.0f };

    // ======================== 派生运动学参数 ========================

    /** 允许轻微负向余量 (°)，避免闭合抵住后微小偏差触发限位 */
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

    /** 抓空判定边界：闭合到 <= EMPTY_MARGIN_DEG 仍未夹到物体则判 GRIP_EMPTY (°) */
    constexpr float EMPTY_MARGIN_DEG = 40.0f;

    /** 夹紧/松开最大等待超时 (ms)（适配 11.67 圈全行程） */
    constexpr uint32_t GRIP_TIMEOUT_MS = 8000U;

    /** 夹爪运行默认速度限制 (rps)（6 rps 下全行程约 2.1 秒，适配边缘 4s 超时） */
    constexpr float GRIP_VEL_RPS = 6.0f;

    // ======================== 开口宽度 ↔ 角度（7 点单调递增分段线性插值） ========================

    inline float WidthMmToDeg(float widthMm)
    {
        if (widthMm <= CAL_WIDTHS[0]) return 0.0f;
        if (widthMm >= CAL_WIDTHS[CAL_COUNT - 1]) return MAX_OPEN_DEG;

        float deg = MAX_OPEN_DEG;
        for (int i = 0; i < CAL_COUNT - 1; i++)
        {
            float wLo = CAL_WIDTHS[i];
            float wHi = CAL_WIDTHS[i + 1];
            if (widthMm >= wLo && widthMm <= wHi)
            {
                float t = (widthMm - wLo) / (wHi - wLo);
                deg = CAL_DEGS[i] + t * (CAL_DEGS[i + 1] - CAL_DEGS[i]);
                break;
            }
        }
        if (deg < 0.0f) deg = 0.0f;
        if (deg > MAX_OPEN_DEG) deg = MAX_OPEN_DEG;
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
        return OPEN_WIDTH_MM;
    }
}

#endif // SMARTSORT_GRIPPER_CONFIG_H
