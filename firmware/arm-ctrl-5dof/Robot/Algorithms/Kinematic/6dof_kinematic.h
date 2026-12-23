/**
 * @file 6dof_kinematic.h
 * @brief 6自由度串联机械臂运动学求解器（DH参数法）
 *
 * 基于 Denavit-Hartenberg 参数模型的6R机械臂正逆运动学求解器。
 * 机械臂构型：J1(底座旋转) → J2(肩部) → J3(肘部) → J4-J5-J6(球腕)。
 *
 * 球腕结构（J4-J5-J6三轴交于一点）使得位置和姿态解耦，逆运动学可用解析法求解，
 * 最多产生8组解（肩部2种 × 肘部2种 × 腕部2种）。
 */

#ifndef DOF6_KINEMATIC_SOLVER_H
#define DOF6_KINEMATIC_SOLVER_H

#include "stm32f405xx.h"
#include "arm_math.h"
#include "memory.h"

/** 6自由度机械臂运动学求解器类 */
class DOF6Kinematic
{
private:
    const float RAD_TO_DEG = 57.295777754771045f; ///< 弧度转度换算系数

    // ======================== DH参数 ========================

    /** 机械臂几何参数（DH参数中的连杆常量） */
    struct ArmConfig_t
    {
        float L_BASE;     ///< 底座高度 (d1)，J1到J2的垂直距离
        float D_BASE;     ///< 底座偏移 (a1)，J1到J2的水平偏移
        float L_ARM;      ///< 大臂长度 (a2)，J2到J3的距离
        float L_FOREARM;  ///< 小臂长度 (d4)，J3到J4的距离
        float D_ELBOW;    ///< 肘部偏移 (d3)，J3的侧向偏移
        float L_WRIST;    ///< 腕部长度 (d6)，J5到末端的距离
    };
    ArmConfig_t armConfig;

    /** DH参数表 [6][4]：每行 = {home, d, a, alpha}
     *  home: 关节角零位偏移（弧度）
     *  d: 连杆偏距
     *  a: 连杆长度
     *  alpha: 连杆扭转角（弧度）
     */
    float DH_matrix[6][4] = {0};

    /** 各段连杆在自身坐标系中的向量
     *  L1_base: 底座段 (Base→Shoulder)
     *  L2_arm:  大臂段 (Shoulder→Elbow)
     *  L3_elbow: 肘部段 (Elbow→Wrist)
     *  L6_wrist: 腕部段 (Wrist→Tool)
     */
    float L1_base[3] = {0};
    float L2_arm[3] = {0};
    float L3_elbow[3] = {0};
    float L6_wrist[3] = {0};

    /** 预计算的大臂长度平方和长度，用于逆运动学余弦定理 */
    float l_se_2;
    float l_se;
    /** 预计算的小臂长度平方和长度（含肘部偏移），用于逆运动学余弦定理 */
    float l_ew_2;
    float l_ew;
    /** 肘部偏移角 atan(D_ELBOW/L_FOREARM)，用于逆运动学角度补偿 */
    float atan_e;

public:
    /** 6关节角度数据结构体
     *  a[0]=J1(底座), a[1]=J2(肩部), a[2]=J3(肘部)
     *  a[3]=J4(腕部1), a[4]=J5(腕部2), a[5]=J6(腕部3)
     */
    struct Joint6D_t
    {
        Joint6D_t()
        = default;

        /** 直接构造6个关节角度 */
        Joint6D_t(float a1, float a2, float a3, float a4, float a5, float a6)
            : a{a1, a2, a3, a4, a5, a6}
        {}

        float a[6]; ///< 6个关节角度（度）

        /** 两组关节角相减，用于求最近解 */
        friend Joint6D_t operator-(const Joint6D_t &_joints1, const Joint6D_t &_joints2);
    };

    /** 末端位姿数据结构体 */
    struct Pose6D_t
    {
        Pose6D_t()
        = default;

        /** 直接构造位置+欧拉角 */
        Pose6D_t(float x, float y, float z, float a, float b, float c)
            : X(x), Y(y), Z(z), A(a), B(b), C(c), hasR(false)
        {}

        float X{}, Y{}, Z{}; ///< 末端位置 (mm)
        float A{}, B{}, C{}; ///< ZYX欧拉角 (度)
        float R[9]{};        ///< 3×3旋转矩阵

        /** 标记旋转矩阵是否已计算
         *  FK计算时自动为true，手动设置位姿时为false（需调用EulerAngleToRotMat）
         */
        bool hasR{};
    };

    /** 逆运动学解集数据结构体
     *  最多8组解，对应3个二选一分支：肩部(2) × 肘部(2) × 腕部(2)
     */
    struct IKSolves_t
    {
        Joint6D_t config[8];  ///< 8组关节角解
        char solFlag[8][3];   ///< 解标志位 [解索引][分支索引]
                               ///< 分支: [0]=肩部, [1]=肘部, [2]=腕部
                               ///< 值: 1=有效, 0=超出工作空间, -1=奇异姿态
    };

    /** 构造函数：设置DH参数
     *  @param L_BS 底座高度
     *  @param D_BS 底座偏移
     *  @param L_AM 大臂长度
     *  @param L_FA 小臂长度
     *  @param D_EW 肘部偏移
     *  @param L_WT 腕部长度
     */
    DOF6Kinematic(float L_BS, float D_BS, float L_AM, float L_FA, float D_EW, float L_WT);

    /** 正运动学求解：关节角 → 末端位姿
     *  @param _inputJoint6D 6个关节角度（度）
     *  @param _outputPose6D 输出末端位姿（位置mm + 欧拉角度 + 旋转矩阵）
     *  @return true=求解成功
     */
    bool SolveFK(const Joint6D_t &_inputJoint6D, Pose6D_t &_outputPose6D);

    /** 逆运动学求解：末端位姿 → 关节角（最多8组解）
     *  @param _inputPose6D 目标末端位姿
     *  @param _lastJoint6D 上一周期关节角，用于在奇异姿态时选择最近解
     *  @param _outputSolves 输出最多8组关节角解，含有效性标志
     *  @return true=求解成功（至少有一组有效解）
     */
    bool SolveIK(const Pose6D_t &_inputPose6D, const Joint6D_t &_lastJoint6D, IKSolves_t &_outputSolves);
};

#endif //DOF6_KINEMATIC_SOLVER_H
