#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <array>
#include <cmath>
#include <iostream>
#include <vector>

const float PI = 3.141592653589793;

// DH 参数结构体
struct DHParams {
    float theta;  // 关节角
    float d;      // 连杆偏移量
    float a;      // 连杆长度
    float alpha;  // 扭转角
};

// 关节角度结构体（用于表示正逆解结果）
struct JointAngles {
    float q1, q2, q3, q4;
};

// 机械臂运动学类
class RobotArmKinematics {
public:
    RobotArmKinematics();  // 构造函数

    // 计算正运动学，返回 4x4 变换矩阵
    std::array<std::array<float, 4>, 4> forwardKinematics(const JointAngles &angles);

    // 计算逆运动学，输入目标末端位姿 (x, y, z)，输出关节角
    std::vector<JointAngles> inverseKinematics(float x, float y, float z);

    // 计算单个 DH 变换矩阵
    std::array<std::array<float, 4>, 4> getDHMatrix(const DHParams &dh);

private:
    DHParams links[4];  // 存储 4 个连杆的 DH 参数
};

#endif // KINEMATICS_H
