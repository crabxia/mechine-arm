#include "kinematics.h"

// 构造函数：初始化 DH 参数
RobotArmKinematics::RobotArmKinematics() {
    links[0] = {0, 0.195, 0, 0};               // L1
    links[1] = {-PI / 2, 0, 0.2, -PI / 2};     // L2
    links[2] = {0, 0, 0.18439, 0};             // L3
    links[3] = {0, 0, 0.09, 0};                // L4
}

// 计算单个 DH 变换矩阵
std::array<std::array<double, 4>, 4> RobotArmKinematics::getDHMatrix(const DHParams &dh) {
    double theta = dh.theta;
    double alpha = dh.alpha;
    double a = dh.a;
    double d = dh.d;

    return {{
        {cos(theta), -sin(theta) * cos(alpha), sin(theta) * sin(alpha), a * cos(theta)},
        {sin(theta), cos(theta) * cos(alpha), -cos(theta) * sin(alpha), a * sin(theta)},
        {0, sin(alpha), cos(alpha), d},
        {0, 0, 0, 1}
    }};
}

// 正向运动学计算
std::array<std::array<double, 4>, 4> RobotArmKinematics::forwardKinematics(const JointAngles &angles) {
    links[0].theta = angles.q1;
    links[1].theta = angles.q2;
    links[2].theta = angles.q3;
    links[3].theta = angles.q4;

    // 初始单位矩阵
    std::array<std::array<double, 4>, 4> T = {{
        {1, 0, 0, 0},
        {0, 1, 0, 0},
        {0, 0, 1, 0},
        {0, 0, 0, 1}
    }};

    // 依次相乘 4 个 DH 矩阵
    for (int i = 0; i < 4; i++) {
        auto A = getDHMatrix(links[i]);
        std::array<std::array<double, 4>, 4> newT = {0};

        // 4x4 矩阵乘法
        for (int r = 0; r < 4; r++) {
            for (int c = 0; c < 4; c++) {
                for (int k = 0; k < 4; k++) {
                    newT[r][c] += T[r][k] * A[k][c];
                }
            }
        }
        T = newT;
    }
    return T;
}

// 逆向运动学计算（输入目标末端位姿，输出关节角）
JointAngles RobotArmKinematics::inverseKinematics(double x, double y, double z) {
    JointAngles angles;

    // 计算 q1
    angles.q1 = atan2(y, x);

    // 计算投影长度
    double L = sqrt(x*x + y*y);
    double H = z - links[0].d;
    
    // 计算 q2 和 q3（使用余弦定理）
    double L2 = links[1].a;
    double L3 = links[2].a;
    double D = (L*L + H*H - L2*L2 - L3*L3) / (2 * L2 * L3);
    angles.q3 = atan2(sqrt(1 - D*D), D);  // 计算 q3
    angles.q2 = atan2(H, L) - atan2(L3 * sin(angles.q3), L2 + L3 * cos(angles.q3));

    // 计算 q4，使末端与水平面保持平行
    angles.q4 = -angles.q2 - angles.q3;

    return angles;
}
