#include "kinematics.h"

// 构造函数：初始化 DH 参数
RobotArmKinematics::RobotArmKinematics() {
    links[0] = {0, 0.195, 0, 0};               // L1 theta , d , a , alpha
    links[1] = {-PI / 2, 0, 0.2, -PI / 2};     // L2
    links[2] = {0, 0, 0.18439, 0};             // L3
    links[3] = {0, 0, 0.09, 0};                // L4
}

// 计算单个 DH 变换矩阵
std::array<std::array<float, 4>, 4> RobotArmKinematics::getDHMatrix(const DHParams &dh) {
    float theta = dh.theta;
    float alpha = dh.alpha;
    float a = dh.a;
    float d = dh.d;

    return {{
        {static_cast<float>(cos(theta)), static_cast<float>(-sin(theta) * cos(alpha)), static_cast<float>(sin(theta) * sin(alpha)), static_cast<float>(a * cos(theta))},
        {static_cast<float>(sin(theta)), static_cast<float>(cos(theta) * cos(alpha)), static_cast<float>(-cos(theta) * sin(alpha)), static_cast<float>(a * sin(theta))},
        {0.0f, static_cast<float>(sin(alpha)), static_cast<float>(cos(alpha)), d},
        {0.0f, 0.0f, 0.0f, 1.0f}
    }};
}

// 正向运动学计算
std::array<std::array<float, 4>, 4> RobotArmKinematics::forwardKinematics(const JointAngles &angles) {
    links[0].theta = angles.q1;
    links[1].theta = angles.q2;
    links[2].theta = angles.q3;
    links[3].theta = angles.q4;

    // 初始单位矩阵
    std::array<std::array<float, 4>, 4> T = {{
        {1, 0, 0, 0},
        {0, 1, 0, 0},
        {0, 0, 1, 0},
        {0, 0, 0, 1}
    }};

    // 依次相乘 4 个 DH 矩阵
    for (int i = 0; i < 4; i++) {
        auto A = getDHMatrix(links[i]);
        std::array<std::array<float, 4>, 4> newT = {0};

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

// 逆向运动学计算（返回多组解）
std::vector<JointAngles> RobotArmKinematics::inverseKinematics(float x, float y, float z) {
    std::vector<JointAngles> solutions;
    JointAngles angles1, angles2;
    
    // 计算 q1
    angles1.q1 = atan2(y, x);
  
    // 计算投影长度
    float L = sqrt(x*x + y*y);
    float H = z - links[0].d;
    
    // 计算 q2 和 q3（使用余弦定理）
    float L2 = links[1].a;
    float L3 = links[2].a;
    float D = (L*L + H*H - L2*L2 - L3*L3) / (2 * L2 * L3);

    // 计算 q3（两个解：+sqrt(1 - D^2) 和 -sqrt(1 - D^2)）
    float q3_1 = atan2(sqrt(1 - D*D), D); // 第一个解
    float q3_2 = atan2(-sqrt(1 - D*D), D); // 第二个解

    // 计算 q2 对应的值
    angles1.q3 = q3_1;
    angles2.q3 = q3_2;

    angles1.q2 = atan2(H, L) - atan2(L3 * sin(angles1.q3), L2 + L3 * cos(angles1.q3));
    angles2.q2 = atan2(H, L) - atan2(L3 * sin(angles2.q3), L2 + L3 * cos(angles2.q3));

    // 计算 q4，使末端与水平面保持平行
    angles1.q4 = -angles1.q2 - angles1.q3;
    angles2.q4 = -angles2.q2 - angles2.q3;

    // 返回所有解
    solutions.push_back(angles1);
    solutions.push_back(angles2);

    return solutions;
}
