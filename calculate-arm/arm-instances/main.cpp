#include "kinematics.h"

int main() {
    RobotArmKinematics arm;

    // 测试 逆运动学
    double targetX = 0.2, targetY = 0, targetZ = 0.3;
    JointAngles angles = arm.inverseKinematics(targetX, targetY, targetZ);
    
    std::cout << "Inverse Kinematics result:" << std::endl;
    std::cout << "q1 = " << angles.q1 << std::endl;
    std::cout << "q2 = " << angles.q2 << std::endl;
    std::cout << "q3 = " << angles.q3 << std::endl;
    std::cout << "q4 = " << angles.q4 << std::endl;

    // 测试 正运动学
    auto T = arm.forwardKinematics(angles);

    std::cout << "Positive kinematics 4x4 transformation matrix:" << std::endl;
    for (const auto &row : T) {
        for (double val : row) {
            std::cout << val << " ";
        }
        std::cout << std::endl;
    }

    return 0;
}
