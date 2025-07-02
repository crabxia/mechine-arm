#include "kinematics.h"
#include "inverseKinematic.h"
#include "serial.h"

int main() {
    SerialPort serialPort("COM10", 115200); //定义串口和波特率
    RobotArmKinematics arm;
    JointAngles angles;
    int flag;//1为正解，直接输入各关节的旋转角，输出末端执行器的位置和姿态 2为逆解，输入末端执行器的目标位置和姿态输出各关节的旋转角度
    std::cout << "choose: 1FK 2IK" << std::endl;
    std::cin >> flag;
    if (flag == 1) 
    {
        // 获取用户输入的关节角度
        std::cout << "Enter joint angle q1 (in radians): ";
        std::cin >> angles.q1;  // 用户输入 q1

        std::cout << "Enter joint angle q2 (in radians): ";
        std::cin >> angles.q2;  // 用户输入 q2

        std::cout << "Enter joint angle q3 (in radians): ";
        std::cin >> angles.q3;  // 用户输入 q3

        std::cout << "Enter joint angle q4 (in radians): ";
        std::cin >> angles.q4;  // 用户输入 q4



        // 计算正运动学
        auto T = arm.forwardKinematics(angles);

        std::cout << "Positive Kinematics 4x4 Transformation Matrix:" << std::endl;
        for (const auto &row : T) {
            for (float val : row) {
                std::cout << val << " ";
            }
            std::cout << std::endl;
        }

        // 输出末端执行器的坐标
        std::cout << "End-effector coordinates:" << std::endl;
        std::cout << "X: " << T[0][3] << std::endl;
        std::cout << "Y: " << T[1][3] << std::endl;
        std::cout << "Z: " << T[2][3] << std::endl;
    }

    else if (flag == 2)
    {
        float targetX, targetY, targetZ;

        std::cout << "Enter the target X position: ";
        std::cin >> targetX;  // 获取用户输入的 X 坐标

        std::cout << "Enter the target Y position: ";
        std::cin >> targetY;  // 获取用户输入的 Y 坐标

        std::cout << "Enter the target Z position: ";
        std::cin >> targetZ;  // 获取用户输入的 Z 坐标

        // std::vector<JointAngles> ik_angles=arm.inverseKinematics(targetX, targetY, targetZ);
        float alpha = 45.0f; // 末端执行器与水平面的夹角（单位：度）
        backwardKinematics(targetX, targetY, targetZ, alpha); // 直接输出解

        // for (int i=0;i<ik_angles.size();i++)
        // {
        //     std::cout << "Inverse Kinematics result"  << i << std::endl;
        //     std::cout << "q1 = " << angles.q1 << std::endl;
        //     std::cout << "q2 = " << angles.q2 << std::endl;
        //     std::cout << "q3 = " << angles.q3 << std::endl;
        //     std::cout << "q4 = " << angles.q4 << std::endl;
        // }
        
    }
    else
        std::cout << "输入的值无效" << std::endl;
    

    // 发送电机旋转角度数据
    serialPort.sendMotorAngles(&serialPort, angles.q1, angles.q2, angles.q3, angles.q4);
    // serialPort.writeFloats(angles.q1, angles.q2, angles.q3, angles.q4);
    // sendMotorAngles(serial, q1, q2, q3, q4);

    // std::cout << "Data sent to STM32:" << std::endl;
    // std::cout << "q1 = " << angles.q1 << ", q2 = " << angles.q2 << ", q3 = " << angles.q3 << ", q4 = " << angles.q4 << std::endl;

    return 0;

}

