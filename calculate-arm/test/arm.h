#ifndef ARM_H
#define ARM_H

class arm
{
private:
    const DOF4Kinematic::Joint4D_t REST_POSE = {0, -73, 180, 0, 0, 0};

public:
    arm(/* args */);
    ~arm();
};

arm::arm(/* args */)
{
}

arm::~arm()
{
}


#endif


void DOF4Kinematic::SolveFK(Joint4D_t joints, Pose4D_t& pose)
{
    // 计算每个关节的旋转矩阵
    Matrix4x4 T1 = GetDHMatrix(theta1, a1, d1, alpha1);
    Matrix4x4 T2 = GetDHMatrix(theta2, a2, d2, alpha2);
    Matrix4x4 T3 = GetDHMatrix(theta3, a3, d3, alpha3);
    Matrix4x4 T4 = GetDHMatrix(theta4, a4, d4, alpha4);

    // 计算末端执行器位置
    Matrix4x4 T = T1 * T2 * T3 * T4;
    pose.X = T(0, 3);
    pose.Y = T(1, 3);
    pose.Z = T(2, 3);
}


void DOF4Kinematic::SolveIK(Pose4D_t pose, Joint4D_t& joints)
{
    // 逆解 theta1 (旋转基座)
    joints.theta1 = atan2(pose.Y, pose.X);

    // 计算平面投影长度
    float r = sqrt(pose.X * pose.X + pose.Y * pose.Y);
    float s = pose.Z - d1; // 高度差
    float D = (r*r + s*s - a2*a2 - a3*a3) / (2 * a2 * a3);

    // 逆解 theta3 (肘关节)
    joints.theta3 = atan2(sqrt(1 - D*D), D);

    // 逆解 theta2 (肩关节)
    joints.theta2 = atan2(s, r) - atan2(a3*sin(joints.theta3), a2 + a3*cos(joints.theta3));

    // 末端执行器方向 (第四轴)
    joints.theta4 = pose.R - (joints.theta2 + joints.theta3);
}
