#ifndef INVERSE_KINEMATIC_H
#define INVERSE_KINEMATIC_H

#include <vector>

// 机械臂参数
extern const float P;
extern const float A1;
extern const float A2;
extern const float A3;
extern const float A4;
extern const float MAX_LEN;
extern const float MAX_HIGH;

// 角度转弧度
float degToRad(float degree);

// 角度转弧度
float radToDeg(float radian);

// 计算 atan2 返回弧度值并转化为度
float atan2Deg(float y, float x);

// 检查关节角度是否合法
bool validDegree(int joint, float degree);

// 将 j1-j4 和机械臂的角度表达互换
float jDegreeConvert(int joint, float j_or_deg);

// 检查是否越界
bool outOfRange(float length, float height);

// 计算 j1
void calculateJ1(float x, float y, float z, float &j1, float &length, float &height);

// 计算 j3
std::vector<float> calculateJ3(float L, float H);

// 计算 j2
float calculateJ2(float L, float H, float j3);

// 计算 j4
float calculateJ4(float j2, float j3, float alpha);

// 逆解函数
bool xyzAlphaToJ123(float x, float y, float z, float alpha, float &j1, float &j2, float &j3, float &j4);

// 计算逆解并输出结果
void backwardKinematics(float x, float y, float z, float alpha = 180);

#endif // INVERSE_KINEMATIC_H
