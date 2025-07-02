#include "inverseKinematic.h"
#include <cmath>
#include <iostream>
#include <vector>

// 机械臂参数
const float P = 7.5; //坐标偏移量
const float A1 = 12.1;
const float A2 = 8.2;
const float A3 = 8.2;
const float A4 = 18.5;
const float MAX_LEN = A2 + A3 + A4;
const float MAX_HIGH = A1 + A2 + A3 + A4;

// 角度转弧度
float degToRad(float degree) {
    return degree * M_PI / 180.0f;
}

// 弧度转角度
float radToDeg(float radian) {
    return radian * 180.0f / M_PI;
}

// 计算 atan2 返回弧度值并转化为度
float atan2Deg(float y, float x) {
    return radToDeg(atan2(y, x));
}

// 检查关节角度是否合法
bool validDegree(int joint, float degree) {
    if (degree >= 0 && degree <= 180) {
        return true;
    } else {
        std::cout << "joint " << joint << " is invalid degree " << degree << std::endl;
        return false;
    }
}

// 将 j1-j4 和机械臂的角度表达互换
float jDegreeConvert(int joint, float j_or_deg) {
    if (joint == 1) {
        return j_or_deg;
    } else if (joint == 2 || joint == 3 || joint == 4) {
        return 90 - j_or_deg;
    } else {
        throw std::invalid_argument("Only joints 1-4 are valid");
    }
}

// 检查是否越界
bool outOfRange(float length, float height) {
    if (height > MAX_HIGH) {
        std::cout << "Height " << height << " exceeds the limit " << MAX_HIGH << std::endl;
        return true;
    }
    if (length > MAX_LEN) {
        std::cout << "Projection length " << length << " exceeds the limit " << MAX_LEN << std::endl;
        return true;
    }
    return false;
}

// 计算 j1
void calculateJ1(float x, float y, float z, float &j1, float &length, float &height) {
    length = sqrt(pow((y + P), 2) + pow(x, 2));
    if (length == 0) {
        j1 = 0; // Can be any value
    } else {
        j1 = atan2Deg(y + P, x);
    }
    height = z;
}

// 计算 j3
std::vector<float> calculateJ3(float L, float H) {
    std::vector<float> solutions;
    float cos3 = (L * L + H * H - A2 * A2 - A3 * A3) / (2 * A2 * A3);
    if (cos3 * cos3 > 1) {
        return solutions; // No solution
    }
    float sin3 = sqrt(1 - cos3 * cos3);
    solutions.push_back(atan2Deg(sin3, cos3));  // First solution
    solutions.push_back(atan2Deg(-sin3, cos3)); // Second solution
    return solutions;
}

// 计算 j2
float calculateJ2(float L, float H, float j3) {
    float K1 = A2 + A3 * cos(degToRad(j3));
    float K2 = A3 * sin(degToRad(j3));
    float w = atan2Deg(K2, K1);
    return atan2Deg(L, H) - w;
}

// 计算 j4
float calculateJ4(float j2, float j3, float alpha) {
    return alpha - j2 - j3;
}

// 逆解函数
bool xyzAlphaToJ123(float x, float y, float z, float alpha, float &j1, float &j2, float &j3, float &j4) {
    bool valid = false;
    float length, height;
    calculateJ1(x, y, z, j1, length, height);
    if (validDegree(1, j1) && !outOfRange(length, height)) {
        float L = length - A4 * sin(degToRad(alpha));
        float H = height - A4 * cos(degToRad(alpha)) - A1;
        std::vector<float> j3Solutions = calculateJ3(L, H);
        if (!j3Solutions.empty()) {
            for (float j3 : j3Solutions) {
                j2 = calculateJ2(L, H, j3);
                if (validDegree(2, j2)) {
                    j4 = calculateJ4(j2, j3, alpha);
                    if (validDegree(4, j4)) {
                        valid = true;
                        break;  // Found a valid solution
                    }
                }
            }
        }
    }
    return valid;
}

// 计算逆解并输出结果
void backwardKinematics(float x, float y, float z, float alpha) {
    float j1, j2, j3, j4;
    bool valid = xyzAlphaToJ123(x, y, z, alpha, j1, j2, j3, j4);
    if (valid) {
        std::cout << "Valid solution: j1=" << j1 << " j2=" << j2 << " j3=" << j3 << " j4=" << j4 << std::endl;
    } else {
        std::cout << "No valid solution found." << std::endl;
    }
}
