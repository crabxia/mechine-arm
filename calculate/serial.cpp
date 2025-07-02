#include "serial.h"
#include <windows.h>
#include <iostream>
#include <vector>
#include <stdint.h>

SerialPort::SerialPort(const std::string& portName, DWORD baudRate) 
    : portName(portName), hComm(INVALID_HANDLE_VALUE) {
    // 初始化串口参数
    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);
    dcbSerialParams.BaudRate = baudRate;        // 波特率
    dcbSerialParams.ByteSize = 8;               // 数据位
    dcbSerialParams.StopBits = ONESTOPBIT;      // 停止位
    dcbSerialParams.Parity = NOPARITY;          // 无校验位

    // 初始化超时设置
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier = 0;
    timeouts.ReadTotalTimeoutConstant = 500;    // 读取超时
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = 500;   // 写入超时
}

SerialPort::~SerialPort() {
    if (hComm != INVALID_HANDLE_VALUE) {
        CloseHandle(hComm);  // 关闭串口
    }
}

bool SerialPort::openPort() {
    // 将端口名从 std::string 转换为 LPCWSTR
    std::wstring wportName(portName.begin(), portName.end());
    hComm = CreateFileW(wportName.c_str(),
                    GENERIC_READ | GENERIC_WRITE, // 读写权限
                    0,                           // 独占访问
                    NULL,                        // 无安全属性
                    OPEN_EXISTING,               // 打开已存在的串口
                    FILE_ATTRIBUTE_NORMAL,       // 普通文件属性
                    NULL);                       // 不使用模板句柄

    if (hComm == INVALID_HANDLE_VALUE) {
        std::cerr << "无法打开串口 " << portName << std::endl;
        return false;
    }

    // 设置串口配置
    if (!SetCommState(hComm, &dcbSerialParams)) {
        std::cerr << "无法配置串口 " << portName << std::endl;
        CloseHandle(hComm);
        hComm = INVALID_HANDLE_VALUE;
        return false;
    }

    // 设置超时配置
    if (!SetCommTimeouts(hComm, &timeouts)) {
        std::cerr << "无法设置串口超时 " << portName << std::endl;
        CloseHandle(hComm);
        hComm = INVALID_HANDLE_VALUE;
        return false;
    }

    return true;
}

void SerialPort::closePort() {
    if (hComm != INVALID_HANDLE_VALUE) {
        CloseHandle(hComm);
        hComm = INVALID_HANDLE_VALUE;
    }
}

bool SerialPort::writeData(const std::vector<uint8_t>& data) {
    if (!isOpen()) return false;
    else 
    {
        std::cout << "Writing data (decimal): ";
        for (uint8_t byte : data) {
            std::cout << static_cast<int>(byte) << " ";
        }
        std::cout << std::endl;
    }

    DWORD dwWritten;
    BOOL result = WriteFile(hComm, data.data(), data.size(), &dwWritten, NULL);

    return result && (dwWritten == data.size());
}

bool SerialPort::readData(std::vector<uint8_t>& buffer, size_t size) {
    if (!isOpen()) return false;

    DWORD dwRead;
    buffer.resize(size);
    BOOL result = ReadFile(hComm, buffer.data(), size, &dwRead, NULL);

    return result && (dwRead == size);
}

bool SerialPort::writeFloats(const std::vector<float>& values) {
    if (!isOpen()) return false;

    // 将 float 数组转换为字节流
    std::vector<uint8_t> buffer(sizeof(float) * values.size());
    memcpy(buffer.data(), values.data(), buffer.size());

    return writeData(buffer);
}

void SerialPort::sendMotorAngles(SerialPort* serial, float angle1, float angle2, float angle3, float angle4) {
    // 构建数据包：0xA5 + angle1 + angle2 + angle3 + angle4 + 0xFF
    std::vector<uint8_t> data;
    
    // 添加头部帧
    data.push_back(0xA5);
    
    // 将angle 转换为字节并添加到数据包中
    data.insert(data.end(), reinterpret_cast<uint8_t*>(&angle1), reinterpret_cast<uint8_t*>(&angle1) + sizeof(float));
    data.insert(data.end(), reinterpret_cast<uint8_t*>(&angle2), reinterpret_cast<uint8_t*>(&angle2) + sizeof(float));
    data.insert(data.end(), reinterpret_cast<uint8_t*>(&angle3), reinterpret_cast<uint8_t*>(&angle3) + sizeof(float));
    data.insert(data.end(), reinterpret_cast<uint8_t*>(&angle4), reinterpret_cast<uint8_t*>(&angle4) + sizeof(float));
    

    
    // 添加尾部帧
    data.push_back(0xFF);
    std::cout << "Sending data (decimal): ";
    for (uint8_t byte : data) {
        std::cout << static_cast<int>(byte) << " ";
    }
    std::cout << std::endl;

    // 通过串口发送数据
    if (serial->writeData(data)) {
        std::cout << "Data sent successfully!" << std::endl;
    } else {
        std::cout << "Failed to send data." << std::endl;
    }
}
