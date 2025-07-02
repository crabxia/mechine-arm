#ifndef SERIAL_H
#define SERIAL_H

#include <windows.h>
#include <iostream>
#include <vector>
#include <stdint.h>

class SerialPort {
public:
    SerialPort(const std::string& portName, DWORD baudRate = 115200);
    ~SerialPort();

    bool openPort();
    void closePort();
    bool writeData(const std::vector<uint8_t>& data);
    bool readData(std::vector<uint8_t>& buffer, size_t size);
    bool writeFloats(const std::vector<float>& values); // **新方法**

    bool isOpen() const { return hComm != INVALID_HANDLE_VALUE; }
    void sendMotorAngles(SerialPort* serial, float angle1, float angle2, float angle3, float angle4);
private:
    std::string portName;
    HANDLE hComm;
    DCB dcbSerialParams;
    COMMTIMEOUTS timeouts;
};



#endif // SERIAL_HPP
