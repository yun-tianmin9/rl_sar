#pragma once
#include <cstdint>
#include <string>
#include "../im6014/serial_port.hpp"   // 复用之前的串口封装

// IMU 驱动：从 USB 虚拟串口读取姿态（四元数）和角速度
class ImuDriver
{
public:
    // 一帧 IMU 数据
    struct Data {
        float quaternion[4];   // 姿态四元数，顺序 w, x, y, z
        float gyro[3];         // 角速度（rad/s）
    };

    // 打开 IMU 串口（USB CDC，波特率参数可忽略）
    bool init(const std::string& device, uint32_t baud = 921600)
    {
        return port_.open(device, baud);
    }

    // 非阻塞读取最新一帧数据，读到新数据返回 true，否则 false
    bool readLatest(Data& out);

private:
    SerialPort port_;
    std::string buffer_;   // 累积未解析的字节（因为一帧可能被拆成多次收到）

    bool parseLine(const std::string& line, Data& out);   // 解析一行数据
};