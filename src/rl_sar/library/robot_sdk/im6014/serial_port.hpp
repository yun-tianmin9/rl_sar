#pragma once
#include <cstdint>
#include <string>

// RS485 串口封装：负责打开设备、设置波特率、收发原始字节
class SerialPort
{
public:
    SerialPort() = default;
    ~SerialPort() { close(); }

    // ★ 新增：禁止拷贝（避免两个对象共享同一个 fd 导致重复 close）
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // 打开设备（如 "/dev/ttyUSB0"），设置波特率（如 6000000）
    bool open(const std::string& device, uint32_t baud);
    void close();
    bool isOpen() const { return fd_ >= 0; }

    // 发送字节，返回实际写入字节数
    int writeBytes(const uint8_t* data, size_t len);
    // 读取字节（带超时），返回实际读到字节数；超时返回 0，出错返回 -1
    int readBytes(uint8_t* data, size_t len, int timeout_ms);

private:
    int fd_ = -1;   // 文件描述符
};