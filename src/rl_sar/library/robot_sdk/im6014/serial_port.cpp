#include <sys/select.h>   // fd_set、FD_ZERO、FD_SET、select
#include <sys/time.h>     // struct timeval
#include "serial_port.hpp"
#include <fcntl.h>       // open()
#include <unistd.h>      // read/write/close
#include <sys/ioctl.h>   // ioctl (TCGETS2/TCSETS2)
#include <asm/termbits.h> // struct termios2、BOTHER、CBAUD（自定义波特率用）

bool SerialPort::open(const std::string& device, uint32_t baud)
{
        // 1. 打开设备：读写、非阻塞、不占用终端
        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) return false;

        // 2. 用 termios2 设置参数（termios2 支持任意波特率，比如 6Mbps）
        struct termios2 tio{};
        ioctl(fd_, TCGETS2, &tio);

        tio.c_cflag &= ~CBAUD;           // 清除标准波特率位
        tio.c_cflag |= BOTHER;           // 使用"自定义波特率"
        tio.c_cflag |= CLOCAL | CREAD;   // 本地连接 + 接收使能
        tio.c_cflag &= ~PARENB;          // 无奇偶校验
        tio.c_cflag &= ~CSTOPB;          // 1 停止位
        tio.c_cflag &= ~CSIZE;
        tio.c_cflag |= CS8;              // 8 数据位
        tio.c_cflag &= ~CRTSCTS;         // 无硬件流控

        tio.c_ispeed = baud;             // ★ 输入波特率 = 6M
        tio.c_ospeed = baud;             // ★ 输出波特率 = 6M

        tio.c_iflag &= ~(IXON | IXOFF | IXANY);  // 无软件流控
        tio.c_oflag &= ~OPOST;                   // 原始输出
        tio.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);  // 原始模式（不做行处理）

        tio.c_cc[VMIN]  = 0;             // 非阻塞读
        tio.c_cc[VTIME] = 0;

        ioctl(fd_, TCSETS2, &tio);       // 应用设置
        ioctl(fd_, TCFLSH, TCIOFLUSH);         // 清空收发缓冲区
        return true;
    }

void SerialPort::close()
{
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

int SerialPort::writeBytes(const uint8_t* data, size_t len)
{
    return (int)::write(fd_, data, len);
}

int SerialPort::readBytes(uint8_t* data, size_t len, int timeout_ms)
{
    // 用 select 实现"带超时的读取"
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd_, &set);

    struct timeval tv;
    tv.tv_sec  = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    int ret = select(fd_ + 1, &set, nullptr, nullptr, &tv);
    if (ret <= 0) return ret;        // 0 = 超时，-1 = 出错
    return (int)::read(fd_, data, len);
}