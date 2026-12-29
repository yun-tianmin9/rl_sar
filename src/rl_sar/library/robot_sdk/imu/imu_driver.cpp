#include "imu_driver.hpp"
#include <cstdio>   // sscanf


bool ImuDriver::readLatest(Data& out)
{
    uint8_t tmp[256];
    // 非阻塞读（超时 0，有多少读多少）
    int n = port_.readBytes(tmp, sizeof(tmp), 0);
    if (n <= 0) return false;

    buffer_.append((char*)tmp, n);   // 追加到缓冲区

    // 找"最后一个完整行"（因为 IMU 1000Hz 输出，控制周期 500Hz，可能积了几行）
    size_t last_nl = buffer_.rfind('\n');
    if (last_nl == std::string::npos) return false;   // 还没有完整行

    // 取最后一行（最新数据），丢弃更旧的
    size_t prev_nl = buffer_.rfind('\n', last_nl - 1);
    std::string line = buffer_.substr(prev_nl == std::string::npos ? 0 : prev_nl + 1,
                                      last_nl - (prev_nl == std::string::npos ? 0 : prev_nl + 1));

    // 清掉已经解析过的数据（保留可能残留的半行）
    buffer_.erase(0, last_nl + 1);

    return parseLine(line, out);
}

bool ImuDriver::parseLine(const std::string& line, Data& out)
{
    // ★ 这里要根据 IMU 实际的输出格式来解析（见下面的"下一步"）
    // 示例：假设输出格式是 "w,x,y,z,gx,gy,gz"（逗号分隔）
    float w, x, y, z, gx, gy, gz;
    int got = sscanf(line.c_str(), "%f,%f,%f,%f,%f,%f,%f",
                     &w, &x, &y, &z, &gx, &gy, &gz);
    if (got != 7) return false;

    out.quaternion[0] = w;
    out.quaternion[1] = x;
    out.quaternion[2] = y;
    out.quaternion[3] = z;
    out.gyro[0] = gx;
    out.gyro[1] = gy;
    out.gyro[2] = gz;
    return true;
}