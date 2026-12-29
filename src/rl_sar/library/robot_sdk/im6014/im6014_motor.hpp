#pragma once
#include <cstdint>
#include "serial_port.hpp"

// 宇树 IM6014 电机 RS485 协议封装
class IM6014Motor
{
public:
    // 控制模式：0=停止，1=FOC（正常控制都用 FOC）
    enum class Mode : uint8_t { STOP = 0, FOC = 1 };

    // ★ 电机反馈结构体（就是你要找的 Feedback）
    struct Feedback {
        uint8_t  id;             // 电机 ID
        int16_t  torque_raw;     // 力矩原始值
        int16_t  speed_raw;      // 速度原始值
        int32_t  position_raw;   // 位置原始值
    };

    // 打开串口
    bool init(const std::string& device, uint32_t baud = 6000000)
    {
        return port_.open(device, baud);
    }

    // 发送控制指令（只发不收）
    void sendCommand(uint8_t id, Mode mode,
                     float torque_nm, float speed_rad_s, float pos_rad,
                     float kp, float kd, bool timeout_protect = true);

    // 发送指令并读取反馈
    bool sendCommandWithFeedback(uint8_t id, Mode mode,
                                 float torque_nm, float speed_rad_s, float pos_rad,
                                 float kp, float kd, Feedback& fb);

    // ---- 物理量 -> 原始值（转子侧）----
    static int16_t torqueToRaw(float nm)      { return (int16_t)(nm * 2560.0f); }
    static int16_t speedToRaw(float rad_s)    { return (int16_t)(rad_s / 6.2831853f * 64.0f); }
    static int32_t posToRaw(float rad)        { return (int32_t)(rad / 6.2831853f * 32768.0f); }
    static int16_t kpToRaw(float kp)          { return (int16_t)(kp * 12800.0f); }
    static int16_t kdToRaw(float kd)          { return (int16_t)(kd * 51200.0f); }

    // ---- 原始值 -> 物理量（转子侧）----
    static float rawToPos(int32_t raw)        { return raw / 32768.0f * 6.2831853f; }
    static float rawToSpeed(int16_t raw)      { return raw / 64.0f * 6.2831853f; }
    static float rawToTorque(int16_t raw)     { return raw / 2560.0f; }

private:
    SerialPort port_;
};