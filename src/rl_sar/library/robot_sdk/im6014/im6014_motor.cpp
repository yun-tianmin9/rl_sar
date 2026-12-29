#include "im6014_motor.hpp"
#include "crc32.hpp"
#include <cstring>   // memcpy

// 发送控制指令（只发不收）
void IM6014Motor::sendCommand(uint8_t id, Mode mode,
                              float torque_nm, float speed_rad_s, float pos_rad,
                              float kp, float kd, bool timeout_protect)
{
    uint8_t frame[20] = {0};

    frame[0] = 0xFE;   // 帧头
    frame[1] = 0xEE;

    // 字节2：低4位=ID | bit4~6=模式 | bit7=超时保护
    frame[2] = (id & 0x0F) | ((uint8_t)mode << 4) | (timeout_protect ? 0x80 : 0x00);
    frame[3] = 0;      // 保留

    // 物理量 -> 原始值
    int16_t tor  = torqueToRaw(torque_nm);
    int16_t spd  = speedToRaw(speed_rad_s);
    int32_t pos  = posToRaw(pos_rad);
    int16_t kp_r = kpToRaw(kp);
    int16_t kd_r = kdToRaw(kd);

    // 小端写入各字段
    memcpy(&frame[4],  &tor,  2);
    memcpy(&frame[6],  &spd,  2);
    memcpy(&frame[8],  &pos,  4);
    memcpy(&frame[12], &kp_r, 2);
    memcpy(&frame[14], &kd_r, 2);

    // CRC32 覆盖字节 0~15
    uint32_t crc = crc32_mpeg2(frame, 16);
    memcpy(&frame[16], &crc, 4);

    port_.writeBytes(frame, 20);
}

// 发送指令并读取反馈
bool IM6014Motor::sendCommandWithFeedback(uint8_t id, Mode mode,
                                          float torque_nm, float speed_rad_s, float pos_rad,
                                          float kp, float kd, Feedback& fb)
{
    sendCommand(id, mode, torque_nm, speed_rad_s, pos_rad, kp, kd);

    uint8_t reply[26] = {0};
    int n = port_.readBytes(reply, 26, 1);          // 等 1ms
    if (n != 26) return false;                       // 没读满一帧
    if (reply[0] != 0xFC || reply[1] != 0xEE) return false;  // 帧头不对

    // 校验回复 CRC（覆盖字节 2~21，不含帧头）
    uint32_t crc_rx;
    memcpy(&crc_rx, &reply[22], 4);
    if (crc_rx != crc32_mpeg2(&reply[2], 20)) return false;

    // 解析反馈
    fb.id = reply[2] & 0x0F;
    memcpy(&fb.torque_raw,   &reply[4], 2);
    memcpy(&fb.speed_raw,    &reply[6], 2);
    memcpy(&fb.position_raw, &reply[8], 4);
    return true;
}