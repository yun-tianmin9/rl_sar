#include "crc32.hpp"

uint32_t crc32_mpeg2(const uint8_t* data, size_t len)
{
    const uint32_t poly = 0x04C11DB7u;      // 标准 CRC-32 多项式
    uint32_t crc = 0xFFFFFFFFu;             // 初值全 1

    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint32_t)data[i] << 24;     // 把当前字节顶到最高位
        for (int bit = 0; bit < 8; ++bit) { // 逐位处理 8 次
            if (crc & 0x80000000u)          // 最高位是 1？
                crc = (crc << 1) ^ poly;    //   左移后异或多项式
            else
                crc <<= 1;                  //   否则只左移
        }
    }
    return crc;   // 注意：最后【不】异或 0xFFFFFFFF（这是 MPEG2 和普通 CRC32 的区别）
}