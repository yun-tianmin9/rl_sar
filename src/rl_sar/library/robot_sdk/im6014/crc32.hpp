#pragma once
#include <cstdint>
#include <cstddef>

// CRC32-MPEG2：初值 0xFFFFFFFF，多项式 0x04C11DB7，不反转、不异或
uint32_t crc32_mpeg2(const uint8_t* data, size_t len);