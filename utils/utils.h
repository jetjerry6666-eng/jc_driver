#ifndef UTILS_H
#define UTILS_H
#include "stdint.h"
#include "stdio.h"

#define JC_LOG(fmt, ...) printf("%s(line %d): " fmt "\n", __func__, __LINE__, ##__VA_ARGS__)

#define HIGH_BYTE(x)  ((uint8_t)(((x) >> 8) & 0xFF))
#define LOW_BYTE(x)   ((uint8_t)((x) & 0xFF))

void dump_buffer(uint8_t* buffer, uint32_t length);
uint16_t modbus_crc16(const uint8_t *data, size_t length);
#endif //UTILS_H