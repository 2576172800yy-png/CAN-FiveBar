#ifndef ARM_CAN_PROTOCOL_H
#define ARM_CAN_PROTOCOL_H
#include <stdint.h>

enum {
    ARM_CAN_REV = 1,
    ARM_HEARTBEAT = 0x110,
    ARM_BEGIN = 0x111,
    ARM_POINT = 0x112,
    ARM_START = 0x113,
    ARM_STOP = 0x114,
    ARM_ENCODERS = 0x210,
    ARM_STATUS = 0x211,
    ARM_ACK = 0x212,
    ARM_CAPACITY = 512,
    ARM_LIMIT = 1716,
    ARM_MAX_STEP = 20
};

static inline uint16_t arm_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8);
}

static inline uint32_t arm_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
           (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static inline void arm_put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static inline void arm_put32(uint8_t *p, uint32_t value)
{
    arm_put16(p, (uint16_t)value);
    arm_put16(p + 2, (uint16_t)(value >> 16));
}
#endif
