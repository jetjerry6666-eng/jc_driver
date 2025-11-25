#pragma once

#include <inttypes.h>
#include <string.h>

//********************************************//
//***********EtherCAT Message*****************//
//********************************************//
enum MessageType {
    ONESHOT,
    CONTINUED
};

#pragma pack(push, 1)

struct Motor_Msg
{
    uint32_t id;
    uint8_t rtr;
    uint8_t dlc;
    uint8_t data[8];
};

typedef struct
{
    uint8_t motor_num;
    uint8_t can_ide;
    struct Motor_Msg motor[6];
} EtherCAT_Msg;

#pragma pack(pop)
