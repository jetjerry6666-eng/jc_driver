#ifndef ZLAC_H
#define ZLAC_H
#include <vector>
#include <iostream>
#include "message_define.h"

typedef enum {
    RSDO = 0b1100,
    TSDO = 0b1011,
} CANOpenFuncCode;

typedef enum {
    SDO_WRITE_1B = 0x2F,
    SDO_WRITE_2B = 0x2B,
    SDO_WRITE_3B = 0x27,
    SDO_WRITE_4B = 0x23,
    SDO_FDB = 0x60,
    SDO_READ_0B = 0x40,
    SDO_READ_1B = 0x4F,
    SDO_READ_2B = 0x4B,
    SDO_READ_3B = 0x47,
    SDO_READ_4B = 0x43,
    SDO_ERR_FDB = 0x80,
} SDOCommand;

unsigned ZLACSetSpeed(const std::vector<std::string> & input);
unsigned ZLACEnable(const std::vector<std::string> & input);
unsigned ZLACClearErr(const std::vector<std::string> & input);

void zlac_init(uint8_t slave_id, uint8_t passage, uint32_t motor_id);

uint8_t canopen_build_sdo_request(uint8_t *frame, SDOCommand cmd, uint16_t index, uint8_t subindex, uint32_t value);
void build_set_speed_msg(EtherCAT_Msg *TxMessage, uint8_t passage, uint16_t motor_id, int16_t speed_l, int16_t speed_r);
void build_clear_error(EtherCAT_Msg *TxMessage, uint8_t passage, uint16_t motor_id);
#endif //ZLAC_H
