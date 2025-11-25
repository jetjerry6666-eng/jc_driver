#ifndef MASTERSTACK_COMMAND_H
#define MASTERSTACK_COMMAND_H

#include <iostream>
#include <vector>
#include <unistd.h>
#include <chrono>

extern "C" {
#include "message_define.h"
#include "motor_control.h"
}
#include "transmit.h"

unsigned help(const std::vector<std::string> &);
unsigned EncosIdGet(const std::vector<std::string> & input);
unsigned EncosIdSet(const std::vector<std::string> & input);
unsigned EncosSetZero(const std::vector<std::string> & input);
unsigned EncosParamGet(const std::vector<std::string> & input);
unsigned EncosSpeedSet(const std::vector<std::string> & input);
unsigned EncosPositionSet(const std::vector<std::string> & input);

unsigned Test(const std::vector<std::string> & input);

int encos_get_param(uint8_t slave_id, uint8_t passage, uint8_t motor_id, uint8_t query_type, EncosParam* motor_param);
int encos_get_position(uint8_t slave_id, uint8_t passage, uint8_t motor_id, float* position);
#endif //MASTERSTACK_COMMAND_H
