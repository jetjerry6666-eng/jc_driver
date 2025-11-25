#ifndef OMNIPICKER_H
#define OMNIPICKER_H
#include <vector>
#include <iostream>

unsigned OmniPickerSetPos(const std::vector<std::string> & input);
unsigned OmniPickerGetParam(const std::vector<std::string> & input);
void omnipicker_set_pos(uint32_t motor_id, float pos, float force, float velocity, float accel, float decel);
#endif //OMNIPICKER_H
