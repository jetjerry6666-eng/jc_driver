#ifndef _DYP_H
#define _DYP_H
#include "stdint.h"
#include <iostream>
#include <vector>

unsigned DypTest(const std::vector<std::string> & input);

uint16_t dyp_e09_get_distance(const std::string& port, uint8_t slave_addr, uint8_t interface, uint32_t timed_out);
uint16_t dyp_e09_get_all_distance(const std::string& port, uint8_t slave_addr, uint16_t* distance, uint32_t timed_out);
#endif//_DYP_H