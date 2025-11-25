#include "dyp.h"
#include "serial.h"
#include <iostream>
#include <unistd.h>
#include <filesystem>
extern "C" {
#include "utils.h"
}
namespace fs = std::filesystem;

#define IF_BASE (0x106)

unsigned DypTest(const std::vector<std::string>& input)
{
    if (input.empty()) {
        JC_LOG("No serial device specified.");
        return 1;
    }

    const std::string& port = input[1];
    uint16_t distance[8] = {0};
    uint16_t ret = dyp_e09_get_all_distance(port, 0x01, distance, 500);
    if (ret == 0) {
        for (int i = 0; i < 4 ;i++) {
            JC_LOG("D%d: %dmm, D%d: %dmm", 2*i, distance[2*i], 2*i+1, distance[2*i+1]);
        }
    }
    return 0;
}

uint16_t dyp_e09_get_distance(const std::string& port, uint8_t slave_addr, uint8_t interface, uint32_t timed_out)
{
    if (!fs::exists(port)) {
        JC_LOG("Serial device %s does not exist!", port.c_str());
        return -1;
    }

    serial::Serial* serial_if = new serial::Serial(port, 115200, serial::Timeout::simpleTimeout(1000));
    if (serial_if->isOpen()) {
        JC_LOG("Serial port %s opened successfully!", port.c_str());
    } else {
        JC_LOG("Failed to open serial port %s!", port.c_str());
        return 1;
    }
    if (!serial_if || !serial_if->isOpen()) {
        JC_LOG("Serial not initialized!");
        return -1;
    }

    uint8_t sleep_time = 0;
    uint16_t addr = IF_BASE + interface - 1;
    uint8_t cmd[8] = {slave_addr, 0x03, 0x00, 0x00, 0x00, 0x01};
    uint8_t response[8] = {0};

    cmd[2] = HIGH_BYTE(addr);
    cmd[3] = LOW_BYTE(addr);

    uint16_t crc = modbus_crc16(cmd, 6);
    cmd[6] = LOW_BYTE(crc);
    cmd[7] = HIGH_BYTE(crc);

    serial_if->write(cmd, sizeof(cmd));
    uint8_t expected_len = 7;

    while (serial_if->available() < expected_len && sleep_time < timed_out) {
        sleep_time++;
        usleep(1000);
    }

    if (serial_if->available() >= expected_len) {
        serial_if->read(response, expected_len);
        uint16_t distance = ((uint16_t)response[3] << 8) | response[4];
        return distance;
    } else {
        JC_LOG("get distance error: available_length = %ld", serial_if->available());
    }

    return -1;
}

uint16_t dyp_e09_get_all_distance(const std::string& port, uint8_t slave_addr, uint16_t* distance, uint32_t timed_out)
{
    if (!fs::exists(port)) {
        JC_LOG("Serial device %s does not exist!", port.c_str());
        return -1;
    }

    serial::Serial* serial_if = new serial::Serial(port, 115200, serial::Timeout::simpleTimeout(1000));
    if (!serial_if->isOpen()) {
        JC_LOG("Failed to open serial port %s!", port.c_str());
        return -1;
    }

    uint8_t sleep_time = 0;
    uint8_t cmd[8] = {slave_addr, 0x03, 0x01, 0x06, 0x00, 0x08};
    uint8_t response[21] = {0};

    uint16_t crc = modbus_crc16(cmd, 6);
    cmd[6] = LOW_BYTE(crc);
    cmd[7] = HIGH_BYTE(crc);

    serial_if->write(cmd, sizeof(cmd));
    uint8_t expected_len = 21;

    while (serial_if->available() < expected_len && sleep_time < timed_out) {
        sleep_time++;
        usleep(1000);
    }

    if (serial_if->available() >= expected_len) {
        serial_if->read(response, expected_len);
        for (int i=0; i<8; i++) {
            distance[i] = ((uint16_t)response[3+i*2] << 8) | response[4+i*2];
        }
        return 0;
    } else {
        JC_LOG("get distance error: available_length = %ld", serial_if->available());
    }

    return -1;
}