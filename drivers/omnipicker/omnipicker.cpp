#include "omnipicker.h"
#include "message_define.h"
#include "transmit.h"

#define CLAMP(value, min, max) ((value) < (min) ? (min) : ((value) > (max) ? (max) : (value)))

void omnipicker_set_pos(uint32_t motor_id, float pos, float force, float velocity, float accel, float decel)
{
    uint8_t _pos = 0, _force = 0, _velocity = 0, _accel = 0, _decel = 0;
    pos = CLAMP(pos, 0, 1.0f);
    force = CLAMP(force, 0, 1.0f);
    velocity = CLAMP(velocity, 0, 1.0f);
    accel = CLAMP(accel, 0, 1.0f);
    decel = CLAMP(decel, 0, 1.0f);

    _pos = (uint8_t)(0xFF * pos);
    _force = (uint8_t)(0xFF * force);
    _velocity = (uint8_t)(0xFF * velocity);
    _accel = (uint8_t)(0xFF * accel);
    _decel = (uint8_t)(0xFF * decel);

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    tx_message.can_ide = 0;
    tx_message.motor[0].rtr = 0;
    tx_message.motor[0].id = motor_id;
    tx_message.motor[0].dlc = 8;

    tx_message.motor[0].data[0] = 0x00;     // Reserved field, set to 0
    tx_message.motor[0].data[1] = _pos;     // Target position, range 0x00~0xFF (0x00 = fully closed, 0xFF = fully open)
    tx_message.motor[0].data[2] = _force;   // Target force, range 0x00~0xFF (0xFF = maximum force)
    tx_message.motor[0].data[3] = _velocity;// Target velocity, range 0x00~0xFF (0xFF = maximum velocity)
    tx_message.motor[0].data[4] = _accel;   // Target acceleration, range 0x00~0xFF (0xFF = maximum acceleration)
    tx_message.motor[0].data[5] = _decel;   // Target deceleration, range 0x00~0xFF (0xFF = maximum deceleration)
    tx_message.motor[0].data[6] = 0x00;     // Reserved field, set to 0
    tx_message.motor[0].data[7] = 0x00;     // Reserved field, set to 0

    ethercat_send_message_queue(0, tx_message, &rx_message, 100);
}

unsigned OmniPickerGetParam(const std::vector<std::string> & input)
{
    std::cout << "Command to be implemented \n";
    return 0;
}

unsigned OmniPickerSetPos(const std::vector<std::string> & input)
{
    int motor_id;
    float position, force = 0.5, velocity = 0.5, accel = 0.5, decel = 0.5;
    switch (input.size()-1) {
        case 2:
            motor_id = std::stoi(input[1]);
            position = std::stof(input[2]);
            break;
        case 3:
            motor_id = std::stoi(input[1]);
            position = std::stof(input[2]);
            force = std::stof(input[3]);
            break;
        case 4:
            motor_id = std::stoi(input[1]);
            position = std::stof(input[2]);
            force = std::stof(input[3]);
            velocity = std::stof(input[4]);
            break;
        case 5:
            motor_id = std::stoi(input[1]);
            position = std::stof(input[2]);
            force = std::stof(input[3]);
            velocity = std::stof(input[4]);
            accel = std::stof(input[5]);
            break;
        case 6:
            motor_id = std::stoi(input[1]);
            position = std::stof(input[2]);
            force = std::stof(input[3]);
            velocity = std::stof(input[4]);
            accel = std::stof(input[5]);
            decel = std::stof(input[6]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"PickerSetPos <MotorId> <position> [force] [velocity] [acceleration] [deceleration]\"\n"<<
                      "\tMotorId:uint32_t, position:float, 0~1\n"<<
                      "\force:float, 0~1, velocity:float, 0~1, acceleration:float, 0~1, deceleration:float, 0~1\n";
            return 1;
    }

    omnipicker_set_pos(motor_id, position, force, velocity, accel, decel);

    return 0;
}