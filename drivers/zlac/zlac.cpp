#include "zlac.h"
#include "transmit.h"
extern "C" {
#include "utils.h"
}

#define COB_ID(func_code, node_id)       ((func_code)<<7 | ((node_id)&0x7F))

enum {
    OD_INDEX_SPEED = 0x60FF,
    OD_SUB_INDEX_SPEED_L = 0x01,
    OD_SUB_INDEX_SPEED_R = 0x02,
    OD_SUB_INDEX_SPEED_LR = 0x03,
    OD_INDEX_CTRL = 0x6040,
};

unsigned ZLACEnable(const std::vector<std::string> & input)
{
    int slave_id;
    int motor_id;
    uint8_t passage;

    uint8_t retry = 3;
    switch (input.size()-1) {
        case 3:
            slave_id = std::stoi(input[1]);
            passage = std::stoi(input[2]);
            motor_id = std::stoi(input[3]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"ZlacEnable <SlaveId> <PassAge> <MotorId>\"\n";
            return 1;
    }
    zlac_init(slave_id, passage, motor_id);

    return 0;
}

unsigned ZLACClearErr(const std::vector<std::string> & input)
{
    int slave_id;
    int motor_id;
    uint8_t passage;

    uint8_t retry = 3;
    switch (input.size()-1) {
        case 3:
            slave_id = std::stoi(input[1]);
            passage = std::stoi(input[2]);
            motor_id = std::stoi(input[3]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"ZLACClearErr <SlaveId> <PassAge> <MotorId>\"\n";
            return 1;
    }

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    int ret = 0;
    const uint16_t id_resp = COB_ID(TSDO, motor_id);
    const uint8_t passage_resp = (passage+1)%6 - 1;

    tx_message.can_ide = 0;
    tx_message.motor[passage_resp].rtr = 0;
    tx_message.motor[passage_resp].id = id_resp;
    tx_message.motor[passage_resp].dlc = 0;
    build_clear_error(&tx_message, passage, motor_id);

resend:
    ret = ethercat_send_message_queue(slave_id, tx_message, &rx_message, 100);
    if (ret < 0) {
        JC_LOG("send message fail, ret = %d.", ret);
        return 0;
    }

    if (rx_message.motor[passage_resp].dlc == 8 && rx_message.motor[passage_resp].id == id_resp) {
        JC_LOG("Clear ZLACMotor Error Sucessfully.");
    } else if (retry > 0) {
        retry--;
        goto resend;
    }

    if (retry <= 0) {
        JC_LOG("response validation failed...");
        JC_LOG("dlc=%d, passage_resp=%d, id=%d.", rx_message.motor[passage_resp].dlc, passage_resp, rx_message.motor[passage_resp].id);
        dump_buffer(rx_message.motor[passage_resp].data, rx_message.motor[passage_resp].dlc);
    }

    return 0;
}

unsigned ZLACSetSpeed(const std::vector<std::string> & input)
{
    int slave_id;
    int motor_id;
    uint8_t passage;
    int16_t speed_l = 0;
    int16_t speed_r = 0;
    uint8_t retry = 3;
    switch (input.size()-1) {
        case 5:
            speed_r = std::stoi(input[5]);
        case 4:
            speed_l = std::stoi(input[4]);
        case 3:
            slave_id = std::stoi(input[1]);
            passage = std::stoi(input[2]);
            motor_id = std::stoi(input[3]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"ZlacSetSpeed <SlaveId> <PassAge> <MotorId> <Speed_L>(0) <Speed_R>(0)\"\n";
            return 1;
    }

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    int ret = 0;
    const uint16_t id_resp = COB_ID(TSDO, motor_id);
    const uint8_t passage_resp = (passage+1)%6 - 1;

    tx_message.can_ide = 0;
    tx_message.motor[passage_resp].rtr = 0;
    tx_message.motor[passage_resp].id = id_resp;
    tx_message.motor[passage_resp].dlc = 0;
    build_set_speed_msg(&tx_message, passage, motor_id, speed_l, speed_r);

resend:
    ret = ethercat_send_message_queue(slave_id, tx_message, &rx_message, 100);
    if (ret < 0) {
        JC_LOG("send message fail, ret = %d.", ret);
        return 0;
    }

    if (rx_message.motor[passage_resp].dlc == 8 && rx_message.motor[passage_resp].id == id_resp) {
        JC_LOG("Set ZLACMotor Speed Sucessfully: speedR=%d, speedL=%d.", speed_l, speed_r);
    } else if (retry > 0) {
        retry--;
        goto resend;
    }

    if (retry <= 0) {
        JC_LOG("response validation failed...");
        JC_LOG("dlc=%d, passage_resp=%d, id=%d.", rx_message.motor[passage_resp].dlc, passage_resp, rx_message.motor[passage_resp].id);
        dump_buffer(rx_message.motor[passage_resp].data, rx_message.motor[passage_resp].dlc);
    }

    return 0;
}

uint8_t canopen_build_sdo_request(uint8_t *frame, SDOCommand cmd, uint16_t index, uint8_t subindex, uint32_t value)
{
    if (frame == NULL) {
        JC_LOG("build sdo reuest fail, buffer is null.");
        return -1;
    }

    frame[0] = cmd;
    frame[1] = LOW_BYTE(index);
    frame[2] = HIGH_BYTE(index);
    frame[3] = subindex;
    frame[4] = LOW_BYTE(value);
    frame[5] = HIGH_BYTE(value);
    frame[6] = LOW_BYTE(value>>16);
    frame[7] = HIGH_BYTE(value>>16);

    return 0;
}

void zlac_init(uint8_t slave_id, uint8_t passage, uint32_t motor_id)
{
    const uint8_t init_cmd[][8] = {
        {0x2B, 0x0F, 0x20, 0x00, 0x01, 0x00, 0x00, 0x00},
        {0x2F, 0x60, 0x60, 0x00, 0x03, 0x00, 0x00, 0x00},
        {0x2B, 0x40, 0x60, 0x00, 0x06, 0x00, 0x00, 0x00},
        {0x2B, 0x40, 0x60, 0x00, 0x07, 0x00, 0x00, 0x00},
        {0x2B, 0x40, 0x60, 0x00, 0x0F, 0x00, 0x00, 0x00}
    };

    int retry = 3, ret = 0, cmd_inex = 0;
    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    const uint16_t id_resp = COB_ID(TSDO, motor_id);
    const uint8_t passage_resp_index = (passage+1)%6 - 1;
    const uint8_t passage_index = passage - 1;

    tx_message.can_ide = 0;
    tx_message.motor[passage_resp_index].rtr = 0;
    tx_message.motor[passage_resp_index].id = id_resp;
    tx_message.motor[passage_resp_index].dlc = 0;

    tx_message.motor[passage_index].rtr = 0;
    tx_message.motor[passage_index].id = COB_ID(RSDO, motor_id);
    tx_message.motor[passage_index].dlc = 8;

resend:
init_continue:
    memcpy(tx_message.motor[passage_index].data, init_cmd[cmd_inex], 8);
    ret = ethercat_send_message_queue(slave_id, tx_message, &rx_message, 100);
    if (ret < 0) {
        JC_LOG("send message fail, ret = %d.", ret);
        return;
    }

    if (rx_message.motor[passage_resp_index].dlc == 8 && rx_message.motor[passage_resp_index].id == id_resp) {
        cmd_inex++;
        if (cmd_inex < 5) {
            goto init_continue;
        } else {
            JC_LOG("Init ZLACMotor Sucessfully.");
        }
    } else if (retry > 0) {
        retry--;
        goto resend;
    }

    if (retry <= 0) {
        JC_LOG("response validation failed...");
        JC_LOG("dlc=%d, passage_resp_index=%d, id=%d.", rx_message.motor[passage_resp_index].dlc, passage_resp_index, rx_message.motor[passage_resp_index].id);
        dump_buffer(rx_message.motor[passage_resp_index].data, rx_message.motor[passage_resp_index].dlc);
    }
}

void build_set_speed_msg(EtherCAT_Msg *TxMessage, uint8_t passage, uint16_t motor_id, int16_t speed_l, int16_t speed_r)
{
    if (TxMessage == NULL) {
        JC_LOG("TxMessage is NULL.");
        return;
    }

    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = COB_ID(RSDO, motor_id);
    TxMessage->motor[passage-1].dlc = 8;

    uint32_t value = (((uint32_t)speed_l & 0xFFFF) << 16) | ((uint32_t)speed_r & 0xFFFF);
    canopen_build_sdo_request(TxMessage->motor[passage-1].data,
        SDO_WRITE_4B, OD_INDEX_SPEED, OD_SUB_INDEX_SPEED_LR, value);

    return;
}

void build_clear_error(EtherCAT_Msg *TxMessage, uint8_t passage, uint16_t motor_id)
{
    if (TxMessage == NULL) {
        JC_LOG("TxMessage is NULL.");
        return;
    }

    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = COB_ID(RSDO, motor_id);
    TxMessage->motor[passage-1].dlc = 8;

    canopen_build_sdo_request(TxMessage->motor[passage-1].data, SDO_WRITE_2B, OD_INDEX_CTRL, 0, 0x80);

    return;
}