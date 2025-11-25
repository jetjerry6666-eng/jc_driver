#include "encos.h"

unsigned help(const std::vector<std::string> &) {
    std::cout << "Available Commands:\n"
        << "\tMotorIdGet <SlaveId>\n"
        << "\tMotorIdSet <SlaveId> <MotorId> <NewMotorId>\n"
        << "\tMotorSetZero <SlaveId> <MotorId>\n"
        << "\tMotorParameterGet <SlaveId> <MotorId>\n"
        << "\tMotorSpeedSet <SlaveId> <PassAge> <MotorId> <Speed>(0) <Current>(500) <AckStatus>(2)\n"
        << "\tMotorPositionSet <SlaveId> <PassAge> <MotorId> <Position>(0) <Speed>(50) <Current>(500) <AckStatus>(2)\n";
    return 0;
}

unsigned Test(const std::vector<std::string> & input)
{
    int angle = std::stoi(input[1]);
    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    build_set_position_msg(&tx_message,  3, 3, -20, 30, 50, 0);
    ethercat_send_message_continue(0, tx_message);
    usleep(2*1000*1000);
    build_set_position_msg(&tx_message,  3, 3, 0, 30, 50, 0);
    ethercat_send_message_continue(0, tx_message);
    usleep(1*1000*1000);
    build_set_position_msg(&tx_message,  3, 3, 20, 30, 50, 0);
    ethercat_send_message_continue(1, tx_message);
    usleep(2*1000*1000);
    build_set_position_msg(&tx_message,  3, 3, 0, 30, 50, 0);
    ethercat_send_message_continue(1, tx_message);

    usleep(1*1000*1000);
    build_set_position_msg(&tx_message,  6, 6, 20, 30, 50, 0);
    ethercat_send_message_continue(1, tx_message);
    usleep(1*1000*1000);
    build_set_position_msg(&tx_message,  6, 6, 0, 30, 50, 0);
    ethercat_send_message_continue(1, tx_message);
    usleep(1*1000*1000);
    build_set_position_msg(&tx_message,  6, 6, -20, 30, 50, 0);
    ethercat_send_message_continue(1, tx_message);
    usleep(1*1000*1000);

    return 0;
}

unsigned EncosSetZero(const std::vector<std::string> & input)
{
    int slaveId;
    int passage;
    int motor_id;

    switch (input.size()-1) {
        case 3:
            slaveId = std::stoi(input[1]);
            passage = std::stoi(input[2]);
            motor_id = std::stoi(input[3]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"EncosSetZero <SlaveId> <Passage> <MotorId>\"\n";
            return 1;
    }

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    int retry = 5;
    int ret = 0;
    EncosCommFbd commFbd;

    build_setting_msg(&tx_message, passage, motor_id, 0x03);
resend:
    ret = ethercat_send_message_queue(slaveId, tx_message, &rx_message, 500);
    if (ret < 0) {
        JC_LOG("send message fail, ret = %d", ret);
        return 0;
    }

    uint8_t passage_index = passage -1;
    ret = parse_broadcast_frame(rx_message.motor[passage_index].data, rx_message.motor[passage_index].dlc, &commFbd);
    if (rx_message.motor[passage_index].data, rx_message.motor[passage_index].dlc == 4 &&
        rx_message.motor[passage_index].data, rx_message.motor[passage_index].data[2] == 0x01 &&
        rx_message.motor[passage_index].data, rx_message.motor[passage_index].data[3] == 0x03) {
        JC_LOG("reset motor zero-point sucessed");
    } else if (retry > 0) {
        retry--;
        goto resend;
    }

    if (retry <= 0) {
        JC_LOG("rx message parse fail...");
        dump_buffer(rx_message.motor[passage_index].data, rx_message.motor[passage_index].dlc);
    }

    return 0;
}

unsigned EncosParamGet(const std::vector<std::string> & input)
{
    const char* param_info[] = {
        "reserve",
        "motor_angle_actual",
        "motor_speed_actual",
        "motor_current_actual",
        "motor_power",
        "motor_acceleration",
        "motor_linkage_KP",
        "motor_speed_KI",
        "motor_feedback_KP",
        "motor_feedback_KD",
    };
    int slave_id, motor_id, passage, query_type;

    switch (input.size()-1) {
        case 4:
            slave_id = std::stoi(input[1]);
            passage = std::stoi(input[2]);
            motor_id = std::stoi(input[3]);

            if (passage > 6 || passage < 1) {
                passage = 1;
            }
            query_type = std::stoi(input[4]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"MotorParameterGet <slaveId> <passage> <MotorId> <QueryType>\"\n";
            return 1;
    }

    int retry = 5;
    int ret;
    EncosParam motor_param;
    do {
        ret = encos_get_param(slave_id, passage, motor_id, query_type, &motor_param);
        retry--;
    } while(ret !=0 && retry >0);

    if (ret < 0) {
        return 1;
    } else {
        float param = 0.0f;
        printf("motor id: %d\n", motor_id);
        switch (query_type) {
        case ENCOS_PARAM_POSITION:
            param = motor_param.angle_actual_float;
            break;
        case ENCOS_PARAM_VELOCITY:
            param = motor_param.speed_actual_float;
            break;
        case ENCOS_PARAM_CURRENT:
            param = motor_param.current_actual_float;
            break;
        case ENCOS_PARAM_POWER:
            param = motor_param.power;
            break;
        case ENCOS_PARAM_ACCELERATION:
            param = motor_param.acceleration;
            break;
        case ENCOS_PARAM_FLUX_OBS_GAIN:
            param = motor_param.linkage_KP;
            break;
        case ENCOS_PARAM_DIST_COMP_COEF:
            param = motor_param.speed_KI;
            break;
        case ENCOS_PARAM_FB_COMP_COEF:
            param = motor_param.feedback_KP;
            break;
        case ENCOS_PARAM_DAMPING_COEF:
            param = motor_param.feedback_KD;
            break;
        default:
            break;
        }
        printf("%s: %.3f\n", param_info[query_type], param);
    }

    return 0;
}

unsigned EncosIdGet(const std::vector<std::string> & input)
{
    int retry = 5;
    int slaveId;
    switch (input.size()-1) {
        case 1:
            slaveId = std::stoi(input[1]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"EncosIdGet <SlaveId>\"\n";
            return 1;
    }

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    build_read_id_msg(&tx_message);
    int ret = 0;
    EncosCommFbd commFbd;
resend:
    ret = ethercat_send_message_queue(slaveId, tx_message, &rx_message, 100);
    if (ret < 0) {
        JC_LOG("send message fail, ret = %d\n", ret);
        return 0;
    }

    ret = parse_broadcast_frame(rx_message.motor[0].data, rx_message.motor[0].dlc, &commFbd);
    if (ret == 0) {
        printf("motor id: %d\n", commFbd.motor_id);
    } else if (retry > 0) {
        retry--;
        goto resend;
    }

    if (retry <= 0) {
        JC_LOG("rx message parse fail...");
        dump_buffer(rx_message.motor[0].data, rx_message.motor[0].dlc);
    }

    return 0;
}

unsigned EncosIdSet(const std::vector<std::string> & input)
{
    int slaveId;
    int motor_id,  motor_id_new;
    int retry = 5;
    switch (input.size()-1) {
        case 3:
            slaveId = std::stoi(input[1]);
            motor_id = std::stoi(input[2]);
            motor_id_new = std::stoi(input[3]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"EncosIdSet <SlaveId> <OldMotorId> <NewMotorId>\"\n";
            return 1;
    }

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    build_id_setting_msg(&tx_message, motor_id, motor_id_new);
    int ret = 0;
    EncosCommFbd commFbd;
resend:
    ret = ethercat_send_message_queue(slaveId, tx_message, &rx_message, 100);
    if (ret < 0) {
        JC_LOG("send message fail, ret = %d", ret);
        return 0;
    }

    ret = parse_broadcast_frame(rx_message.motor[0].data, rx_message.motor[0].dlc, &commFbd);
    if (rx_message.motor[0].data, rx_message.motor[0].dlc == 4 &&
        rx_message.motor[0].data, rx_message.motor[0].data[2] == 0x01 &&
        rx_message.motor[0].data, rx_message.motor[0].data[3] == 0x04) {
        JC_LOG("reset motor id sucessed, new motor id=%d", commFbd.motor_id);
    } else if (retry > 0) {
        retry--;
        goto resend;
    }

    if (retry <= 0) {
        JC_LOG("rx message parse fail...");
        dump_buffer(rx_message.motor[0].data, rx_message.motor[0].dlc);
    }

    return 0;
}

unsigned EncosSpeedSet(const std::vector<std::string> & input)
{
    int slaveId;
    int motor_id ;
    float spd = 0;
    uint8_t passage;
    uint16_t cur = 500;
    uint8_t ack_status = 0;
    switch (input.size()-1) {
        case 6:
            ack_status = std::stoi(input[6]);
        case 5:
            cur = std::stoi(input[5]);
        case 4:
            spd = std::stof(input[4]);
        case 3:
            slaveId = std::stoi(input[1]);
            passage = std::stoi(input[2]);
            motor_id = std::stoi(input[3]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"EncosSpeedSet <SlaveId> <PassAge> <OldMotorId> <Speed>(0) <Current>(500) <AckStatus>(2)\"\n";
            return 1;
    }

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    build_set_speed_msg(&tx_message,passage ,motor_id, spd, cur, ack_status);
    ethercat_send_message_continue(slaveId, tx_message);

    return 0;
}

unsigned EncosPositionSet(const std::vector<std::string> & input)
{
    int slaveId;
    int motor_id;
    float pos = 0;
    uint8_t passage;
    uint16_t spd = 50;
    uint16_t cur = 500;
    uint8_t ack_status = 0;
    switch (input.size()-1) {
        case 7:
            ack_status = std::stoi(input[7]);
        case 6:
            cur = std::stoi(input[6]);
        case 5:
            spd = std::stoi(input[5]);
        case 4:
            pos = std::stof(input[4]);
        case 3:
            slaveId = std::stoi(input[1]);
            passage = std::stoi(input[2]);
            motor_id = std::stoi(input[3]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"EncosPositionSet <SlaveId> <PassAge> <MotorId> <Position>(0) <Speed>(50) <Current>(500) <AckStatus>(2)\"\n";
            return 1;
    }

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    build_set_position_msg(&tx_message, passage, motor_id, pos, spd, cur, ack_status);
    ethercat_send_message_continue(slaveId, tx_message);

    return 0;
}

unsigned EncosTest(float angle)
{
    int slaveId = 0;
    int motor_id = 1;
    float pos = -angle;
    uint8_t passage = 1;
    uint16_t spd = 50;
    uint16_t cur = 500;
    uint8_t ack_status = 0x2;

    EtherCAT_Msg tx_message = {0}, rx_message = {0};
    build_set_position_msg(&tx_message,passage, motor_id, pos, spd, cur, ack_status);
    ethercat_send_message_queue(slaveId, tx_message, &rx_message, 100);
    return 0;
}

int encos_get_param(uint8_t slave_id, uint8_t passage, uint8_t motor_id, uint8_t query_type, EncosParam* motor_param)
{
    EtherCAT_Msg tx_message = {0}, rx_message = {0};

    build_get_param_msg(&tx_message, passage, motor_id, query_type);
    int ret = ethercat_send_message_queue(slave_id, tx_message, &rx_message, 100);

    if (ret < 0) {
        JC_LOG("send message fail, ret = %d", ret);
        return ret;
    }

    int motor_index = passage - 1;
    if (rx_message.motor[motor_index].dlc == 0||
        rx_message.motor[motor_index].id != motor_id ||
        rx_message.motor[motor_index].data[1] != query_type || rx_message.motor[motor_index].data[0] != QUERY_RESP_CMD<<5) {
        JC_LOG("rx message parse fail, ret = %d", ret);
        dump_buffer(rx_message.motor[motor_index].data, rx_message.motor[motor_index].dlc);
        ret = -1;
    } else {
        ret = parse_response_frame(rx_message.motor[motor_index].data, rx_message.motor[motor_index].dlc, QA_MODE, motor_param);
    }

    return ret;
}

int encos_get_position(uint8_t slave_id, uint8_t passage, uint8_t motor_id, float* position)
{
    int retry = 5;
    int ret;
    EncosParam motor_param;
    do {
        ret = encos_get_param(slave_id, passage, motor_id, ENCOS_PARAM_POSITION, &motor_param);
        retry--;
    } while(ret !=0 && retry >0);

    if (ret < 0) {
        return -1;
    } else {
        *position = motor_param.angle_actual_float;
    }

    return 0;
}
