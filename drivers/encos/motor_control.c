#include "motor_control.h"
#include "utils.h"

#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 50.0f
#define POS_MIN -12.5f
#define POS_MAX 12.5f
#define SPD_MIN -18.0f
#define SPD_MAX 18.0f
#define T_MIN -30.0f
#define T_MAX 30.0f
#define I_MIN -30.0f
#define I_MAX 30.0f

union RV_TypeConvert
{
    float to_float;
    int to_int;
    unsigned int to_uint;
    uint8_t buf[4];
} rv_type_convert;

union RV_TypeConvert2
{
    int16_t to_int16;
    uint16_t to_uint16;
    uint8_t buf[2];
} rv_type_convert2;

EncosCommFbd motor_comm_fbd;
EncosParam rv_motor_msg[6];

/**
 * @brief   MOTOR SETTING
 * @param   cmd :
 *              0x00:NON
 *              0x01:set the communication mode to automatic feedback.
 *              0x02:set the communication mode to response.
 *              0x03:set the current position to zero.
 */
void build_setting_msg(EtherCAT_Msg *TxMessage, uint8_t passage, uint16_t motor_id, uint8_t cmd)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].id = 0x7FF;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].dlc = 4;

    if (cmd == 0)
        return;

    TxMessage->motor[passage-1].data[0] = motor_id >> 8;
    TxMessage->motor[passage-1].data[1] = motor_id & 0xff;
    TxMessage->motor[passage-1].data[2] = 0x00;
    TxMessage->motor[passage-1].data[3] = cmd;
}

/**
 * @brief Reset Motor ID
 */
void build_id_reset_msg(EtherCAT_Msg *TxMessage)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[0].id = 0x7FF;
    TxMessage->motor[0].dlc = 6;
    TxMessage->motor[0].rtr = 0;

    TxMessage->motor[0].data[0] = 0x7F;
    TxMessage->motor[0].data[1] = 0x7F;
    TxMessage->motor[0].data[2] = 0x00;
    TxMessage->motor[0].data[3] = 0x05;
    TxMessage->motor[0].data[4] = 0x7F;
    TxMessage->motor[0].data[5] = 0x7F;
}

/**
 * @brief set motor new ID
 */
void build_id_setting_msg(EtherCAT_Msg *TxMessage, uint16_t motor_id, uint16_t motor_id_new)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[0].id = 0x7FF;
    TxMessage->motor[0].dlc = 6;
    TxMessage->motor[0].rtr = 0;

    TxMessage->motor[0].data[0] = motor_id >> 8;
    TxMessage->motor[0].data[1] = motor_id & 0xff;
    TxMessage->motor[0].data[2] = 0x00;
    TxMessage->motor[0].data[3] = 0x04;
    TxMessage->motor[0].data[4] = motor_id_new >> 8;
    TxMessage->motor[0].data[5] = motor_id_new & 0xff;
}

/**
 * @brief read motor communication mode
 */
void build_read_comm_mode_msg(EtherCAT_Msg *TxMessage, uint16_t motor_id)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[0].rtr = 0;
    TxMessage->motor[0].id = 0x7FF;
    TxMessage->motor[0].dlc = 4;

    TxMessage->motor[0].data[0] = motor_id >> 8;
    TxMessage->motor[0].data[1] = motor_id & 0xff;
    TxMessage->motor[0].data[2] = 0x00;
    TxMessage->motor[0].data[3] = 0x81;
}

/**
 * @brief read motor ID
 */
void build_read_id_msg(EtherCAT_Msg *TxMessage)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[0].rtr = 0;
    TxMessage->motor[0].id = 0x7FF;
    TxMessage->motor[0].dlc = 4;

    TxMessage->motor[0].data[0] = 0xFF;
    TxMessage->motor[0].data[1] = 0xFF;
    TxMessage->motor[0].data[2] = 0x00;
    TxMessage->motor[0].data[3] = 0x82;
}

/**
 * @brief  set motor control
 * @param
 *      motor_id: 1~0x7FE
 *      kp:     0~500
 *      kd:     0~50
 *      pos:    -12.5rad~12.5rad
 *      spd:    -18rad/s~18rad/s
 *      tor:    -30Nm~30Nm
 */
void build_control_msg(EtherCAT_Msg *TxMessage,uint8_t passage,uint16_t motor_id, float kp, float kd, float pos, float spd, float tor)
{
    int kp_int;
    int kd_int;
    int pos_int;
    int spd_int;
    int tor_int;

    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 8;

    if (kp > KP_MAX)
        kp = KP_MAX;
    else if (kp < KP_MIN)
        kp = KP_MIN;
    if (kd > KD_MAX)
        kd = KD_MAX;
    else if (kd < KD_MIN)
        kd = KD_MIN;
    if (pos > POS_MAX)
        pos = POS_MAX;
    else if (pos < POS_MIN)
        pos = POS_MIN;
    if (spd > SPD_MAX)
        spd = SPD_MAX;
    else if (spd < SPD_MIN)
        spd = SPD_MIN;
    if (tor > T_MAX)
        tor = T_MAX;
    else if (tor < T_MIN)
        tor = T_MIN;

    kp_int = float_to_uint(kp, KP_MIN, KP_MAX, 12);
    kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 9);
    pos_int = float_to_uint(pos, POS_MIN, POS_MAX, 16);
    spd_int = float_to_uint(spd, SPD_MIN, SPD_MAX, 12);
    tor_int = float_to_uint(tor, T_MIN, T_MAX, 12);

    TxMessage->motor[passage-1].data[0] = 0x00 | (kp_int >> 7);                             // kp5
    TxMessage->motor[passage-1].data[1] = ((kp_int & 0x7F) << 1) | ((kd_int & 0x100) >> 8); // kp7+kd1
    TxMessage->motor[passage-1].data[2] = kd_int & 0xFF;
    TxMessage->motor[passage-1].data[3] = pos_int >> 8;
    TxMessage->motor[passage-1].data[4] = pos_int & 0xFF;
    TxMessage->motor[passage-1].data[5] = spd_int >> 4;
    TxMessage->motor[passage-1].data[6] = (spd_int & 0x0F) << 4 | (tor_int >> 8);
    TxMessage->motor[passage-1].data[7] = tor_int & 0xff;
}

/**
 * @brief set motor position
 * @param
 *      motor_id:   1~0x7FE
 *      pos:    float
 *      spd:    0~18000
 *      cur:    0~3000
 *      ack_status: 0~3
 */
void build_set_position_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, float pos, uint16_t spd, uint16_t cur, uint8_t ack_status)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 8;

    if (ack_status > 3)
        return;

    rv_type_convert.to_float = pos;
    TxMessage->motor[passage-1].data[0] = 0x20 | (rv_type_convert.buf[3] >> 3);
    TxMessage->motor[passage-1].data[1] = (rv_type_convert.buf[3] << 5) | (rv_type_convert.buf[2] >> 3);
    TxMessage->motor[passage-1].data[2] = (rv_type_convert.buf[2] << 5) | (rv_type_convert.buf[1] >> 3);
    TxMessage->motor[passage-1].data[3] = (rv_type_convert.buf[1] << 5) | (rv_type_convert.buf[0] >> 3);
    TxMessage->motor[passage-1].data[4] = (rv_type_convert.buf[0] << 5) | (spd >> 10);
    TxMessage->motor[passage-1].data[5] = (spd & 0x3FC) >> 2;
    TxMessage->motor[passage-1].data[6] = (spd & 0x03) << 6 | (cur >> 6);
    TxMessage->motor[passage-1].data[7] = (cur & 0x3F) << 2 | ack_status;
}

/**
 * @brief set motor speed
 * @param
 *      motor_id:   1~0x7FE
 *      spd:    -18000~18000
 *      cur:    0~3000
 *      ack_status: 0~3
 */
void build_set_speed_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, float spd, uint16_t cur, uint8_t ack_status)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 7;

    rv_type_convert.to_float = spd;
    TxMessage->motor[passage-1].data[0] = 0x40 | ack_status;
    TxMessage->motor[passage-1].data[1] = rv_type_convert.buf[3];
    TxMessage->motor[passage-1].data[2] = rv_type_convert.buf[2];
    TxMessage->motor[passage-1].data[3] = rv_type_convert.buf[1];
    TxMessage->motor[passage-1].data[4] = rv_type_convert.buf[0];
    TxMessage->motor[passage-1].data[5] = cur >> 8;
    TxMessage->motor[passage-1].data[6] = cur & 0xff;
}

/**
 * @brief set motor current and torque
 * @param
 *      motor_id:   1~0x7FE
 *      cur:    -3000~3000
 *      ctrl_status:
 *          0:current control
 *          1:torque control
 *          2:variable damping brake control(also call full brake)
 *          3:dynamic brake control
 *          4:regenerative brake control
 *          5:NON
 *          6:NON
 *          7:NON
 *      ack_status: 0~3
 */
void build_set_cur_tor_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, int16_t cur_tor, uint8_t ctrl_status, uint8_t ack_status)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 3;

    if (ack_status > 3)
        return;
    if (ctrl_status > 7)
        return;

    // enter torque control mode or brake mode
    if (ctrl_status) {
        if (cur_tor > 3000)
            cur_tor = 3000;
        else if (cur_tor < -3000)
            cur_tor = -3000;
    } else {
        if (cur_tor > 2000)
            cur_tor = 2000;
        else if (cur_tor < -2000)
            cur_tor = -2000;
    }

    TxMessage->motor[passage-1].data[0] = 0x60 | ctrl_status << 2 | ack_status;
    TxMessage->motor[passage-1].data[1] = cur_tor >> 8;
    TxMessage->motor[passage-1].data[2] = cur_tor & 0xff;
}

/**
 * @brief set motor acceleration
 * @param
 *      motor_id:   1~0x7FE
 *      acc:    0~2000
 *      ack_status: 0~3
 */
void build_set_accel_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, uint16_t acc, uint8_t ack_status)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 4;

    if (ack_status > 2)
        return;
    if (acc > 2000)
        acc = 2000;

    TxMessage->motor[passage-1].data[0] = 0xC0 | ack_status;
    TxMessage->motor[passage-1].data[1] = 0x01;
    TxMessage->motor[passage-1].data[2] = acc >> 8;
    TxMessage->motor[passage-1].data[3] = acc & 0xff;
}

/**
 * @brief set motor linkage and speedKI
 * @param
 *      motor_id:   1~0x7FE
 *      linkage:    0~10000
 *      speedKI:    0~10000
 *      ack_status: 0/1
 */
void build_set_linkage_speedKI_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, uint16_t linkage, uint16_t speedKI, uint8_t ack_status)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 6;

    if (ack_status > 2)
        return;
    if (linkage > 10000)
        linkage = 10000;
    if (speedKI > 10000)
        speedKI = 10000;

    TxMessage->motor[passage-1].data[0] = 0xC0 | ack_status;
    TxMessage->motor[passage-1].data[1] = 0x02;
    TxMessage->motor[passage-1].data[2] = linkage >> 8;
    TxMessage->motor[passage-1].data[3] = linkage & 0xff;
    TxMessage->motor[passage-1].data[4] = speedKI >> 8;
    TxMessage->motor[passage-1].data[5] = speedKI & 0xff;
}

/**
 * @brief set motor feedback KP and KD
 * @param
 *      motor_id:   1~0x7FE
 *      fdbKP:  0~10000
 *      fbdKD:  0~10000
 */
void set_motor_feedbackKP_KD(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, uint16_t fdbKP, uint16_t fdbKD, uint8_t ack_status)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 6;

    if (ack_status > 2)
        return;
    if (fdbKP > 10000)
        fdbKP = 10000;
    if (fdbKD > 10000)
        fdbKD = 10000;

    TxMessage->motor[passage-1].data[0] = 0xC0 | ack_status;
    TxMessage->motor[passage-1].data[1] = 0x03;
    TxMessage->motor[passage-1].data[2] = fdbKP >> 8;
    TxMessage->motor[passage-1].data[3] = fdbKP & 0xff;
    TxMessage->motor[passage-1].data[4] = fdbKD >> 8;
    TxMessage->motor[passage-1].data[5] = fdbKD & 0xff;
}

/**
 * @brief query motor parameter
 * @param param_cmd see ::EncosParam enum
 */
void build_get_param_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, uint8_t param_cmd)
{
    TxMessage->can_ide = 0;
    TxMessage->motor[passage-1].rtr = 0;
    TxMessage->motor[passage-1].id = motor_id;
    TxMessage->motor[passage-1].dlc = 2;

    TxMessage->motor[passage-1].data[0] = 0xE0;
    TxMessage->motor[passage-1].data[1] = param_cmd;
}

static int parse_resp_cmd1(uint8_t* can_frame, int dlc, EncosParam* motor)
{
    int pos_int = 0;
    int spd_int = 0;
    int cur_int = 0;

    if (!can_frame) {
        printf("%s(line %d): frame is NULL.\n", __func__, __LINE__);
        return -1;
    }

    pos_int = can_frame[1] << 8 | can_frame[2];
    spd_int = can_frame[3] << 4 | (can_frame[4] & 0xF0) >> 4;
    cur_int = (can_frame[4] & 0x0F) << 8 | can_frame[5];

    motor->angle_actual_rad = uint_to_float(pos_int, POS_MIN, POS_MAX, 16);
    motor->speed_actual_rad = uint_to_float(spd_int, SPD_MIN, SPD_MAX, 12);
    motor->current_actual_float = uint_to_float(cur_int, I_MIN, I_MAX, 12);
    motor->temperature = (can_frame[6] - 50) / 2;

    return 0;
}

static int parse_resp_cmd2(uint8_t* can_frame, int dlc, EncosParam* motor)
{
    int pos_int = 0;
    int spd_int = 0;
    int cur_int = 0;
    union RV_TypeConvert conver;

    if (!can_frame) {
        printf("%s(line %d): frame is NULL.\n", __func__, __LINE__);
        return -1;
    }

    conver.buf[0] = can_frame[4];
    conver.buf[1] = can_frame[3];
    conver.buf[2] = can_frame[2];
    conver.buf[3] = can_frame[1];
    motor->angle_actual_float = conver.to_float;
    motor->current_actual_int = can_frame[5] << 8 | can_frame[6];
    motor->temperature = (can_frame[7] - 50) / 2;
    motor->current_actual_float = motor->current_actual_int / 100.0f;

    return 0;
}

static int parse_resp_cmd3(uint8_t* can_frame, int dlc, EncosParam* motor)
{
    int pos_int = 0;
    int spd_int = 0;
    int cur_int = 0;
    union RV_TypeConvert conver;

    if (!can_frame) {
        printf("%s(line %d): frame is NULL.\n", __func__, __LINE__);
        return -1;
    }

    conver.buf[0] = can_frame[4];
    conver.buf[1] = can_frame[3];
    conver.buf[2] = can_frame[2];
    conver.buf[3] = can_frame[1];
    motor->speed_actual_float = conver.to_float;
    motor->current_actual_int = can_frame[5] << 8 | can_frame[6];
    motor->temperature = (can_frame[7] - 50) / 2;
    motor->current_actual_float = motor->current_actual_int / 100.0f;

    return 0;
}

static int parse_query_resp(uint8_t* can_frame, int dlc, EncosParam* motor)
{
    union RV_TypeConvert conver;

    if (!can_frame) {
        printf("%s(line %d): frame is NULL.\n", __func__, __LINE__);
        return -1;
    }

    int query_code = can_frame[1];
    if (query_code >= ENCOS_PARAM_POSITION && query_code <= ENCOS_PARAM_POWER) {
        if (dlc != 6) {
            printf("%s(line %d): parame error, dlc 6!=%d.\n", __func__, __LINE__, dlc);
            return -2;
        }

        conver.buf[0] = can_frame[5];
        conver.buf[1] = can_frame[4];
        conver.buf[2] = can_frame[3];
        conver.buf[3] = can_frame[2];

        switch (query_code) {
            case ENCOS_PARAM_POSITION:
                motor->angle_actual_float = conver.to_float;
                break;
            case ENCOS_PARAM_VELOCITY:
                motor->speed_actual_float = conver.to_float;
                break;
            case ENCOS_PARAM_CURRENT:
                motor->current_actual_float = conver.to_float;
                break;
            case ENCOS_PARAM_POWER:
                motor->power = conver.to_float;
                break;
            default:
                break;
        }
    } else if (query_code >= ENCOS_PARAM_ACCELERATION && query_code <= ENCOS_PARAM_DAMPING_COEF) {
        if (dlc != 4) {
            printf("%s(line %d): parame error, dlc 4!=%d.\n", __func__, __LINE__, dlc);
            return -2;
        }

        switch (query_code) {
            case ENCOS_PARAM_ACCELERATION:
                motor->acceleration = can_frame[2] << 8 | can_frame[3];
                break;
            case ENCOS_PARAM_FLUX_OBS_GAIN:
                motor->linkage_KP = can_frame[2] << 8 | can_frame[3];
                break;
            case ENCOS_PARAM_DIST_COMP_COEF:
                motor->speed_KI = can_frame[2] << 8 | can_frame[3];
                break;
            case ENCOS_PARAM_FB_COMP_COEF:
                motor->feedback_KP = can_frame[2] << 8 | can_frame[3];
                break;
            case ENCOS_PARAM_DAMPING_COEF:
                motor->feedback_KD = can_frame[2] << 8 | can_frame[3];
                break;
            default:
                break;
        }
    } else {
        printf("%s(line %d): parame error, query_code=%d.\n", __func__, __LINE__, query_code);
    }

    return 0;
}

static int parse_cfg_resp_cmd(uint8_t* can_frame, int dlc, EncosParam* motor)
{
    if (!can_frame) {
        printf("%s(line %d): frame is NULL.\n", __func__, __LINE__);
        return -1;
    }

    if (dlc != 3) {
        printf("%s(line %d): parame error, dlc 3!=%d.\n", __func__, __LINE__, dlc);
        return -1;
    }

    printf("%s(line %d): TODO.\n", __func__, __LINE__);
    return 0;
}

int parse_broadcast_frame(uint8_t* can_frame, int dlc, EncosCommFbd* motor_comm_fbd)
{
    int ret = 0;
    if (!can_frame) {
        printf("%s(line %d): frame is NULL.\n", __func__, __LINE__);
        return -1;
    }

    /**
     * determine whether it is a motor feedback instruction
     **/
    if (can_frame[2] != 0x01) {
        // it is not a motor feedback instruction
        printf("%s(line %d): not a motor feedback instruction.\n", __func__, __LINE__);
        dump_buffer(can_frame, dlc);
        return -2;
    }

    if ((can_frame[0] == 0xff) && (can_frame[1] == 0xFF) && dlc == 5) {
        motor_comm_fbd->motor_id = can_frame[3] << 8 | can_frame[4];
        motor_comm_fbd->motor_fbd = 0x06;
    } else if ((can_frame[0] == 0x80) && (can_frame[1] == 0x80)) {
        // query failed
        motor_comm_fbd->motor_id = 0;
        motor_comm_fbd->motor_fbd = 0x80;
        printf("%s(line %d): query motor Id failed.\n", __func__, __LINE__);
        ret = -3;
    } else if ((can_frame[0] == 0x7F) && (can_frame[1] == 0x7F)) {
        // reset ID succeed
        motor_comm_fbd->motor_id = 1;
        motor_comm_fbd->motor_fbd = 0x05;
    } else if ((can_frame[2] == 0x01) && (can_frame[3] == 0x02 || can_frame[3] == 0x03 || can_frame[3] == 0x04)) {
        motor_comm_fbd->motor_id = can_frame[0] << 8 | can_frame[1];
        motor_comm_fbd->motor_fbd = can_frame[3];
    } else {
        ret = -4;
    }

    if (ret != 0) {
        dump_buffer(can_frame, dlc);
    }

    return ret;
}

int parse_response_frame(uint8_t* can_frame, int dlc, int mode, EncosParam* motor)
{
    uint8_t resp_type = 0xFF;
    int ret = 0;

    if (!can_frame) {
        printf("%s(line %d): frame is NULL.\n", __func__, __LINE__);
        return -1;
    }

    if (mode == QA_MODE) {
        resp_type = ENCOS_GET_RESP_TYPE(can_frame[0]);
        motor->error =can_frame[0] & 0x1F;

        switch (resp_type) {
            case CTRL_RESP_CMD1:
                ret = parse_resp_cmd1(can_frame, dlc, motor);
                break;
            case CTRL_RESP_CMD2:
                ret = parse_resp_cmd2(can_frame, dlc, motor);
                break;
            case CTRL_RESP_CMD3:
                ret = parse_resp_cmd3(can_frame, dlc, motor);
                break;
            case CFG_RESP_CMD:
                ret = parse_cfg_resp_cmd(can_frame, dlc, motor);
                break;
            case QUERY_RESP_CMD:
                ret = parse_query_resp(can_frame, dlc, motor);
                break;
            default:
                printf("Unkonw response frame type: 0x%x\n", resp_type);
                return -2;
                break;
        }
    } else if (mode == AUTO_MODE) {
        motor->angle_actual_int = (uint16_t)(can_frame[0] << 8 | can_frame[1]);
        motor->speed_actual_int = (int16_t)(can_frame[2] << 8 | can_frame[3]);
        motor->current_actual_int = (can_frame[4] << 8 | can_frame[5]);
        motor->temperature = can_frame[6];
        motor->error = can_frame[7];
    } else {
        printf("Unkonw communication mode: 0x%x\n", mode);
        return -2;
    }

    return ret;
}