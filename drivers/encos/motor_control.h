#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <inttypes.h>
#include <string.h>
#include "message_define.h"
#include "math_ops.h"
#include "utils.h"

/**
 * @brief ENCOS motor parameter identifiers
 * @note All parameters use 1-based indexing to maintain protocol compatibility
 */
typedef enum {
    ENCOS_PARAM_POSITION        = 1,  ///< Position control parameter (unit: rad)
    ENCOS_PARAM_VELOCITY        = 2,  ///< Velocity control parameter (unit: rpm)
    ENCOS_PARAM_CURRENT         = 3,  ///< Current measurement (unit: A)
    ENCOS_PARAM_POWER           = 4,  ///< Power measurement (unit: W)
    ENCOS_PARAM_ACCELERATION    = 5,  ///< Acceleration parameter (unit: rad/s²)
    ENCOS_PARAM_FLUX_OBS_GAIN   = 6,  ///< Flux observer gain (unitless)
    ENCOS_PARAM_DIST_COMP_COEF  = 7,  ///< Disturbance compensation coefficient
    ENCOS_PARAM_FB_COMP_COEF    = 8,  ///< Feedback compensation coefficient
    ENCOS_PARAM_DAMPING_COEF    = 9   ///< Damping coefficient (unit: N·m·s/rad)
} EncosQueryCode;

/**
 * @brief Motor error code enumeration
 * @details Defines all possible motor fault conditions
 */
typedef enum {
    MOTOR_ERR_NONE          = 0,  ///< No error (normal operation)
    MOTOR_ERR_OVERHEAT      = 1,  ///< Motor overheating (temperature exceeds safety threshold)
    MOTOR_ERR_OVERCURRENT   = 2,  ///< Excessive current detected (possible short circuit or overload)
    MOTOR_ERR_UNDERVOLTAGE  = 3,  ///< Supply voltage too low (below minimum operating voltage)
    MOTOR_ERR_ENCODER       = 4,  ///< Encoder fault (signal loss or communication error)
    MOTOR_ERR_BRAKE_OVERVOLTAGE = 6,  ///< Brake circuit voltage too high (potential damage risk)
    MOTOR_ERR_DRV_FAULT     = 7   ///< Driver IC fault (hardware protection triggered)
} EncosErrorCode;

/**
 * @brief Command response type enumeration
 * @details Defines different types of response messages from motor controller
 */
typedef enum {
    CTRL_RESP_NONE = 0,    ///< NONE
    CTRL_RESP_CMD1 = 1,    ///< Control command response type 1 (basic motion confirmation)
    CTRL_RESP_CMD2 = 2,    ///< Control command response type 2 (extended motion status)
    CTRL_RESP_CMD3 = 3,    ///< Control command response type 3 (complete motion feedback)
    CFG_RESP_CMD   = 4,    ///< Configuration command response (parameter write acknowledgment)
    QUERY_RESP_CMD = 5     ///< Query command response (requested data payload)
} EncosCommandResponseType;

/**
 * @enum ResponseMode
 * @brief Defines the response modes for communication protocol
 *
 * AUTO_MODE - Mode 1: Automatic response with predefined content
 * QA_MODE  - Mode 2: Manual response requiring operator input
 */
typedef enum {
    QA_MODE  = 0,   // Interactive question-answer mode
    AUTO_MODE = 1,  // Automatic response mode
} EncosResponseMode;

typedef struct {
    uint16_t motor_id;
    uint8_t INS_code;  // instruction code.
    uint8_t motor_fbd; // motor CAN communication feedback.
} EncosCommFbd;

typedef struct {
    uint16_t angle_actual_int;
    uint16_t angle_desired_int;
    int16_t speed_actual_int;
    int16_t speed_desired_int;
    int16_t current_actual_int;
    int16_t current_desired_int;
    float speed_actual_rad;
    float speed_desired_rad;
    float angle_actual_rad;
    float angle_desired_rad;
    uint16_t motor_id;
    uint8_t temperature;
    uint8_t error;
    float angle_actual_float;
    float speed_actual_float;
    float current_actual_float;
    float angle_desired_float;
    float speed_desired_float;
    float current_desired_float;
    float power;
    uint16_t acceleration;
    uint16_t linkage_KP;
    uint16_t speed_KI;
    uint16_t feedback_KP;
    uint16_t feedback_KD;
} EncosParam;

#define ENCOS_GET_RESP_TYPE(x)   (((x) >> 5)&0x07)

void build_id_reset_msg(EtherCAT_Msg *TxMessage);
void build_id_setting_msg(EtherCAT_Msg *TxMessage, uint16_t motor_id, uint16_t motor_id_new);
void build_setting_msg(EtherCAT_Msg *TxMessage, uint8_t passage, uint16_t motor_id, uint8_t cmd);
void build_read_comm_mode_msg(EtherCAT_Msg *TxMessage, uint16_t motor_id);
void build_read_id_msg(EtherCAT_Msg *TxMessage);
void build_control_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, float kp, float kd, float pos, float spd, float cur);
void build_set_position_msg(EtherCAT_Msg *TxMessage,uint8_t passage,uint16_t motor_id, float pos, uint16_t spd, uint16_t cur, uint8_t ack_status);
void build_set_speed_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, float spd, uint16_t cur, uint8_t ack_status);
void build_set_cur_tor_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, int16_t cur_tor, uint8_t ctrl_status, uint8_t ack_status);
void build_set_accel_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, uint16_t acc, uint8_t ack_status);
void build_set_linkage_speedKI_msg(EtherCAT_Msg *TxMessage,uint8_t passage,uint16_t motor_id, uint16_t linkage, uint16_t speedKI, uint8_t ack_status);
void build_set_feedbackKP_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, uint16_t fdbKP, uint8_t ack_status);
void build_get_param_msg(EtherCAT_Msg *TxMessage,uint8_t passage, uint16_t motor_id, uint8_t param_cmd);

uint8_t resp_check_id_reading(EtherCAT_Msg *rx_message);

uint16_t parse_motor_id(uint8_t* can_frame);
void parse_motor_parameter(uint8_t* can_frame, int dlc);
int parse_broadcast_frame(uint8_t* can_frame, int dlc, EncosCommFbd* motor_comm_fbd);
int parse_response_frame(uint8_t* can_frame, int dlc, int mode, EncosParam* motor);
#endif
