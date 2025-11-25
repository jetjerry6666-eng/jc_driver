
#ifndef MOTOR_H
#define MOTOR_H
#include "stdint.h"

typedef enum {
    ECAT_SLAVE_ARM_R,
    ECAT_SLAVE_ARM_L,
    ECAT_SLAVE_LEG_R,
    ECAT_SLAVE_LEG_L,
    ECAT_SLAVE_KNEE_GRIPPER
} EthercatSlaveID;

typedef enum {
    RUN_MODE_PP,
    RUN_MODE_CSP,
    RUN_MODE_CSV
} MotorRunMode;

typedef enum {
    MOTOR_TYPE_ROTATION,
    MOTOR_TYPE_LINE,
    MOTOR_TYPE_PICKER
} MotorType;

typedef struct {
    uint8_t run_mode;       /** see @MotorRunMode */
    uint8_t motor_type;     /** see @MotorType */
    uint8_t reserved[2];
    float target_speed;     /** for motor_type = MOTOR_TYPE_LINE, the unit is mm/s, otherwise rad/s */
    float target_pos;       /** for motor_type = MOTOR_TYPE_LINE, the unit is mm, otherwise rad */
    float target_torque;    /** for motor_type = MOTOR_TYPE_LINE, the unit is N, otherwise N*M */

    float feedback_speed;   /** for motor_type = MOTOR_TYPE_LINE, the unit is mm/s, otherwise rad/s */
    float feedback_pos;     /** for motor_type = MOTOR_TYPE_LINE, the unit is mm, otherwise rad */
    float feedback_torque;  /** for motor_type = MOTOR_TYPE_LINE, the unit is N, otherwise N*M */
} MotorHandle;

typedef struct {
    uint8_t motor_type;
    uint8_t reserved[3];
    float torqueConstant_NmPerA;    /** only valid for motor_type = MOTOR_TYPE_LINE */
    float lead_mm;                  /** only valid for motor_type = MOTOR_TYPE_LINE */
    float gearRatio;
    float efficiencyTotal;

    float pos_limit[2];   /**  pos_limit[2] = {pos_min, pos_max} */
} MotorParam;

#define MOTOR_COUNT_MAX   (28)
/**
           [H]
            o
           /|\
          / | \
    (J1) o  |  o (J7)      <-- Shoulder Pitch
         |  |  |
    (J2) o  |  o (J8)      <-- Shoulder Roll
         |  |  |
    (J3) o  |  o (J9)      <-- Shoulder Yaw
         |  |  |
    (J4) o  |  o (J10)     <-- Elbow Pitch
         |  |  |
    (J5) o  |  o (J11)     <-- Wrist Pitch
         |  |  |
    (J6) o  |  o (J12)     <-- Wrist Roll
(J27)    o  |  o    (J28)   <-- Gripper(J27/28)
        \ [J23] /
    [J24] \ | / [J25]
          [J26]
          /   \
    (J13)o     o(J18)     <-- Hip Pitch
         |     |
    (J14)o     o(J19)     <-- Hip Roll
         |     |
    (J15)o     o(J20)     <-- Knee Pitch
         |     |
    (J16)o     o(J21)     <-- Ankle Pitch
         |     |
    (J17)o     o(J22)     <-- Ankle Roll
         |     |
      [Foot] [Foot]
*/
extern MotorHandle gMotorHandle[MOTOR_COUNT_MAX];

void app_motor_control_thread_start(void);
void app_motor_control_thread_jion(void);
unsigned app_motor_write_pos(const std::vector<std::string>& input);
unsigned app_start(const std::vector<std::string>& input);
#endif  //MOTOR_H