#include "encos.h"
#include "utils.h"
#include "transmit.h"
#include "SharedMemory.hpp"
#include "motor.h"
#include "math.h"
#include "stddef.h"
#include <sys/stat.h>
#include <fcntl.h>
#include <cstring>
#include <stdexcept>
#include <cerrno>
#include <thread>

#define SHARED_MEM_PATH     "/home/dot/jc_robot/motor_handle"
#define SHARED_MEM_SEM_NAME "sem_motor_handle"
#define SHARED_MEM_KEY_NUM      (0x01)

static SharedMemory* sharedMem;

MotorHandle gMotorHandle[MOTOR_COUNT_MAX];
MotorParam gMotorParam[MOTOR_COUNT_MAX];
std::thread motorCtrlThread;

static bool app_start_running = false;

static void app_motor_param_init(void)
{
    for (int i=0; i<MOTOR_COUNT_MAX; i++) {
        gMotorParam[i].motor_type = MOTOR_TYPE_ROTATION;
    }

    gMotorParam[14].motor_type = MOTOR_TYPE_LINE;
    gMotorParam[19].motor_type = MOTOR_TYPE_LINE;

    gMotorParam[26].motor_type = MOTOR_TYPE_PICKER;
    gMotorParam[27].motor_type = MOTOR_TYPE_PICKER;

}

/*
 * @brief  : Calculates the linear actuator thrust based on motor phase current.
 * @param  :
 *      motorCurrent_A        - Motor phase current (A).
 *      MotorParam            - Motor paramter.
 *  @return:
 *      float - Calculated thrust(N) or Load torque(Nmm) depend on motor type.
 *
 * Notes:
 *     The calculation is based on:
 *         1. Motor torque = Kt × current
 *         2. Load torque  = motor torque × gear ratio × efficiency
 *         3. Thrust       = (2 × π × load torque) / lead
 */
static float cal_actuator_force(float motorCurrent_A, MotorParam motor_param)
{
    float motorTorque = motor_param.torqueConstant_NmPerA * motorCurrent_A;

    float loadTorque = motorTorque * motor_param.gearRatio * motor_param.efficiencyTotal;

    if (motor_param.motor_type == MOTOR_TYPE_ROTATION) {
        return loadTorque;
    }

    float force = (2.0f * (float)(M_PI) * loadTorque) / motor_param.lead_mm * 1000;

    return force;
}

static void app_motor_cmd_packet(EtherCAT_Msg* message, uint8_t passage, uint8_t motor_id,MotorHandle handle)
{
    if (!message) {
        JC_LOG("message is NULL.");
        return;
    }

    if (passage > 6) {
        JC_LOG("passage is out of range, passage = %d.", passage);
        return;
    }

    if (handle.motor_type == MOTOR_TYPE_ROTATION) {
        /**
         * TODO: For CSP mode, the motor-control needs to plan parameters such as speed ramp-up/down
         * torque, and current by itself. Here, fixed parameters are used.
         */
        uint16_t speed = 200, current = 50;
        build_set_position_msg(message, passage, motor_id, handle.target_pos, speed, current, CTRL_RESP_NONE);
    } else {
        // TODO
    }
}

static void app_set_motor_fdb(uint8_t index, float fdb_speed, float fdb_pos, float fdb_torque)
{
    const uint32_t offset_base = (index - 1)*sizeof(MotorHandle);
    sharedMem->write(&fdb_speed, 1, offset_base + offsetof(MotorHandle, feedback_speed));
    sharedMem->write(&fdb_pos, 1, offset_base + offsetof(MotorHandle, feedback_pos));
    sharedMem->write(&fdb_torque, 1, offset_base + offsetof(MotorHandle, feedback_torque));
}

static void app_get_motor_fdb(uint8_t index, MotorHandle* motorHandle)
{
    const uint32_t offset_base = (index - 1)*sizeof(MotorHandle);
    sharedMem->read(&motorHandle->feedback_speed, 1, offset_base + offsetof(MotorHandle, feedback_speed));
    sharedMem->read(&motorHandle->feedback_pos, 1, offset_base + offsetof(MotorHandle, feedback_pos));
    sharedMem->read(&motorHandle->feedback_torque, 1, offset_base + offsetof(MotorHandle, feedback_torque));
}

static void  app_set_motor_target(uint8_t index, float speed, float pos, float torque)
{
    const uint32_t offset_base = (index - 1)*sizeof(MotorHandle);

    sharedMem->write(&speed, 1, offset_base + offsetof(MotorHandle, target_speed));
    sharedMem->write(&pos, 1, offset_base + offsetof(MotorHandle, target_pos));
    sharedMem->write(&torque, 1, offset_base + offsetof(MotorHandle, target_torque));
}

static void app_get_motor_target(uint8_t index, MotorHandle* motorHandle)
{
    const uint32_t offset_base = (index - 1)*sizeof(MotorHandle);
    sharedMem->read(&motorHandle->target_speed, 1, offset_base + offsetof(MotorHandle, target_speed));
    sharedMem->read(&motorHandle->target_pos, 1, offset_base + offsetof(MotorHandle, target_pos));
    sharedMem->read(&motorHandle->target_torque, 1, offset_base + offsetof(MotorHandle, target_torque));
}

static void app_get_all_motor_target(MotorHandle* motorHandle)
{
    sharedMem->read(motorHandle, MOTOR_COUNT_MAX, 0);
}

static void app_shared_memory_clear(void)
{
    MotorHandle motorHandle[MOTOR_COUNT_MAX];
    memset(motorHandle, 0, sizeof(motorHandle));
    sharedMem->write(motorHandle, MOTOR_COUNT_MAX, 0);
    JC_LOG("shared memory Init.");
}

static void ensureFileExists(const std::string& filePath)
{
    size_t pos = filePath.find_last_of('/');
    if (pos != std::string::npos) {
        std::string dir = filePath.substr(0, pos);
        struct stat st{};
        if (::stat(dir.c_str(), &st) != 0) {
            if (mkdir(dir.c_str(), 0777) != 0 && errno != EEXIST) {
                throw std::runtime_error(std::string("Failed to create directory: ") + strerror(errno));
            }
        } else if (!S_ISDIR(st.st_mode)) {
            throw std::runtime_error(dir + " exists but is not a directory");
        }
    }

    struct stat st{};
    if (::stat(filePath.c_str(), &st) != 0) {
        int fd = open(filePath.c_str(), O_CREAT | O_RDWR, 0666);
        if (fd < 0) {
            throw std::runtime_error(std::string("Failed to create file: ") + strerror(errno));
        }
        close(fd);
    }

    if (access(filePath.c_str(), R_OK) != 0) {
        throw std::runtime_error(std::string("File not readable: ") + strerror(errno));
    }
}

void motor_ctrl_thread_main(void)
{
#if 0
    MotorHandle test = {0};
    app_set_motor_fdb(1, 0.2, 0.3, 0.4);
    while (true) {
        app_get_motor_fdb(1, &test);
        JC_LOG("READ:%.3f-%.3f-%.3f", test.feedback_speed, test.feedback_pos, test.feedback_torque);
        usleep(10*1000);
    }
#endif

    while (true) {
        EtherCAT_Msg message = {0};
        app_get_all_motor_target(gMotorHandle);
        for (int slave_id=0; slave_id < ec_slavecount; slave_id++) {
            for (int i =0; i < ECAT_SLAVE_PER_MOTOR_COUNT; i++) {
                app_motor_cmd_packet(&message, i+1, i+1, gMotorHandle[slave_id*ECAT_SLAVE_PER_MOTOR_COUNT+i]);
            }
            if (app_start_running) {
                ethercat_send_message_continue(slave_id, message);
            }
        }
    }
}

void app_motor_control_thread_start(void)
{
    ensureFileExists(SHARED_MEM_PATH);
    sharedMem = new SharedMemory(SHARED_MEM_PATH, sizeof(gMotorHandle), SHARED_MEM_KEY_NUM, LOCK_TYPE_MUTEX, SHARED_MEM_SEM_NAME);
    if (sharedMem->sharedMemValid()) {
        sharedMem->connect();
        app_shared_memory_clear();
        motorCtrlThread = std::thread(motor_ctrl_thread_main);
    } else {
        JC_LOG("shared memory is invalid, motor contorl thread start fail!");
    }
}

void app_motor_control_thread_jion(void)
{
    motorCtrlThread.join();
}

unsigned app_motor_write_pos(const std::vector<std::string>& input)
{
    int index;
    float pos = 0;
    float spd = 50;
    switch (input.size()-1) {
        case 2:
            index = std::stoi(input[1]);
            pos = std::stof(input[2]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"APP_Write <index> <Position>(0)\"\n";
            return 1;
    }

    app_set_motor_target(index, spd, pos, 0);
    return 0;
}

unsigned app_start(const std::vector<std::string>& input)
{
    int start = 0;
    switch (input.size()-1) {
        case 1:
            start = std::stoi(input[1]);
            break;
        default:
            std::cout << "Command format error\n" <<
                      "\tShould be \"APP_Write <index> <Position>(0)\"\n";
            return 1;
    }
    app_start_running = start==0? false: true;
    return 0;
}
