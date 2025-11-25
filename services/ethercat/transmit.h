#ifndef TRANSMIT_H
#define TRANSMIT_H
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "sys/time.h"
#include "ethercat.h"
#include "message_define.h"

#define ECAT_SLAVE_COUNT_MAX    6
#define ECAT_SLAVE_PER_MOTOR_COUNT    6

extern EtherCAT_Msg rx_finger_continued;

#ifdef __cplusplus
extern "C" {
#endif

void ethercat_init(const char *ifname);
void ethercat_thread_start(void);
void ethercat_thread_jion(void);
int ethercat_send_message_queue(int slaveId, const EtherCAT_Msg tx_message, EtherCAT_Msg* rx_message, int timeout_ms);
int ethercat_send_message_continue(int slaveId, const EtherCAT_Msg tx_message);
#ifdef __cplusplus
};
#endif

#endif // PROJECT_RT_ETHERCAT_H