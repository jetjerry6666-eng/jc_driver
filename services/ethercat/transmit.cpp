extern "C" {
#include "ethercat.h"
#include "transmit.h"
#include "utils.h"
}
#include "queue.h"
#include <sys/time.h>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>
#include <condition_variable>
#include "time.h"

#define ECAT_TIMEOUTMON_US      500
#define ECAT_PDO_PERIOD_MS      1
#define ECAT_MESSAGE_COUNT_MAX  500

spsc_queue<EtherCAT_Msg_ptr, capacity<ECAT_MESSAGE_COUNT_MAX>> tx_message_queue[ECAT_SLAVE_COUNT_MAX];
spsc_queue<EtherCAT_Msg_ptr, capacity<ECAT_MESSAGE_COUNT_MAX>> rx_message_queue[ECAT_SLAVE_COUNT_MAX];
spsc_queue<EtherCAT_Msg_ptr, capacity<ECAT_MESSAGE_COUNT_MAX>> rx_message[ECAT_SLAVE_COUNT_MAX];
EtherCAT_Msg tx_message_continued[ECAT_SLAVE_COUNT_MAX];
EtherCAT_Msg rx_finger_continued;


std::thread ethercatPDOThread;
std::thread rxUnpackingThread;

std::mutex response_mutex;
std::mutex ethercat_mutex;
std::condition_variable response_cv;

char IOmap[4096];
OSAL_THREAD_HANDLE checkThread;
int expectedWKC;
boolean needlf;
volatile int wkc;
boolean inOP;
uint8 currentgroup = 0;
uint64_t num;
bool isConfig[ECAT_SLAVE_COUNT_MAX]{false};

static int wkc_err_count = 0;
static int wkc_err_iteration_count = 0;

static void ethercat_push_rxmessage_queue(
    spsc_queue<EtherCAT_Msg_ptr, capacity<ECAT_MESSAGE_COUNT_MAX>>& queue, const EtherCAT_Msg_ptr& msg)
{
    if (queue.write_available()) {
        queue.push(msg);
    } else {
        std::cout << "Queue Fulled, Waiting For RX_Message Handling\n";
        while(queue.push(msg)) sleep(1);
    }
}

static void ethercat_push_txmessage_queue(
    spsc_queue<EtherCAT_Msg_ptr, capacity<ECAT_MESSAGE_COUNT_MAX>>& queue, const EtherCAT_Msg_ptr& msg)
{
    if (queue.write_available()) {
        queue.push(msg);
    } else {
        std::cout << "Queue Fulled, Waiting For TX_Message Handling\n";
        while(queue.push(msg)) sleep(1);
    }
}

static int ethercat_loop_processdata(void)
{
    int _wkc = 0;
    bool queue_enable = false;

    for (int index = 0; index < ec_slavecount; index++) {
        if (tx_message_queue[index].read_available()) {
            queue_enable = true;
            break;
        }
    }

    if (queue_enable) {
        // ========================
        // queue mode
        // ========================
        queue_enable = false;
        for (int index = 0; index < ec_slavecount; index++) {
            int slave_index = index + 1;
            EtherCAT_Msg_ptr tx_msg;
            if (tx_message_queue[index].pop(tx_msg) && ec_slave[slave_index].outputs != NULL) {
                memcpy(ec_slave[slave_index].outputs, tx_msg.get(), sizeof(EtherCAT_Msg));
            }
        }
    } else {
        // ========================
        // continued mode
        // ========================
        for (int index = 0; index < ec_slavecount; index++) {
            int slave_index = index + 1;
            if (ec_slave[slave_index].outputs != NULL) {
                *(EtherCAT_Msg *)(ec_slave[slave_index].outputs) = tx_message_continued[index];
            }
        }
    }

    ec_send_processdata();
    _wkc = ec_receive_processdata(EC_TIMEOUTRET);

    if (_wkc < expectedWKC) {
        printf("\x1b[31m[EtherCAT Error] Dropped packet (Bad WKC!)\x1b[0m\n");
        wkc_err_count++;
    } else {
        for (int index = 0; index < ec_slavecount; index++) {
            int slave_index = index + 1;
            if (ec_slave[slave_index].inputs == NULL) {
                continue;
            }

            EtherCAT_Msg* _rx_msg = (EtherCAT_Msg*)ec_slave[slave_index].inputs;
            memcpy(&rx_finger_continued, ec_slave[slave_index].inputs, sizeof(EtherCAT_Msg));
            for (int i = 0; i < ECAT_SLAVE_PER_MOTOR_COUNT; i++) {
                if (_rx_msg->motor[i].dlc == 0) {
                    continue;
                }

                int msg_size = sizeof(EtherCAT_Msg);
                EtherCAT_Msg_ptr rx_ptr(new EtherCAT_Msg);
                memcpy(rx_ptr.get(), _rx_msg, msg_size);

                ethercat_push_rxmessage_queue(rx_message[index], rx_ptr);
            }
        }
    }

    wkc_err_iteration_count++;
    return _wkc;
}

static void degraded_handler()
{
    printf("[EtherCAT Error] Logging error...\n");
    time_t current_time = time(NULL);
    char *time_str = ctime(&current_time);
    printf("ESTOP. EtherCAT became degraded at %s.\n", time_str);
    printf("[EtherCAT Error] Stopping RT process.\n");
}

static int run_ethercat(const char *ifname)
{
    int i;
    int oloop, iloop, chk;
    needlf = FALSE;
    inOP = FALSE;

    num = 1;

    /* initialise SOEM, bind socket to ifname */
    if (ec_init(ifname)) {
        printf("[EtherCAT Init] Initialization on device %s succeeded.\n", ifname);
        /* find and auto-config slaves */

        if (ec_config_init(FALSE) > 0) {
            printf("[EtherCAT Init] %d slaves found and configured.\n", ec_slavecount);
            if (ec_slavecount < ECAT_SLAVE_COUNT_MAX) {
                printf("[RT EtherCAT] Warning: Expected %d slaves, found %d.\n", ECAT_SLAVE_COUNT_MAX, ec_slavecount);
            }

            for (int slave_idx = 0; slave_idx < ec_slavecount; slave_idx++) {
                ec_slave[slave_idx+1].CoEdetails &= ~ECT_COEDET_SDOCA;
            }

            ec_config_map(&IOmap);
            ec_configdc();

            printf("[EtherCAT Init] Mapped slaves.\n");
            /* wait for all slaves to reach SAFE_OP state */
            ec_statecheck(0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * ECAT_SLAVE_COUNT_MAX);

            for (int slave_idx = 0; slave_idx < ec_slavecount; slave_idx++) {
                printf("[SLAVE %d]\n", slave_idx);
                printf("  IN  %d bytes, %d bits\n", ec_slave[slave_idx].Ibytes, ec_slave[slave_idx].Ibits);
                printf("  OUT %d bytes, %d bits\n", ec_slave[slave_idx].Obytes, ec_slave[slave_idx].Obits);
                printf("\n");
            }

            oloop = ec_slave[0].Obytes;
            if ((oloop == 0) && (ec_slave[0].Obits > 0)) {
                oloop = 1;
            }

            if (oloop > 8) {
                oloop = 8;
            }

            iloop = ec_slave[0].Ibytes;
            if ((iloop == 0) && (ec_slave[0].Ibits > 0)) {
                iloop = 1;
            }

            if (iloop > 8) {
                iloop = 8;
            }

            printf("[EtherCAT Init] segments : %d : %d %d %d %d\n", ec_group[0].nsegments, ec_group[0].IOsegment[0], ec_group[0].IOsegment[1], ec_group[0].IOsegment[2], ec_group[0].IOsegment[3]);

            printf("[EtherCAT Init] Requesting operational state for all slaves...\n");
            expectedWKC = (ec_group[0].outputsWKC * 2) + ec_group[0].inputsWKC;
            printf("[EtherCAT Init] Calculated workcounter %d\n", expectedWKC);
            ec_slave[0].state = EC_STATE_OPERATIONAL;
            /* send one valid process data to make outputs in slaves happy*/
            ec_send_processdata();
            ec_receive_processdata(EC_TIMEOUTRET);
            /* request OP state for all slaves */
            ec_writestate(0);
            chk = 40;
            /* wait for all slaves to reach OP state */
            do {
                ec_send_processdata();
                ec_receive_processdata(EC_TIMEOUTRET);
                ec_statecheck(0, EC_STATE_OPERATIONAL, 50000);
            } while (chk-- && (ec_slave[0].state != EC_STATE_OPERATIONAL));

            if (ec_slave[0].state == EC_STATE_OPERATIONAL) {
                printf("[EtherCAT Init] Operational state reached for all slaves.\n");
                inOP = TRUE;
                return 1;
            } else {
                printf("[EtherCAT Error] Not all slaves reached operational state.\n");
                ec_readstate();
                for (i = 1; i <= ec_slavecount; i++) {
                    if (ec_slave[i].state != EC_STATE_OPERATIONAL) {
                        printf("[EtherCAT Error] Slave %d State=0x%2.2x StatusCode=0x%4.4x : %s\n",
                               i, ec_slave[i].state, ec_slave[i].ALstatuscode, ec_ALstatuscode2string(ec_slave[i].ALstatuscode));
                    }
                }
            }
        } else {
            printf("[EtherCAT Error] No slaves found!\n");
        }
    } else {
        printf("[EtherCAT Error] No socket connection on %s - are you running run.sh?\n", ifname);
    }
    return 0;
}

static int err_count = 0;
static int err_iteration_count = 0;
/**@brief EtherCAT errors are measured over this period of loop iterations */
#define K_ETHERCAT_ERR_PERIOD 100
/**@brief Maximum number of etherCAT errors before a fault per period of loop iterations */
#define K_ETHERCAT_ERR_MAX 20

static OSAL_THREAD_FUNC ecatcheck(void *ptr)
{
    (void)ptr;
    int slave = 0;
    while (1) {
        // count errors
        if (err_iteration_count > K_ETHERCAT_ERR_PERIOD) {
            err_iteration_count = 0;
            err_count = 0;
        }

        if (err_count > K_ETHERCAT_ERR_MAX) {
            // possibly shut down
            printf("[EtherCAT Error] EtherCAT connection degraded.\n");
            printf("[Simulink-Linux] Shutting down....\n");
            degraded_handler();
            break;
        }
        err_iteration_count++;

        if (inOP && ((wkc < expectedWKC) || ec_group[currentgroup].docheckstate)) {
            if (needlf) {
                needlf = FALSE;
                printf("\n");
            }
            /* one ore more slaves are not responding */
            ec_group[currentgroup].docheckstate = FALSE;
            ec_readstate();
            for (slave = 1; slave <= ec_slavecount; slave++) {
                if ((ec_slave[slave].group == currentgroup) && (ec_slave[slave].state != EC_STATE_OPERATIONAL)) {
                    ec_group[currentgroup].docheckstate = TRUE;
                    if (ec_slave[slave].state == (EC_STATE_SAFE_OP + EC_STATE_ERROR)) {
                        printf("[EtherCAT Error] Slave %d is in SAFE_OP + ERROR, attempting ack.\n", slave);
                        ec_slave[slave].state = (EC_STATE_SAFE_OP + EC_STATE_ACK);
                        ec_writestate(slave);
                        err_count++;
                    } else if (ec_slave[slave].state == EC_STATE_SAFE_OP) {
                        printf("[EtherCAT Error] Slave %d is in SAFE_OP, change to OPERATIONAL.\n", slave);
                        ec_slave[slave].state = EC_STATE_OPERATIONAL;
                        ec_writestate(slave);
                        err_count++;
                    } else if (ec_slave[slave].state > 0) {
                        if (ec_reconfig_slave(slave, ECAT_TIMEOUTMON_US)) {
                            ec_slave[slave].islost = FALSE;
                            printf("[EtherCAT Status] Slave %d reconfigured\n", slave);
                        }
                    } else if (!ec_slave[slave].islost) {
                        /* re-check state */
                        ec_statecheck(slave, EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
                        if (!ec_slave[slave].state) {
                            ec_slave[slave].islost = TRUE;
                            printf("[EtherCAT Error] Slave %d lost\n", slave);
                            err_count++;
                        }
                    }
                }

                if (ec_slave[slave].islost) {
                    if (!ec_slave[slave].state) {
                        if (ec_recover_slave(slave, ECAT_TIMEOUTMON_US)) {
                            ec_slave[slave].islost = FALSE;
                            printf("[EtherCAT Status] Slave %d recovered\n", slave);
                        }
                    } else {
                        ec_slave[slave].islost = FALSE;
                        printf("[EtherCAT Status] Slave %d found\n", slave);
                    }
                }
            }

            if (!ec_group[currentgroup].docheckstate) {
                printf("[EtherCAT Status] All slaves resumed OPERATIONAL.\n");
            }
        }
        osal_usleep(50000);
    }
}

void ethercat_init(const char *ifname)
{
    int i;
    int rc;
    printf("[EtherCAT] Initializing EtherCAT\n");
    osal_thread_create((void *)&checkThread, 128000, (void *)&ecatcheck, (void *)&ctime);
    for (i = 1; i < 10; i++) {
        printf("[EtherCAT] Attempting to start EtherCAT, try %d of 10.\n", i);
        rc = run_ethercat(ifname);
        if (rc) {
            break;
        }
        osal_usleep(1000000);
    }

    if (rc) {
        printf("[EtherCAT] EtherCAT successfully initialized on attempt %d \n", i);

    } else {
        printf("[EtherCAT Error] Failed to initialize EtherCAT after 100 tries. \n");
    }
}

void ethercat_run()
{
    if (wkc_err_iteration_count > K_ETHERCAT_ERR_PERIOD) {
        wkc_err_count = 0;
        wkc_err_iteration_count = 0;
    }

    if (wkc_err_count > K_ETHERCAT_ERR_MAX) {
        printf("[EtherCAT Error] Error count too high!\n");
        degraded_handler();
    }
    wkc = ethercat_loop_processdata();
}

int ethercat_send_message_queue(int slaveId, const EtherCAT_Msg tx_message, EtherCAT_Msg* rx_message, int timeout_ms)
{
    int retry = 10;

    EtherCAT_Msg_ptr msg(new EtherCAT_Msg);
    memcpy(msg.get(), &tx_message, sizeof(EtherCAT_Msg));

re_send:
    ethercat_push_txmessage_queue(tx_message_queue[slaveId], msg);

    if (rx_message == NULL) {
        return 0;
    }

    std::unique_lock<std::mutex> lock(response_mutex);
    if (response_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms),
        [slaveId]() { return !rx_message_queue[slaveId].empty(); })) {
            EtherCAT_Msg_ptr rx_message_ptr;
            if (rx_message_queue[slaveId].pop(rx_message_ptr)) {
                *rx_message = *rx_message_ptr;
                return 0;
            } else {
                return -1;
            }
    }

    if (retry--) {
        printf("wait slave-%d response time-out, retry %d...\n", slaveId, retry);
        goto re_send;
    }

    return -110;
}

int ethercat_send_message_continue(int slaveId, const EtherCAT_Msg tx_message)
{
    int ec_slave_index = slaveId + 1;

    if (ec_slave_index > ec_slavecount) {
        printf("%s(line %d): ec_slave_index(%d) is outof ec_slavecount(%d), transmit data failed.\n",
                __func__, __LINE__, ec_slave_index, ec_slavecount);
        return -1;
    }

    if (!ec_slave[ec_slave_index].outputs) {
        printf("%s(line %d): ec_slave[%d].outputs is NULL, transmit data failed.\n", __func__, __LINE__, ec_slave_index);
        return -2;
    }

    memcpy(&(tx_message_continued[slaveId]), &tx_message, sizeof(EtherCAT_Msg));

    return 0;
}

static void ethercatPDOThreadFunc(void)
{
    int period = ECAT_PDO_PERIOD_MS * 1000;
    while (true) {
        ethercat_run();
        usleep(period);
    }
}

static const int DUPLICATE_WINDOW_US = 20000;
static EtherCAT_Msg last_rx_msg[ECAT_SLAVE_COUNT_MAX];
static bool has_last_msg[ECAT_SLAVE_COUNT_MAX] = { false };
static std::chrono::steady_clock::time_point last_rx_time[ECAT_SLAVE_COUNT_MAX];

/**
 * @brief Check if a message is duplicate within the given time window.
 *
 * @param index slave index
 * @param msg   message pointer
 * @return true  if duplicate (should be dropped)
 * @return false if new message (should be kept)
 */
static bool is_duplicate_message(int index, const EtherCAT_Msg_ptr& msg)
{
    auto now = std::chrono::steady_clock::now();

    if (has_last_msg[index]) {
        auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
            now - last_rx_time[index]).count();

        if (elapsed_us < DUPLICATE_WINDOW_US &&
            memcmp(&last_rx_msg[index], msg.get(), sizeof(EtherCAT_Msg)) == 0) {
            return true;
        }
    }

    last_rx_msg[index] = *msg;
    last_rx_time[index] = now;
    has_last_msg[index] = true;

    return false;
}

/**
 * this thread should be move to application
 */
static void rxUnpackingThreadFunc(void)
{
    static int period = ECAT_PDO_PERIOD_MS * 1000;

    static const int DUPLICATE_WINDOW_US = 20000;
    static EtherCAT_Msg last_rx_msg[ECAT_SLAVE_COUNT_MAX];
    static bool has_last_msg[ECAT_SLAVE_COUNT_MAX] = { false };
    static std::chrono::steady_clock::time_point last_rx_time[ECAT_SLAVE_COUNT_MAX];

    while(true) {
        /**
         * TODO: In the future, for compatibility settings (e.g., different protocols),
         * message unpacking can be based on slave ID and passage.
         */
        for (int index = 0; index < ec_slavecount; index++) {
            int slave_index = index + 1;
            if (rx_message[index].read_available() == 0) {
                continue;
            }

            EtherCAT_Msg_ptr rx_msg;
            if (!rx_message[index].pop(rx_msg)) {
                continue;
            }

            for (int i = 0; i < ECAT_SLAVE_COUNT_MAX; i++) {
                if (rx_msg->motor[i].dlc != 0) {
                    uint8_t type = rx_msg->motor[i].data[0]>>5;
                    if (type == 0x04 || type == 0x05 ||
                        rx_msg->motor[i].data[0]==0xFF || rx_msg->motor[i].data[3]==0x03) {
                        if (!is_duplicate_message(index, rx_msg)) {
                            ethercat_push_rxmessage_queue(rx_message_queue[index], rx_msg);
                            response_cv.notify_one();
                        }
                    }
                    break;
                }
            }
        }
    }
}

void ethercat_thread_start(void)
{
    ethercatPDOThread = std::thread(ethercatPDOThreadFunc);
    rxUnpackingThread = std::thread(rxUnpackingThreadFunc);
}

void ethercat_thread_jion(void)
{
    ethercatPDOThread.join();
    rxUnpackingThread.join();
}
