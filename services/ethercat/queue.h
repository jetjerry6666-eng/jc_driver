#ifndef SOEM_QUEUE_H
#define SOEM_QUEUE_H

#include <boost/lockfree/spsc_queue.hpp>
#include <atomic>
#include <memory>
#include <thread>

extern "C" {
#include "message_define.h"
};

using boost::lockfree::spsc_queue, boost::lockfree::capacity;
typedef std::shared_ptr<EtherCAT_Msg> EtherCAT_Msg_ptr;

#endif //SOEM_QUEUE_H
