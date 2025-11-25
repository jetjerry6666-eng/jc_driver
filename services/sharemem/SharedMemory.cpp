extern "C" {
#include "utils.h"
}
#include "SharedMemory.hpp"

/*
 * @brief: Constructor that creates a shared memory segment
 * @param:
 *     filepath - An existing file name or directory name
 *     len      - The size of the shared memory in bytes
 *     key_num  - An integer used to generate the key value
 *     semFlag - Indicates the access control method for the shared memory
 *                0 - mutex lock
 *                1 - read-write lock
 * @return:
 *     None
 *
 * Notes:
 *     As long as filepath and key_num are the same, the generated key value will be identical,
 *     even across different applications.
 */
SharedMemory::SharedMemory(const char *filepath, int len, int key_num, int semFlag, std::string sem_name)
{
    this->semFlag = semFlag;
    this->key = ftok(filepath, key_num);
    this->memLength = len;
    if (key < 0) {
        JC_LOG("create key error!");
        throw std::runtime_error("Failed to create key for shared memory");
        return;
    }

    shareMemID = shmget(key, len, IPC_CREAT|0666);
    if (shareMemID < 0) {
        JC_LOG("create share mem error!");
        throw std::runtime_error("Failed to create shared memory segment");
        return;
    }
    JC_LOG("Create Share Memory Sucessfully, shareMemID=%d", shareMemID);

    if (semFlag == LOCK_TYPE_MUTEX) {
        sem = sem_open(std::string(sem_name + "_mutex").c_str(), O_CREAT, 0666, 1);
        if (sem == SEM_FAILED) {
            throw std::runtime_error("sem_open failed");
        }
        JC_LOG("Mutex Lock Create Sucessfully.");
    } else if(semFlag == LOCK_TYPE_RW) {
        readSem = sem_open(std::string(sem_name + "_read").c_str(), O_CREAT, 0666, 10);
        if (readSem == SEM_FAILED) {
            throw std::runtime_error("sem_open failed for read semaphore");
        }
        writeSem = sem_open(std::string(sem_name + "_write").c_str(), O_CREAT, 0666, 1);
        if (writeSem == SEM_FAILED) {
            throw std::runtime_error("sem_open failed for write semaphore");
        }
        readNumSem = sem_open(std::string(sem_name + "_readnum").c_str(), O_CREAT, 0666, 1);
        if (readNumSem == SEM_FAILED) {
            throw std::runtime_error("sem_open failed for write semaphore");
        }
        JC_LOG("Read-Write Lock Create Sucessfully.");
    }

}

SharedMemory::~SharedMemory()
{
    disconnect();
    sem_close(sem);
}

/*
 * @brief  : Connects to the shared memory segment.
 * @param  : None
 * @return : void* - The starting address of the shared memory.
 *
 * Notes:
 *     This function maps the shared memory into the current process's
 *     address space.
 *     'mem' is the address at which the shared memory is connected
 *     in the current process.
 */
void* SharedMemory::connect()
{
    void *mem = shmat(this->shareMemID, NULL, 0);
    if (mem == (void*) -1) {
        JC_LOG("Failed to attach shared memory segment");
        throw std::runtime_error("Failed to attach shared memory segment");
        return NULL;
    }

    this->beginAddress = mem;
    return mem;
}

/*
 * @brief  : Disconnects from the shared memory segment.
 * @param  : None
 * @return : None
 *
 * Notes:
 *     This function detaches the shared memory from the current process's
 *     address space.
 */
void SharedMemory::disconnect()
{
    if (beginAddress == NULL) {
        return;
    }

    if(shmdt(beginAddress) == -1) {
        JC_LOG("Failed to detach shared memory segment.");
        throw std::runtime_error("Failed to detach shared memory segment");
    }
    beginAddress = NULL;
}

/*
 * @brief  : Removes the shared memory segment.
 * @param  : None
 * @return : None
 *
 * Notes:
 *     This function deletes the shared memory segment.
 */
void SharedMemory::remove()
{
    if (shmctl(shareMemID, IPC_RMID, NULL) == -1) {
        JC_LOG("Failed to remove shared memory segment.");
        throw std::runtime_error("Failed to remove shared memory segment");
    }
}

bool SharedMemory::sharedMemValid(void)
{
    return (this->shareMemID >= 0);
}
