#include <cstdio>
#include <chrono>
#include <thread>
#include <memory>
#include "Console.hpp"
#include "encos.h"
#include "time.h"
#include "motor.h"
#include "robotic_hand_controller.hpp"  // 包含上面定义的机械手控制器

#include <vector>
#include <functional>
#include <iostream>
#include <sstream>
#include <cmath>

#include <mutex>
#include <atomic>



extern "C" {
#include "ethercat.h"
}

namespace cr = CppReadline;

// 全局控制器实例
std::unique_ptr<RoboticHandController> hand_controller = nullptr;

// ============================================================================
// 硬件接口实现类
// ============================================================================
class HardwareInterface {
private:
    bool initialized;

public:
    HardwareInterface() : initialized(false) {}

    bool initialize() {
        // 这里调用您现有的硬件初始化函数
        printf("[INFO] 初始化硬件接口...\n");
        
        // TODO: 添加实际的硬件初始化代码
        // 例如：初始化电机控制器、传感器等
        
        initialized = true;
        printf("[INFO] 硬件接口初始化完成\n");
        return true;
    }

    // 电机控制函数
    void controlMotor(const std::string& motor_name, int position, int speed) {
        if (!initialized) {
            printf("[ERROR] 硬件未初始化\n");
            return;
        }

        printf("[硬件] 控制电机 %s -> 位置: %d, 速度: %d\n", 
               motor_name.c_str(), position, speed);
        
        // TODO: 根据motor_name调用相应的底层电机控制函数
        // 例如：
        // if (motor_name == "thumb_base") {
        //     // 调用大拇指旋转电机控制
        //     EncosPositionSet(THUMB_BASE_ID, position, speed);
        // } else if (motor_name == "thumb_flex") {
        //     // 调用大拇指弯曲电机控制
        //     EncosPositionSet(THUMB_FLEX_ID, position, speed);
        // } 
        // 其他电机类似...
    }

    // 传感器读取函数
    double readSensor(int sensor_index) {
        if (!initialized) {
            printf("[ERROR] 硬件未初始化\n");
            return 0.0;
        }

        // TODO: 根据sensor_index读取相应的传感器数据
        // 例如：
        // switch (sensor_index) {
        //     case 0: return read_thumb_sensor();      // 大拇指传感器
        //     case 1: return read_index_sensor();      // 食指传感器
        //     case 2: return read_middle_sensor();     // 中指传感器
        //     case 3: return read_ring_sensor();       // 无名指传感器
        //     case 4: return read_pinky_sensor();      // 小指传感器
        //     case 5: return read_palm_sensor();       // 手掌传感器
        //     default: return 0.0;
        // }

        // 临时返回模拟值（基准电压）
        static double base_values[] = {4.2, 4.15, 4.3, 4.25, 4.18, 4.22};
        if (sensor_index >= 0 && sensor_index < 6) {
            return base_values[sensor_index];
        }
        return 0.0;
    }

    // 停止电机函数
    void stopMotor(const std::string& motor_name) {
        if (!initialized) {
            printf("[ERROR] 硬件未初始化\n");
            return;
        }

        printf("[硬件] 停止电机 %s\n", motor_name.c_str());
        
        // TODO: 根据motor_name停止相应的电机
        // 例如：
        // if (motor_name == "thumb_base") {
        //     // 停止大拇指旋转电机
        //     EncosSpeedSet(THUMB_BASE_ID, 0);
        // } else if (motor_name == "thumb_flex") {
        //     // 停止大拇指弯曲电机  
        //     EncosSpeedSet(THUMB_FLEX_ID, 0);
        // }
        // 其他电机类似...
    }

    // 获取电机位置函数
    int getMotorPosition(const std::string& motor_name) {
        if (!initialized) {
            printf("[ERROR] 硬件未初始化\n");
            return 0;
        }

        // TODO: 根据motor_name获取相应电机的位置
        // 例如：
        // if (motor_name == "thumb_base") {
        //     return get_encos_position(THUMB_BASE_ID);
        // } else if (motor_name == "thumb_flex") {
        //     return get_encos_position(THUMB_FLEX_ID);
        // }
        // 其他电机类似...

        // 临时返回0
        return 0;
    }

    void cleanup() {
        initialized = false;
        printf("[INFO] 硬件接口已清理\n");
    }

    bool isInitialized() const { return initialized; }
};

// 全局硬件接口实例
std::unique_ptr<HardwareInterface> hardware_interface = nullptr;

// ============================================================================
// 控制台命令函数
// ============================================================================

//帮助命令
// bool help(const std::vector<std::string>& input) {
//     printf("=== 机械手控制系统命令列表 ===\n");
//     printf("help                    - 显示帮助信息\n");
//     printf("HandInit                - 初始化机械手控制器\n");
//     printf("HandStart               - 开始抓取序列\n");
//     printf("HandStop                - 停止抓取序列\n");
//     printf("HandStatus              - 显示机械手状态\n");
//     printf("HandReset               - 重置机械手控制器\n");
//     printf("HandConfig <threshold> <debounce> - 配置传感器参数\n");
//     printf("TestSensor <index>      - 测试指定传感器\n");
//     printf("TestMotor <name> <pos> <speed> - 测试指定电机\n");
//     printf("quit                    - 退出程序\n");
//     printf("\n原有命令仍然可用:\n");
//     printf("Test, EncosIdGet, EncosParamGet, etc.\n");
//     return true;
// }

// 初始化机械手控制器
bool HandInit(const std::vector<std::string>& input) {
    if (!hardware_interface) {
        hardware_interface = std::make_unique<HardwareInterface>();
        if (!hardware_interface->initialize()) {
            printf("[ERROR] 硬件接口初始化失败\n");
            return false;
        }
    }

    if (!hand_controller) {
        // 创建机械手控制器，连接硬件接口
        hand_controller = std::make_unique<RoboticHandController>(
            [](const std::string& name, int pos, int speed) {
                if (hardware_interface) {
                    hardware_interface->controlMotor(name, pos, speed);
                }
            },
            [](int index) -> double {
                if (hardware_interface) {
                    return hardware_interface->readSensor(index);
                }
                return 0.0;
            },
            [](const std::string& name) {
                if (hardware_interface) {
                    hardware_interface->stopMotor(name);
                }
            },
            [](const std::string& name) -> int {
                if (hardware_interface) {
                    return hardware_interface->getMotorPosition(name);
                }
                return 0;
            }
        );

        if (!hand_controller->initialize()) {
            printf("[ERROR] 机械手控制器初始化失败\n");
            return false;
        }
    }

    printf("[INFO] 机械手控制器初始化成功\n");
    return true;
}

// 开始抓取序列
bool HandStart(const std::vector<std::string>& input) {
    if (!hand_controller) {
        printf("[ERROR] 机械手控制器未初始化，请先执行 HandInit\n");
        return false;
    }

    if (hand_controller->startGraspSequence()) {
        printf("[INFO] 抓取序列已启动\n");
        
        // 启动更新循环（在后台线程中运行）
        static bool update_running = false;
        if (!update_running) {
            update_running = true;
            std::thread update_thread([]() {
                while (update_running && hand_controller && hand_controller->getIsRunning()) {
                    double current_time = getCurrentTime();
                    hand_controller->update(current_time);
                    std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50Hz
                }
                update_running = false;
            });
            update_thread.detach();
        }
        
        return true;
    } else {
        printf("[ERROR] 抓取序列启动失败\n");
        return false;
    }
}

// 停止抓取序列
bool HandStop(const std::vector<std::string>& input) {
    if (!hand_controller) {
        printf("[ERROR] 机械手控制器未初始化\n");
        return false;
    }

    hand_controller->stopGraspSequence();
    printf("[INFO] 抓取序列已停止\n");
    return true;
}

// 显示机械手状态
bool HandStatus(const std::vector<std::string>& input) {
    if (!hand_controller) {
        printf("[ERROR] 机械手控制器未初始化\n");
        return false;
    }

    hand_controller->printStatus();
    return true;
}

// 重置机械手控制器
bool HandReset(const std::vector<std::string>& input) {
    if (!hand_controller) {
        printf("[ERROR] 机械手控制器未初始化\n");
        return false;
    }

    hand_controller->reset();
    printf("[INFO] 机械手控制器已重置\n");
    return true;
}

// 配置传感器参数
bool HandConfig(const std::vector<std::string>& input) {
    if (!hand_controller) {
        printf("[ERROR] 机械手控制器未初始化\n");
        return false;
    }

    if (input.size() < 3) {
        printf("[ERROR] 用法: HandConfig <voltage_threshold> <debounce_time>\n");
        printf("例如: HandConfig 0.5 0.3\n");
        return false;
    }

    try {
        double threshold = std::stod(input[1]);
        double debounce = std::stod(input[2]);
        
        hand_controller->updateSensorConfig(threshold, debounce);
        printf("[INFO] 传感器配置已更新\n");
        return true;
    } catch (const std::exception& e) {
        printf("[ERROR] 参数解析失败: %s\n", e.what());
        return false;
    }
}

// 测试传感器
bool TestSensor(const std::vector<std::string>& input) {
    if (!hardware_interface || !hardware_interface->isInitialized()) {
        printf("[ERROR] 硬件接口未初始化\n");
        return false;
    }

    if (input.size() < 2) {
        printf("[ERROR] 用法: TestSensor <sensor_index>\n");
        printf("传感器索引: 0-4\n");
        return false;
    }

    try {
        int sensor_index = std::stoi(input[1]);
        if (sensor_index < 0 || sensor_index > 4 ){
            printf("[ERROR] 传感器索引必须在0-4范围内\n");
            return false;
        }

        double voltage = hardware_interface->readSensor(sensor_index);
        printf("[INFO] 传感器 %d 电压值: %.3fV\n", sensor_index, voltage);
        return true;
    } catch (const std::exception& e) {
        printf("[ERROR] 参数解析失败: %s\n", e.what());
        return false;
    }
}

// 测试电机
bool TestMotor(const std::vector<std::string>& input) {
    if (!hardware_interface || !hardware_interface->isInitialized()) {
        printf("[ERROR] 硬件接口未初始化\n");
        return false;
    }

    if (input.size() < 4) {
        printf("[ERROR] 用法: TestMotor <motor_name> <position> <speed>\n");
        printf("电机名称: thumb_base, thumb_flex, index, middle, ring, pinky\n");
        printf("例如: TestMotor thumb_base 90 40\n");
        return false;
    }

    try {
        std::string motor_name = input[1];
        int position = std::stoi(input[2]);
        int speed = std::stoi(input[3]);

        hardware_interface->controlMotor(motor_name, position, speed);
        printf("[INFO] 电机 %s 控制命令已发送\n", motor_name.c_str());
        return true;
    } catch (const std::exception& e) {
        printf("[ERROR] 参数解析失败: %s\n", e.what());
        return false;
    }
}


// 自动运行演示
bool AutoDemo(const std::vector<std::string>& input) {
    printf("[INFO] 启动自动演示程序\n");
    
    // 初始化
    if (HandInit({}) != true) {
        return false;
    }

    std::this_thread::sleep_for(std::chrono::seconds(2));

    // 开始抓取
    if (HandStart({}) != true) {
        return false;
    }

    // 监控运行状态
    printf("[INFO] 监控抓取过程...\n");
    int status_count = 0;
    while (hand_controller && hand_controller->getIsRunning()) {
        std::this_thread::sleep_for(std::chrono::seconds(2));
        
        if (++status_count % 3 == 0) {
            printf("\n=== 状态更新 ===\n");
            HandStatus({});
            printf("===============\n");
        } else {
            printf("[INFO] 抓取进行中... 状态: %s\n", 
                   handStateToString(hand_controller->getState()).c_str());
        }
    }

    printf("[INFO] 抓取序列完成\n");
    HandStatus({});
    return true;
}

// 控制电机位置
uint8_t g_finger_passage = 3;
void set_position(uint8_t can_id, int16_t speed, int16_t position)
{
    EtherCAT_Msg tx_message = {0};

    tx_message.motor[g_finger_passage].id = 0x01;
    tx_message.motor[g_finger_passage].rtr = 0;
    tx_message.motor[g_finger_passage].dlc = 5;
    tx_message.motor[g_finger_passage].data[0] = can_id;
    tx_message.motor[g_finger_passage].data[1] = (speed >> 8) & 0xFF;
    tx_message.motor[g_finger_passage].data[2] = speed & 0xFF;
    tx_message.motor[g_finger_passage].data[3] = (position >> 8) & 0xFF;
    tx_message.motor[g_finger_passage].data[4] = position & 0xFF;
    
    // ethercat_send_message_queue(0, tx_message, NULL, 100);
    ethercat_send_message_continue(0, tx_message);
}


// // 所有手指信息返回代码
// static uint16_t pos[6] = {0};
// static uint16_t cur[6] = {0};
// static uint16_t adc[6] = {0};

// std::vector<std::tuple<uint8_t, uint16_t, uint16_t, uint16_t>> get_all_fingers_data()
// {
//     std::vector<std::tuple<uint8_t, uint16_t, uint16_t, uint16_t>> result;

//     for (int i = 0; i < 6; ++i) {
//         uint8_t index = rx_finger_continued.motor[i].data[0];
//         uint16_t position = (rx_finger_continued.motor[i].data[1] << 8) | rx_finger_continued.motor[i].data[2];
//         uint16_t current  = (rx_finger_continued.motor[i].data[3] << 8) | rx_finger_continued.motor[i].data[4];
//         uint16_t adc_val  = (rx_finger_continued.motor[i].data[5] << 8) | rx_finger_continued.motor[i].data[6];

//         pos[index] = position;
//         cur[index] = current;
//         adc[index] = adc_val;

//         result.push_back({ index, position, current, adc_val });
//     }

//     return result;
// }


// 获取单个手指位置信息数据
static uint16_t g_finger_pos[6] = {0};
static uint16_t g_finger_cur[6] = {0};
static uint16_t g_finger_adc[6] = {0};
uint32_t get_finger_data()
{
    uint8_t index = rx_finger_continued.motor[g_finger_passage].data[0] - 1;
    g_finger_pos[index] = (rx_finger_continued.motor[g_finger_passage].data[1] << 8) | 
        rx_finger_continued.motor[g_finger_passage].data[2];
    g_finger_cur[index] = (rx_finger_continued.motor[g_finger_passage].data[3] << 8) | 
        rx_finger_continued.motor[g_finger_passage].data[4];
    g_finger_adc[index] = (rx_finger_continued.motor[g_finger_passage].data[5] << 8) | 
        rx_finger_continued.motor[g_finger_passage].data[6];
        printf("ID:%d-当前读数%d\n", index + 1,g_finger_pos[index]); 

    // for (int i=0; i<6; i++) {
    //     dump_buffer(rx_finger_continued.motor[i].data, 8);
    // }
    // JC_LOG("=======");
    // for(int i = 0; i < 10;i++){
    
    return index << 16 | g_finger_pos[index];
    // printf("ZJ_TEST: index=%d, pos=%d, cur=%d, adc=%d\n", index, pos[index], cur[index], adc[index]); 
    // }
}



// 位置模式
// int set_finger(const std::vector<std::string> & input) {
//     if (input.size() < 3) {
//         printf("[ERROR] 用法: SetFinger <can_id> <position>\n");
//         return 0;
//     }

//     uint8_t can_id = static_cast<uint8_t>(std::stoul(input[1], nullptr, 0));
//     int16_t position = static_cast<int16_t>(std::stoul(input[2], nullptr, 0));

//     set_position(can_id, position);
//     printf("ZJ[INFO] 设置手指 CAN_ID:%d ->位置:%d\n", can_id, position);
//     get_finger_data();

//     return 0;   // 
//  }




// get_finger_data 1
// g_finger_pos[0]





// 速度模式
int set_finger(const std::vector<std::string> & input) {
    if (input.size() < 4) {
        printf("[ERROR] 用法: SetFinger <can_id> <speed> <position>\n");
        return 0;
    }

    uint8_t can_id = static_cast<uint8_t>(std::stoul(input[1], nullptr, 0));
    int16_t speed = static_cast<int16_t>(std::stoul(input[2], nullptr, 0));
    int16_t position = static_cast<int16_t>(std::stoul(input[3], nullptr, 0));

    set_position(can_id, speed, position);

    printf("[INFO] 设置手指 CAN_ID:%d -> 速度：%d ->位置:%d\n", can_id, speed, position);
    
    // 实时获取位置信息
    printf("[INFO] 开始实时监控位置...\n");
    int16_t current_position = 0;
    int16_t last_position = -1;
    auto start_time = std::chrono::steady_clock::now();
    uint8_t id;
    uint32_t data;
    
    while (true) {
        // 获取当前手指数据
        
        get_finger_data();
        data = g_finger_pos[can_id-1]; // 获取初始位置
        current_position = data & 0xFFFF;
        // id = ((can_id-1) >> 16) & 0xFF;
        // 只有当位置变化时才打印
        if (current_position != last_position) {
            auto current_time = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
            
            printf("[实时位置] 时间: %ldms, 当前id：%d,当前位置: %d, 目标位置: %d\n", 
                   elapsed, can_id, current_position, position);
            last_position = current_position;
        }
        
        // 检查是否到达目标位置（允许一定误差）
        if (abs(current_position - position) <= 20) { // 50个单位的误差范围
            printf("[INFO] 手指已到达目标位置！\n");
            break;
        }
        
        // 超时保护（例如10秒超时）
        auto current_time = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count();
        if (elapsed > 100) {
            printf("[WARNING] 操作超时！当前位置: %d\n", current_position);
            break;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(50)); // 设定采样间隔
    }
    
    return 0;
}

// //  测试：发送CAN帧命令
// unsigned SendCANFrame(const std::vector<std::string> & input)
// {
//     uint8_t slave_id, passage;
//     uint32_t can_id;
//     EtherCAT_Msg tx_message = {0};
//     int ret = 0;

//     uint8_t param_size = input.size() - 1;
//     if (param_size >2 && param_size < 12) {
//         slave_id = static_cast<uint8_t>(std::stoul(input[1], nullptr, 0));
//         passage = static_cast<uint8_t>(std::stoul(input[2], nullptr, 0));
//         can_id = static_cast<uint32_t>(std::stoul(input[3], nullptr, 0));
//         tx_message.motor[passage - 1].id = can_id;
//         tx_message.motor[passage - 1].rtr = 0;
//         tx_message.motor[passage - 1].dlc = param_size - 3;
//         for (int i = 0; i < (param_size - 3); i++) {
//             tx_message.motor[passage - 1].data[i] = static_cast<uint8_t>(std::stoul(input[4 + i], nullptr, 0));
//         }
//     } else {
//         JC_LOG("Command format error:");
//         JC_LOG("\tShould be \"SendCANFrame <SlaveId> <PassAge> <CAN_ID> [data*N]<0>\"");
//         return 1;
//     }

//     ethercat_send_message_queue(slave_id, tx_message, NULL, 100);
//     return 0;
// }


// // 测试：循环发送数据模拟
// int set_finger_loop(const std::vector<std::string> & input) {
//     if (input.size() < 5) {
//         printf("[ERROR] 用法: SetFinger <can_id> <speed> <position> <loop>\n");
//         return 0;
//     }

//     uint8_t can_id = static_cast<uint8_t>(std::stoul(input[1], nullptr, 0));
//     int16_t speed = static_cast<int16_t>(std::stoul(input[2], nullptr, 0));
//     int16_t position = static_cast<int16_t>(std::stoul(input[3], nullptr, 0));
//     int loop = static_cast<int>(std::stoul(input[4], nullptr, 0));

//     for (int i = 0; i < loop; i++) {
//         set_position(can_id, speed, position);
//         printf("[INFO] 设置手指 CAN_ID:%d -> 速度：%d ->位置:%d (循环 %d/%d)\n", can_id, speed, position, i+1, loop);
//         // get_finger_data();
//         std::this_thread::sleep_for(std::chrono::milliseconds(500));
//     }
//     return 0;   // 
//  }

// 手指运动轨迹：余弦插值函数
inline double cos_interpolation(double start, double end, int step, int steps) {
    double alpha = (1 - std::cos(M_PI * step / steps)) / 2.0; // 0~π 半周期平滑
    return start + (end - start) * alpha;
}


// 同时控制多个手指
int SetFingers(const std::vector<std::string>& input) {
    if (input.size() < 4 || (input.size() - 1) % 3 != 0) {
        printf("[ERROR] 用法: SetFingers <can_id1> <speed1> <position1> <can_id2> <speed2> <position2> ...\n");
        return 0;
    }
    uint8_t flag = 0xFF;
    // 存储所有手指的目标信息
    std::vector<std::tuple<uint8_t, int16_t, int16_t>> fingers;
    uint8_t can_id[6] = {0};
    int16_t speed[6] = {0};
    int16_t position[6] = {0};
    uint8_t cmd_index = 0;
    for (size_t i = 1; i < input.size(); i += 3) {
        can_id[cmd_index] = static_cast<uint8_t>(std::stoul(input[i], nullptr, 0));
        speed[cmd_index] = static_cast<int16_t>(std::stoul(input[i+1], nullptr, 0));
        position[cmd_index] = static_cast<int16_t>(std::stoul(input[i+2], nullptr, 0));
        flag &= ~(1 << (can_id[cmd_index] - 1));
        printf("[INFO] 同时设置 手指-%d 位置:%d\n", can_id[cmd_index], position[cmd_index]);
        cmd_index++;
    }
    printf("SET flag:%#x\n", flag);

    // 设置所有手指
    try {
        while(flag != 0xFF) {
            for (size_t i = 0; i < cmd_index; i++) {
                set_position(can_id[i], speed[i], position[i]);
                fingers.push_back({can_id[i], speed[i], position[i]});
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                get_finger_data();
                
                // printf("当前id：%d,当前位置: %d, 目标位置: %d\n", 
                //     can_id[i], g_finger_pos[can_id[i]-1], position[i]); 

                if (abs(g_finger_pos[can_id[i]-1] - position[i]) <= 20) {
                    flag |= (1 << (can_id[i] - 1));
                    printf("flag:%#x\n", flag);
                }
            }
        }
        printf("[INFO] 所有手指控制命令已完成\n");
    } catch (const std::exception& e) {
        printf("[ERROR] 参数解析失败: %s\n", e.what());
        return -1;
    }
    return 0;
}
    
        



                







                

            //     // 实时获取位置信息
            //     printf("[INFO] 开始实时监控位置...\n");
            //     int16_t current_position = 0;
            //     int16_t last_position = -1;
            //     auto start_time = std::chrono::steady_clock::now();
            //     uint8_t id;
            //     uint32_t data;
                
            //     while (true) {
            //         // 获取当前手指数据
                    
            //         get_finger_data();
            //         data = g_finger_pos[can_id-1]; // 获取初始位置
            //         current_position = data & 0xFFFF;
            //         // id = ((can_id-1) >> 16) & 0xFF;
            //         // 只有当位置变化时才打印
            //         if (current_position != last_position) {
            //             auto current_time = std::chrono::steady_clock::now();
            //             auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
                        
            //             printf("[实时位置] 时间: %ldms, 当前id：%d,当前位置: %d, 目标位置: %d\n", 
            //                 elapsed, can_id, current_position, position);
            //             last_position = current_position;
            //         }
                    
            //         // 检查是否到达目标位置（允许一定误差）
            //         if (abs(current_position - position) <= 20) { // 50个单位的误差范围
            //             printf("[INFO] 手指已到达目标位置！\n");
            //             break;
            //         }
                    
            //         // 超时保护（例如10秒超时）
            //         auto current_time = std::chrono::steady_clock::now();
            //         auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count();
            //         if (elapsed > 100) {
            //             printf("[WARNING] 操作超时！当前位置: %d\n", current_position);
            //             break;
            //         }
                    
            //         std::this_thread::sleep_for(std::chrono::milliseconds(50)); // 设定采样间隔
            //     }
            // }





//     // 监控所有手指
//             printf("[INFO] 开始同时监控所有手指位置...\n");
            
//             std::vector<int16_t> last_positions(fingers.size(), -1);
//             std::vector<bool> finger_reached(fingers.size(), false);
//             auto start_time = std::chrono::steady_clock::now();
            
//             while (true) {
//                 bool all_fingers_reached = true;
//                 bool any_position_changed = false;
                
//                 // 先获取一次数据
//                 //printf("fingers.size(): %lu\n", fingers.size());
//                 // 检查每个手指的状态
//                 printf("[实时位置] ");
//                 for (size_t i = 0; i < fingers.size(); i++) {
//                     auto [can_id, speed, target_position] = fingers[i];
                    
//                     get_finger_data(); // 这会更新 pos[] 数组
//                     printf("g_finger_data: can_id=%d, pos=%d; ", can_id, g_finger_pos[can_id-1]);
//                     // 直接从 pos[] 数组获取位置，索引是 can_id
//                     int16_t current_position = g_finger_pos[can_id-1];
                    
//                     // 检查位置变化
//                     if (current_position != last_positions[i]) {
//                         any_position_changed = true;
//                         last_positions[i] = current_position;
//                     }
                    
//                     // 检查是否到达目标
//                     bool reached = (abs(current_position - target_position) <= 20);
//                     if (reached && !finger_reached[i]) {
//                         printf("[INFO] 手指%d已到达目标位置！\n", can_id);
//                         finger_reached[i] = true;
//                     }
                    
//                     if (!reached) {
//                         all_fingers_reached = false;
//                     }
                    
//                     // 打印当前位置
//                     if (finger_reached[i]) {
//                         printf("手指%d:%d✓ ", can_id, current_position);
//                     } else {
//                         printf("手指%d:%d ", can_id, current_position);
//                     }
//                 }
                
//                 auto current_time = std::chrono::steady_clock::now();
//                 auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
//                 printf("- 时间: %ldms\n", elapsed);
                
//                 // 检查完成条件
//                 if (all_fingers_reached) {
//                     printf("[INFO] 所有手指已到达目标位置！\n");
//                     break;
//                 }
                
//                 // 超时保护
//                 auto elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count();
//                 if (elapsed_seconds > 10) {
//                     printf("[WARNING] 操作超时！\n");
//                     break;
//                 }
                
//                 std::this_thread::sleep_for(std::chrono::milliseconds(100));
//             }

//             std::this_thread::sleep_for(std::chrono::milliseconds(10));
//         }
//         } catch (const std::exception& e) {
//             printf("[ERROR] 参数解析失败: %s\n", e.what());
//             return -1;
//     return 0;
// }

// // 同时控制多个手指
// int SetFingers(const std::vector<std::string>& input) {
//     if (input.size() < 4 || (input.size() - 1) % 3 != 0) {
//         printf("[ERROR] 用法: SetFingers <can_id1> <speed1> <position1> <can_id2> <speed2> <position2> ...\n");
//         printf("例如: SetFingers 1 500 1000 2 600 1500 3 400 1200\n");
//         return 0;
//     }

//      // 解析参数并设置位置
//     try {
//         for (size_t i = 1; i < input.size(); i += 3) {
//             uint8_t can_id = static_cast<uint8_t>(std::stoul(input[i], nullptr, 0));
//             int16_t speed = static_cast<int16_t>(std::stoul(input[i+1], nullptr, 0));
//             int16_t position = static_cast<int16_t>(std::stoul(input[i+2], nullptr, 0));

//             set_position(can_id, speed, position);
//             printf("[INFO] 设置手指 CAN_ID:%d -> 速度:%d -> 位置:%d\n", can_id, speed, position);

                
//             // 实时获取位置信息
//             printf("[INFO] 开始实时监控位置...\n");
//             int16_t current_position = 0;
//             int16_t last_position = -1;
//             auto start_time = std::chrono::steady_clock::now();
//             uint8_t id;
//             uint32_t data;
            
//             while (true) {
//                 // 获取当前手指数据
                
//                 get_finger_data();
//                 data = g_finger_pos[can_id-1]; // 获取初始位置
//                 current_position = data & 0xFFFF;
//                 // id = ((can_id-1) >> 16) & 0xFF;
//                 // 只有当位置变化时才打印
//                 if (current_position != last_position) {
//                     auto current_time = std::chrono::steady_clock::now();
//                     auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
                    
//                     printf("[实时位置] 时间: %ldms, 当前id：%d,当前位置: %d, 目标位置: %d\n", 
//                         elapsed, can_id, current_position, position);
//                     last_position = current_position;
//                 }
                
//                 // 检查是否到达目标位置（允许一定误差）
//                 if (abs(current_position - position) <= 20) { // 50个单位的误差范围
//                     printf("[INFO] 手指已到达目标位置！\n");
//                     break;
//                 }
                
//                 // 超时保护（例如10秒超时）
//                 auto current_time = std::chrono::steady_clock::now();
//                 auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count();
//                 if (elapsed > 100) {
//                     printf("[WARNING] 操作超时！当前位置: %d\n", current_position);
//                     break;
//                 }
                
//                 std::this_thread::sleep_for(std::chrono::milliseconds(50)); // 设定采样间隔
//             }
            
//             return 0;
//         }

//             std::this_thread::sleep_for(std::chrono::milliseconds(10));
//         }
//     } catch (const std::exception& e) {
//         printf("[ERROR] 参数解析失败: %s\n", e.what());
//     }
    
//     return 0;   // 
// }

// int SetFingers(const std::vector<std::string>& input) {
//     if (input.size() < 4 || (input.size() - 1) % 3 != 0) {
//         printf("[ERROR] 用法: SetFingers <can_id1> <speed1> <position1> <can_id2> <speed2> <position2> ...\n");
//         return 0;
//     }

//     // 设置所有手指
//     std::vector<std::tuple<uint8_t, int16_t, int16_t>> fingers; // can_id, speed, target_position
//     for (size_t i = 1; i < input.size(); i += 3) {
//         uint8_t can_id = static_cast<uint8_t>(std::stoul(input[i], nullptr, 0));
//         int16_t speed = static_cast<int16_t>(std::stoul(input[i+1], nullptr, 0));
//         int16_t position = static_cast<int16_t>(std::stoul(input[i+2], nullptr, 0));
        
//         set_position(can_id, speed, position);
//         fingers.push_back({can_id, speed, position});
//         printf("[INFO] 设置手指 CAN_ID:%d 速度:%d 位置:%d\n", can_id, speed, position);
//         std::this_thread::sleep_for(std::chrono::milliseconds(10));
//     }

//     // 实时监控所有手指
//     printf("[INFO] 开始实时监控所有手指位置...\n");
//     auto start_time = std::chrono::steady_clock::now();
//     std::vector<int16_t> last_positions(fingers.size(), -1);
    
//     while (true) {
//         bool all_reached = true;
//         bool any_changed = false;
        
//         auto current_time = std::chrono::steady_clock::now();
//         auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
        
//         // 检查每个手指
//         printf("[实时位置] 时间: %ldms - ", elapsed_ms);
//         for (size_t i = 0; i < fingers.size(); i++) {
//             get_finger_data();
//             uint32_t data = g_finger_pos[std::get<0>(fingers[i]) - 1];
//             int16_t current_pos = data & 0xFFFF;
//             uint8_t current_id = (data >> 16) & 0xFF;
            
//             auto [can_id, speed, target_pos] = fingers[i];
            
//             // 检查位置变化
//             if (current_pos != last_positions[i]) {
//                 any_changed = true;
//                 last_positions[i] = current_pos;
//             }
            
//             // 打印当前位置
//             if (abs(current_pos - target_pos) <= 20) {
//                 printf("手指%d:%d✓ ", can_id, current_pos);
//             } else {
//                 printf("手指%d:%d ", can_id, current_pos);
//                 all_reached = false;
//             }
//         }
//         printf("\n");
        
//         if (all_reached) {
//             printf("[INFO] 所有手指到达目标！\n");
//             break;
//         }
        
//         // 超时检查
//         auto elapsed_sec = std::chrono::duration_cast<std::chrono::seconds>(current_time - start_time).count();
//         if (elapsed_sec > 10) {
//             printf("[WARNING] 操作超时！\n");
//             break;
//         }
        
//         std::this_thread::sleep_for(std::chrono::milliseconds(100));
//     }
    
//     return 0;
// }

int SetFingersSmooth(const std::vector<uint8_t>& ids,
                     const std::vector<int16_t>& speeds,
                     const std::vector<int16_t>& start_pos,
                     const std::vector<int16_t>& end_pos,
                     int duration_ms,
                     int steps) {
    if (ids.size() != speeds.size() || ids.size() != start_pos.size() || ids.size() != end_pos.size()) {
        printf("[ERROR] 参数数量不一致\n");
        return 0;
    }

    // for (int i = 0; i <= steps; i++) {
    //     for (size_t j = 0; j < ids.size(); j++) {
    //         int16_t pos = static_cast<int16_t>(
    //             cos_interpolation(start_pos[j], end_pos[j], i, steps)
    //         );
    //         set_position(ids[j], pos);
    //     }
    //     std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms / steps));
    // }
    auto start_time = std::chrono::steady_clock::now();

    for (int i = 0; i <= steps; i++) {
    // 计算当前时间目标点
        auto next_tick = start_time + std::chrono::milliseconds(duration_ms * i / steps);

    // 插值计算
        for (size_t j = 0; j < ids.size(); j++) {
            int16_t pos = static_cast<int16_t>(
                cos_interpolation(start_pos[j], end_pos[j], i, steps)
            );
            set_position(ids[j], speeds[j], pos);

            // std::this_thread::sleep  _for(std::chrono::milliseconds(13));
        }

    // 等待到下一步的确切时间
        std::this_thread::sleep_until(next_tick);
    }
    return 0;
}


// -----------------------------------------
// 字符串转数组工具函数
// 支持格式: "1,2,3" 或 " 1, 2 , 3"
// -----------------------------------------
template<typename T>
std::vector<T> parse_list(const std::string& str) {
    std::vector<T> result;
    std::stringstream ss(str);
    std::string token;

    while (std::getline(ss, token, ',')) {
        token.erase(0, token.find_first_not_of(" \t\r\n"));
        token.erase(token.find_last_not_of(" \t\r\n") + 1);
        if (!token.empty()) {
            if constexpr (std::is_same<T, uint8_t>::value)
                result.push_back(static_cast<uint8_t>(std::stoi(token)));
            else if constexpr (std::is_same<T, int16_t>::value)
                result.push_back(static_cast<int16_t>(std::stoi(token)));
        }
    }

    return result;
}

// -----------------------------------------
// 命令接口封装：支持命令行输入
// -----------------------------------------
int SetFingersSmoothAdapter(const std::vector<std::string>& args) {
    if (args.size() < 6) {
        printf("[ERROR] 用法: SetFingersSmooth <id1,id2,...> <speed1,speed2,...> <start_pos1,start_pos2,...> <end_pos1,end_pos2,...> <duration_ms> <steps>\n");
        printf("例如: SetFingersSmooth 4,5 500,600 0,0 1200,1200 3000 300\n");
        return 0;
    }

    try {
        std::vector<uint8_t> ids = parse_list<uint8_t>(args[1]);
        std::vector<int16_t> speeds = parse_list<int16_t>(args[2]);
        std::vector<int16_t> start_pos = parse_list<int16_t>(args[3]);
        std::vector<int16_t> end_pos = parse_list<int16_t>(args[4]);
        int duration_ms = std::stoi(args[5]);
        int steps = std::stoi(args[6]);

        if (ids.empty() || speeds.empty() || start_pos.empty() || end_pos.empty()) {
            printf("[ERROR] 解析后参数为空，请检查输入格式\n");
            return 0;
        }

        if (ids.size() != speeds.size() || ids.size() != start_pos.size() || ids.size() != end_pos.size()) {
            printf("[ERROR] 参数数量不匹配: IDs(%zu), 速度(%zu), 起始位置(%zu), 目标位置(%zu)\n",
                   ids.size(), speeds.size(), start_pos.size(), end_pos.size());
            return 0;
        }

        printf("[INFO] 平滑控制 %zu 个手指:\n", ids.size());
        for (size_t i = 0; i < ids.size(); i++) {
            printf("    手指%d: 速度%d, 位置%d -> %d\n", ids[i], speeds[i], start_pos[i], end_pos[i]);
        }
        printf("持续时间: %dms, 步数: %d\n", duration_ms, steps);

        return SetFingersSmooth(ids, speeds, start_pos, end_pos, duration_ms, steps);

    } catch (const std::exception& e) {
        printf("[ERROR] 参数解析失败: %s\n", e.what());
        printf("[提示] 请确保所有参数都是有效的数字，且没有多余空格\n");
        return 0;
    }
}

// 顺序控制多个手指（带延迟）
// SetFingersSeq 300 2 600 2 0 3 1200 3 0 4 1200 4 0 5 1200 5 0 6 1200 6 0 5 1200 5 0 4 1200 4 0 3 1200 3 0 2 600 2 0
// SetFingersSeq 300 1 1000 1 0 3 1200 3 0 4 1200 4 0 5 1200 5 0 6 1200 6 0 5 1200 5 0 4 1200 4 0 3 1200 3 0 1 1000 1 0
int SetFingersSeq(const std::vector<std::string>& input) {
    if (input.size() < 5) {
        printf("[ERROR] 用法: SetFingersSeq <delay_ms> <can_id1> <speed1> <position1> <can_id2> <speed2> <position2> ...\n");
        printf("例如: SetFingersSeq 500 1 300 1000 2 400 1500 3 500 1200\n");
        return 0;
    }

    try {
        int delay_ms = std::stoi(input[1]);

        for (size_t i = 2; i < input.size(); i += 3) {
            uint8_t can_id = static_cast<uint8_t>(std::stoul(input[i], nullptr, 0));
            int16_t speed = static_cast<int16_t>(std::stoul(input[i+1], nullptr, 0));
            int16_t position = static_cast<int16_t>(std::stoul(input[i+2], nullptr, 0));

            set_position(can_id, speed, position);
            printf("[INFO] 设置手指 CAN_ID:%d -> 速度:%d -> 位置:%d\n", can_id, speed, position);

            if (i + 3 < input.size()) {
                printf("[INFO] 等待 %dms...\n", delay_ms);
                std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
            }
        }
    } catch (const std::exception& e) {
        printf("[ERROR] 参数解析失败: %s\n", e.what());
    }

    return 0;   // 
}

// 预定义手势命令（带速度控制）
int Gesture(const std::vector<std::string>& input) {
    if (input.size() < 2) {
        printf("[ERROR] 用法: Gesture <gesture_name>\n");
        printf("可用手势: open, close, pinch, grip\n");
        return 0;
    }

    const std::string& gesture_name = input[1];
    int16_t default_speed = 500; // 默认速度


    if (gesture_name == "open") {
        printf("[INFO] 执行张开手势\n");
        SetFingers({"SetFingers", "1", std::to_string(default_speed), "0", 
                                      "2", std::to_string(default_speed), "0", 
                                      "3", std::to_string(default_speed), "0", 
                                      "4", std::to_string(default_speed), "0", 
                                      "5", std::to_string(default_speed), "80", 
                                      "6", std::to_string(default_speed), "80"});
    }

    else if (gesture_name == "close") {
        printf("[INFO] 执行闭合手势\n");
        SetFingers({"SetFingers", "1", std::to_string(default_speed), "200", 
                                      "3", std::to_string(default_speed), "1600", 
                                      "4", std::to_string(default_speed), "1600", 
                                      "5", std::to_string(default_speed), "1700", 
                                      "6", std::to_string(default_speed), "1700"});

        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        SetFingers({"SetFingers", "1", std::to_string(default_speed), "0", 
                                      "3", std::to_string(default_speed), "0", 
                                      "4", std::to_string(default_speed), "0", 
                                      "5", std::to_string(default_speed), "80", 
                                      "6", std::to_string(default_speed), "80"});
        // ... 其他重复动作类似修改
    }
    else if (gesture_name == "pinch") {
        printf("[INFO] 执行捏取手势\n");
        SetFingers({"SetFingers", "1", std::to_string(default_speed), "550", 
                                      "3", std::to_string(default_speed), "800", 
                                      "4", std::to_string(default_speed), "1200", 
                                      "5", std::to_string(default_speed), "1300", 
                                      "6", std::to_string(default_speed), "1300"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));  // 等 200ms
        // get_finger_data();


        SetFingers({"SetFingers", "1", std::to_string(default_speed), "0", 
                                      "3", std::to_string(default_speed), "0", 
                                      "4", std::to_string(default_speed), "0", 
                                      "5", std::to_string(default_speed), "80", 
                                      "6", std::to_string(default_speed), "80"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));  // 等 200ms
        // get_finger_data();


        SetFingers({"SetFingers", "1", std::to_string(default_speed), "550", 
                                      "3", std::to_string(default_speed), "800", 
                                      "4", std::to_string(default_speed), "1200", 
                                      "5", std::to_string(default_speed), "1300", 
                                      "6", std::to_string(default_speed), "1300"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));  // 等 200ms
        // get_finger_data();


        SetFingers({"SetFingers", "1", std::to_string(default_speed), "0", 
                                      "3", std::to_string(default_speed), "0", 
                                      "4", std::to_string(default_speed), "0", 
                                      "5", std::to_string(default_speed), "80", 
                                      "6", std::to_string(default_speed), "80"});
        // get_finger_data();

        std::this_thread::sleep_for(std::chrono::milliseconds(2000));  // 等 200ms

        SetFingers({"SetFingers", "1", std::to_string(default_speed), "800", 
                                      "3", std::to_string(default_speed), "700"});
        //std::this_thread::sleep_for(std::chrono::milliseconds(2000));  // 等 200ms

        //SetFingers({"SetFingers", "1", "0", "3", "0"});

    }
    else if (gesture_name == "grab") {
        printf("[INFO] 执行捏取手势\n");
    //     SetFingers({"SetFingers", "1", "1000"});
    // //    SetFingers({"SetFingers", "2", "550", "3", "1000", "4", "1000", "5", "1000", "6", "1000"});
    //     std::this_thread::sleep_for(std::chrono::milliseconds(200));  // 等 200ms

    //     SetFingers({"SetFingers", "2", "0", "3", "0", "4", "0", "5", "80", "6", "80"});
    //     std::this_thread::sleep_for(std::chrono::milliseconds(200));  // 等 200ms

    //     SetFingers({"SetFingers", "2", "550", "3", "1200", "4", "1200", "5", "1300", "6", "1300"});
    //     std::this_thread::sleep_for(std::chrono::milliseconds(200));  // 等 200ms

    //     SetFingers({"SetFingers", "2", "0", "3", "0", "4", "0", "5", "80", "6", "80"});
    //     std::this_thread::sleep_for(std::chrono::milliseconds(500));  // 等 200ms

    //     SetFingers({"SetFingers", "1", "800", "3", "790"});
    }
    else {
        printf("[ERROR] 未知手势: %s\n", gesture_name.c_str());
    }

    return 0;   // 
}

struct FingerWave {
    uint8_t can_id;
    int16_t speed;
    int16_t position;
    int delay_ms; 
};

void SetFingersWave(const std::vector<FingerWave>& wave) {
    std::vector<std::thread> threads;

    for (const auto& f : wave) {
        // 每个手指独立线程执行
        threads.emplace_back([f]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(f.delay_ms));
            set_position(f.can_id,f.speed, f.position);
            printf("[INFO] 波浪式设置手指 CAN_ID:%d -> 速度:%d -> 位置:%d (延迟 %dms)\n",
                   f.can_id, f.speed, f.position, f.delay_ms);
        });
    }

    // 等待所有手指动作完成
    for (auto& t : threads) {
        t.join();
    }
}

// 波浪手指动作（带速度控制）

int WaveHand(const std::vector<std::string>& input) {
    if (input.size() < 2) {
        printf("[ERROR] 用法: WaveHand <次数> [速度]\n");
        printf("例如: WaveHand 3 500\n");
        return 0;
    }

    int cycles = std::stoi(input[1]);  // 循环次数
    int16_t speed = input.size() > 2 ? static_cast<int16_t>(std::stoi(input[2])) : 500;  // 可配置速度
    int delay = 100;  // 每根手指延迟ms
    // std::vector<uint8_t> fingers = {2, 3, 4, 5, 6};  // 手指 CAN_ID
    std::vector<uint8_t> fingers = {3, 4, 5, 6};  // 手指 CAN_ID

    int16_t bend_pos = 1200;  // 弯曲位置

    for (int c = 0; c < cycles; ++c) {
        printf("[INFO] 波浪手指循环 %d/%d - 弯曲 (速度:%d)\n", c+1, cycles, speed);

        // 弯曲波浪
        for (size_t i = 0; i < fingers.size(); ++i) {
            set_position(fingers[i], speed, bend_pos);  // 使用带速度的函数
            printf("[INFO] 波浪式设置手指 CAN_ID:%d -> 速度:%d -> 位置:%d\n", 
                   fingers[i], speed, bend_pos);            
            std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 可选，手指停留时间

        printf("[INFO] 波浪手指循环 %d/%d - 复原\n", c+1, cycles);

        // 复原波浪
        for (size_t i = 0; i < fingers.size(); ++i) {
            set_position(fingers[i], speed, 0);  // 使用带速度的函数
            printf("[INFO] 波浪式复原手指 CAN_ID:%d -> 速度:%d -> 位置:0\n", 
                   fingers[i], speed);
            std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 可选，手指停留时间
    }

    return 0; // CLI继续运行
}

// 高级波浪动作，分别设置每个手指的速度和位置
int AdvancedWaveHand(const std::vector<std::string>& input) {
    if (input.size() < 8) {
        printf("[ERROR] 用法: AdvancedWaveHand <delay_ms> <can_id1> <speed1> <pos1> <can_id2> <speed2> <pos2> ...\n");
        printf("例如: AdvancedWaveHand 100 3 500 1200 4 600 1300 5 400 1100 6 700 1400\n");
        return 0;
    }

    try {
        int delay_ms = std::stoi(input[1]);
        std::vector<FingerWave> wave;

        // 解析参数
        for (size_t i = 2; i < input.size(); i += 3) {
            FingerWave f;
            f.can_id = static_cast<uint8_t>(std::stoul(input[i], nullptr, 0));
            f.speed = static_cast<int16_t>(std::stoul(input[i+1], nullptr, 0));
            f.position = static_cast<int16_t>(std::stoul(input[i+2], nullptr, 0));
            f.delay_ms = (i - 2) / 3 * delay_ms;  // 计算每个手指的延迟时间
            
            wave.push_back(f);
            
            printf("[INFO] 配置手指 CAN_ID:%d -> 速度:%d -> 位置:%d -> 延迟:%dms\n", 
                   f.can_id, f.speed, f.position, f.delay_ms);
        }

        printf("[INFO] 开始高级波浪动作...\n");
        SetFingersWave(wave);
        printf("[INFO] 高级波浪动作完成\n");

    } catch (const std::exception& e) {
        printf("[ERROR] 参数解析失败: %s\n", e.what());
    }

    return 0;
}


// ============================================================================
// 主程序
// ============================================================================
int main() {
    printf("EtherCAT Master(SOEM) Start:\n");
    ethercat_init("enP8p1s0");

    ethercat_thread_start();

    cr::Console cli("[RoboticHand] > ");

    // 注册机械手控制命令
    cli.registerCommand("HandInit", HandInit);
    cli.registerCommand("HandStart", HandStart);
    cli.registerCommand("HandStop", HandStop);
    cli.registerCommand("HandStatus", HandStatus);
    cli.registerCommand("HandReset", HandReset);
    cli.registerCommand("HandConfig", HandConfig);
    cli.registerCommand("TestSensor", TestSensor);
    cli.registerCommand("TestMotor", TestMotor);
    cli.registerCommand("AutoDemo", AutoDemo);
    cli.registerCommand("SetFinger", set_finger);
    cli.registerCommand("SetFingers", SetFingers);
    cli.registerCommand("SetFingersSeq", SetFingersSeq);
    cli.registerCommand("Gesture", Gesture);
    cli.registerCommand("WaveHand", WaveHand);
    cli.registerCommand("AdvancedWaveHand", AdvancedWaveHand);  
    // cli.registerCommand("SetFingerLoop", set_finger_loop);
    // cli.registerCommand("SendCANFrame", SendCANFrame);

    cli.registerCommand("SetFingersSmooth", SetFingersSmoothAdapter);

    cli.registerCommand("exit", [](const std::vector<std::string>& args) {
        printf("收到退出命令，程序即将结束...\n");
        return 1; 
    });

    printf("\n=== 机械手控制系统已就绪 ===\n");
    // printf("输入 'help' 查看可用命令\n");
    printf("输入 'HandInit' 初始化机械手控制器\n");
    // printf("输入 'AutoDemo' 运行自动演示\n");
    printf("输入 'exit' 退出程序\n");
    printf("============================\n\n");

    // 主循环
    int retCode = 0;
    while (retCode == 0) {
        retCode = cli.readLine();
    }

    // 清理资源
    printf("\n正在清理资源...\n");
    if (hand_controller) {
        hand_controller->stopGraspSequence();
        hand_controller.reset();
    }
    if (hardware_interface) {
        hardware_interface->cleanup();
        hardware_interface.reset();
    }

    ethercat_thread_jion();

    printf("程序已退出\n");
    return 0;
}
