#include <cstdio>
#include <chrono>
#include <thread>
#include <memory>
#include "Console.hpp"
#include "encos.h"
#include "time.h"
#include "motor.h"
#include "robotic_hand_controller.hpp" 

#include <vector>
#include <functional>
#include <iostream>
#include <sstream>
#include <cmath>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <string>

#include <mutex>
#include <atomic>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/int32.hpp"

extern "C" {
#include "ethercat.h"
}

namespace cr = CppReadline;

// 全局控制器实例
std::unique_ptr<RoboticHandController> hand_controller = nullptr;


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

void stop_motor(uint8_t can_id)
{
    EtherCAT_Msg tx_message = {0};
    static uint8_t data = 0;

    int index = 3;
    tx_message.motor[index].id = 0x01;
    tx_message.motor[index].rtr = 0;
    tx_message.motor[index].dlc = 2;
    tx_message.motor[index].data[0] = 0xFF;
    tx_message.motor[index].data[1] = data | (1<<(can_id - 1));
    // ethercat_send_message_queue(0, tx_message, NULL, 100);
    ethercat_send_message_continue(0, tx_message);
}

int StopAll(const std::vector<std::string>& input)
{
    (void)input;  // 不使用输入参数

    printf("[INFO] 正在停止所有电机...\n");

    try {
        for (uint8_t id = 1; id <= 6; ++id) {
            stop_motor(id);
            printf("[INFO] 已发送停止命令: 电机-%d\n", id);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        printf("[INFO] 所有电机停止命令已发送完成。\n");
    } catch (const std::exception& e) {
        printf("[ERROR] 停止电机时出错: %s\n", e.what());
        return -1;
    }

    return 0;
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
static int16_t g_finger_pos[6] = {0};
static int16_t g_finger_cur[6] = {0};
static int16_t g_finger_adc[6] = {0};
uint32_t get_finger_data()
{
    uint8_t index = rx_finger_continued.motor[g_finger_passage].data[0] - 1;
    // g_finger_pos[index] = (rx_finger_continued.motor[g_finger_passage].data[1] << 8) | 
    //     rx_finger_continued.motor[g_finger_passage].data[2];

     int16_t _pos = (rx_finger_continued.motor[g_finger_passage].data[1] << 8) | 
        rx_finger_continued.motor[g_finger_passage].data[2];
    if (_pos <= 2020 && _pos >= -20){
        g_finger_pos[index] = _pos;
    } else {
        // printf("ID:%d-位置异常%d, 忽略此次数据\n", index + 1, _pos);
    }
    
    g_finger_cur[index] = (rx_finger_continued.motor[g_finger_passage].data[3] << 8) | 
        rx_finger_continued.motor[g_finger_passage].data[4];
    g_finger_adc[index] = (rx_finger_continued.motor[g_finger_passage].data[5] << 8) | 
        rx_finger_continued.motor[g_finger_passage].data[6];    
        // printf("ID:%d-当前读数%d\n", index + 1,g_finger_pos[index]); 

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
    float current_backup[5];
    for (size_t i = 1; i < input.size(); i += 3) {
        can_id[cmd_index] = static_cast<uint8_t>(std::stoul(input[i], nullptr, 0));
        speed[cmd_index] = static_cast<int16_t>(std::stoul(input[i+1], nullptr, 0));
        position[cmd_index] = static_cast<int16_t>(std::stoul(input[i+2], nullptr, 0));
        flag &= ~(1 << (can_id[cmd_index] - 1));
        // printf("[INFO] 同时设置 手指-%d 位置:%d\n", can_id[cmd_index], position[cmd_index]);
        set_position(can_id[cmd_index], speed[cmd_index], position[cmd_index]);
        // printf("%d-%d-%d\r\n", can_id[cmd_index], speed[cmd_index], position[cmd_index]);
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        get_finger_data();
        current_backup[can_id[cmd_index]-1] = g_finger_adc[can_id[cmd_index]-1] * 3.3 / 4095;
        // printf("%f-%d\r\n", current_backup[can_id[cmd_index]-1], g_finger_adc[can_id[cmd_index]-1]);
        cmd_index++;
       
    }
    // printf("SET flag:%#x\n", flag);

    // // 设置所有手指
    // try {
    //     while(flag != 0xFF) {
    //         for (size_t i = 0; i < cmd_index; i++) {
    //             set_position(can_id[i], speed[i], position[i]);
    //             fingers.push_back({can_id[i], speed[i], position[i]});
    //             std::this_thread::sleep_for(std::chrono::milliseconds(10));
    //             get_finger_data();
    //             if (current_backup[can_id[i]-1] == 0){
    //                 current_backup[can_id[i]-1] =  g_finger_adc[can_id[i]-1]* 3.3 / 4095;
    //             }
                
    //             float _adc_now = g_finger_adc[can_id[i]-1] * 3.3 / 4095;
    //             float delta = _adc_now - current_backup[can_id[i]-1];
    //             float _diff = 0.5;
    //             printf("id: %d, pos: %d, t_pos: %d, ADC:%.3f--%.3f, delta:%.3f\n",  
    //                 can_id[i], g_finger_pos[can_id[i]-1], position[i], _adc_now, current_backup[can_id[i]-1], delta); 
                
    //             if ((delta> _diff || delta < -_diff)){
    //                 stop_motor(can_id[i]);
    //                 flag |= (1 << (can_id[i] - 1));
    //                 //printf("flag:%#x\n", flag);
    //             }else if(abs(g_finger_pos[can_id[i]-1] - position[i]) <= 20){
    //                 flag |= (1 << (can_id[i] - 1));
    //                 //printf("flag:%#x\n", flag);
    //             }
    //         }
    //     }
    //     printf("[INFO] 所有手指控制命令已完成\n");
    // } catch (const std::exception& e) {
    //     printf("[ERROR] 参数解析失败: %s\n", e.what());
    //     return -1;
    // }
    return 0;
}
    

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
// SetFingersSeq 500 2 1000 400 2 1000 0 3 3000 1000 3 3000 0 4 3000 1000 4 3000 0 5 3000 1000 5 3000 0 6 3000 1000 6 3000 0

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
    int delay = 200;  // 每根手指延迟ms
    // std::vector<uint8_t> fingers = {2, 3, 4, 5, 6};  // 手指 CAN_ID
    std::vector<uint8_t> fingers = {3, 4, 5, 6};  // 手指 CAN_ID

    int16_t bend_pos = 1200;  // 弯曲位置

    for (int c = 0; c < cycles; ++c) {
        printf("[INFO] 波浪手指循环 %d/%d - 弯曲 (速度:%d)\n", c+1, cycles, speed);

        // 弯曲波浪
        for (size_t i = 0; i < fingers.size(); ++i) {
            set_position(fingers[i], speed, bend_pos);  // 使用带速度的函数
            // printf("[INFO] 波浪式设置手指 CAN_ID:%d -> 速度:%d -> 位置:%d\n", 
            //        fingers[i], speed, bend_pos);            
            std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // 可选，手指停留时间

        printf("[INFO] 波浪手指循环 %d/%d - 复原\n", c+1, cycles);

        // 复原波浪
        for (size_t i = 0; i < fingers.size(); ++i) {
            set_position(fingers[i], speed, 0);  // 使用带速度的函数
            // printf("[INFO] 波浪式复原手指 CAN_ID:%d -> 速度:%d -> 位置:0\n", 
            //        fingers[i], speed);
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


// 预定义手势命令（带速度控制）
int Gesture(const std::vector<std::string>& input) {
    if (input.size() < 2) {
        printf("[ERROR] 用法: Gesture <gesture_name>\n");
        printf("可用手势: open, close, pinch, grip\n");
        return 0;
    }

    const std::string& gesture_name = input[1];
    int16_t default_speed = 1500; // 默认速度


    if (gesture_name == "open") {
        printf("[INFO] 执行张开手势\n");
        SetFingers({"SetFingers",
                                    //   "1", std::to_string(default_speed), "200", 
                                      "2", std::to_string(default_speed), "0", 
                                      "3", std::to_string(default_speed), "0", 
                                      "4", std::to_string(default_speed), "0", 
                                      "5", std::to_string(default_speed), "0", 
                                      "6", std::to_string(default_speed), "0"});
    }

    else if (gesture_name == "close") {
        // printf("[INFO] 执行闭合手势\n");
        SetFingers({"SetFingers",     "2", std::to_string(2000), "600", 
                                      "3", std::to_string(5000), "1500", 
                                      "4", std::to_string(5000), "1500", 
                                      "5", std::to_string(5000), "1500", 
                                      "6", std::to_string(5000), "1500"});

        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        SetFingers({"SetFingers",     "2", std::to_string(2000), "0", 
                                      "3", std::to_string(5000), "0", 
                                      "4", std::to_string(5000), "0", 
                                      "5", std::to_string(5000), "0", 
                                      "6", std::to_string(5000), "0"});

        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        SetFingers({"SetFingers",     "2", std::to_string(2000), "600", 
                                      "3", std::to_string(5000), "1500", 
                                      "4", std::to_string(5000), "1500", 
                                      "5", std::to_string(5000), "1500", 
                                      "6", std::to_string(5000), "1500"});

        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        SetFingers({"SetFingers",     "2", std::to_string(2000), "0", 
                                      "3", std::to_string(5000), "0", 
                                      "4", std::to_string(5000), "0", 
                                      "5", std::to_string(5000), "0", 
                                      "6", std::to_string(5000), "0"});

        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        SetFingers({"SetFingers",     "2", std::to_string(2000), "600", 
                                      "3", std::to_string(5000), "1500", 
                                      "4", std::to_string(5000), "1500", 
                                      "5", std::to_string(5000), "1500", 
                                      "6", std::to_string(5000), "1500"});

        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        SetFingers({"SetFingers",     "2", std::to_string(2000), "0", 
                                      "3", std::to_string(5000), "0", 
                                      "4", std::to_string(5000), "0", 
                                      "5", std::to_string(5000), "0", 
                                      "6", std::to_string(5000), "0"});
        std::this_thread::sleep_for(std::chrono::milliseconds(300));


    }
    else if (gesture_name == "pinch") {
        printf("[INFO] 执行捏取手势\n");
        // SetFingers({"SetFingers",
        //                               "3", std::to_string(default_speed), "1200", 
        //                               "4", std::to_string(default_speed), "1200", 
        //                               "5", std::to_string(1600), "1250", 
        //                               "6", std::to_string(default_speed), "1250"});
        // std::this_thread::sleep_for(std::chrono::milliseconds(800));  // 等 200ms

        // SetFingers({"SetFingers", 
        //                               "3", std::to_string(default_speed), "0", 
        //                               "4", std::to_string(default_speed), "0", 
        //                               "5", std::to_string(1600), "0", 
        //                               "6", std::to_string(default_speed), "0"});
        // std::this_thread::sleep_for(std::chrono::milliseconds(800));  // 等 200ms

        // SetFingers({"SetFingers", 
        //                               "3", std::to_string(default_speed), "1200", 
        //                               "4", std::to_string(default_speed), "1200", 
        //                               "5", std::to_string(1600), "1250", 
        //                               "6", std::to_string(default_speed), "1250"});
        // std::this_thread::sleep_for(std::chrono::milliseconds(800));  // 等 200ms

        // SetFingers({"SetFingers",  
        //                               "3", std::to_string(default_speed), "0", 
        //                               "4", std::to_string(default_speed), "0", 
        //                               "5", std::to_string(1600), "0", 
        //                               "6", std::to_string(default_speed), "0"});
        // std::this_thread::sleep_for(std::chrono::milliseconds(800));  // 等 200ms
        
        SetFingers({"SetFingers", "1", std::to_string(default_speed), "1400"});
        std::this_thread::sleep_for(std::chrono::milliseconds(200));  // 等 200ms

        SetFingers({"SetFingers", "2", "200", "500", 
                                      "3", "600", "1300"});

        std::this_thread::sleep_for(std::chrono::milliseconds(2000));  
        StopAll({"StopAll"});
        //SetFingers({"SetFingers", "1", "0", "3", "0"});

    }
    else if (gesture_name == "grab") {
        printf("[INFO] 执行抓握动作\n");
        SetFingers({"SetFingers", "1", "1000","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(500));  // 等 200ms
        // SetFingers({"SetFingers", "2", "300", "300","3", "500","500"});

        // SetFingers({"SetFingers", "2", "300","300", "3", "400", "400","4", "400", "400","5", "400", "400","6", "400", "400"});
        
        SetFingers({"SetFingers", "2", "400","550", "3", "400", "700","4", "400", "700","5", "450", "700","6", "450", "700"});
        std::this_thread::sleep_for(std::chrono::milliseconds(800));  // 等 200ms

        StopAll({"StopAll"});
    }
    else if (gesture_name == "click") {
        printf("[INFO] 执行抓握动作\n");
        SetFingers({"SetFingers", "1", "300","0", "2", "500","500" , "3", "400", "400","4", "400", "400","5", "450", "450","6", "450", "450"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));  // 等 200ms

        SetFingers({"SetFingers", "3", "2500","600"});
        std::this_thread::sleep_for(std::chrono::milliseconds(150));  // 等 200ms
        
        SetFingers({"SetFingers", "3", "2500","400"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));  // 等 200ms

        // SetFingers({"SetFingers", "4", "500","400"});
        // std::this_thread::sleep_for(std::chrono::milliseconds(150));  // 等 200ms
       
        // SetFingers({"SetFingers", "4", "100","700"});
        // std::this_thread::sleep_for(std::chrono::milliseconds(1000));  // 等 200ms
        StopAll({"StopAll"});
    }
    else if (gesture_name == "cut") {
        printf("[INFO] 执行剪纸动作\n");
        SetFingers({"SetFingers", "3", "500","700", "4", "500","700", "2", "200","200"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1500)); 
        
        SetFingers({"SetFingers", "3", "500","1500", "4", "500","1500", "2", "200","600"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));  

        SetFingers({"SetFingers", "3", "500","700", "4", "500","700", "2", "200","200"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        // SetFingers({"SetFingers", "3", "500","1500", "4", "500","1500", "2", "200","600"});
        // std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        // SetFingers({"SetFingers", "3", "500","700", "4", "500","700", "2", "200","200"});
    }
    else if (gesture_name == "slide1") {
        printf("[INFO] 执行抓握动作\n");
        SetFingers({"SetFingers", "1", "500","2","300","3","500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(200)); 
        SetFingers({"SetFingers", "1", "400"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        SetFingers({"SetFingers", "1", "600"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));   
        SetFingers({"SetFingers", "1", "400"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        SetFingers({"SetFingers", "1", "600"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));  
    }
    else if (gesture_name == "slide2") {
        printf("[INFO] 执行抓握动作\n");
        SetFingers({"SetFingers", "1", "500","2","300","3","500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(200)); 
        SetFingers({"SetFingers", "3", "450"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        SetFingers({"SetFingers", "3", "500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));   
        SetFingers({"SetFingers", "3", "450"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        SetFingers({"SetFingers", "3", "500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));  
    }
    else if (gesture_name == "pen") {
        printf("[INFO] 执行抓握动作\n");
        SetFingers({"SetFingers", "1", "1500","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1500)); 
        SetFingers({"SetFingers", "5", "1000","1500", "6", "1000","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        SetFingers({"SetFingers", "3", "500","1100", "4", "500","1100","2", "200","400"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));   
        StopAll({"StopAll"});
        // SetFingers({"SetFingers", "3", "500","1100", "4", "500","1100","2", "200","400"});

    }
    else if (gesture_name == "ball") {
        printf("[INFO] 执行抓握动作\n");
        
        SetFingers({"SetFingers", "2", "150","300", "3", "1500","700", "4", "1500","700","5", "2200","1100", "6", "2500","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));   

        StopAll({"StopAll"});

    }
    else if (gesture_name == "pen") {
        printf("[INFO] 执行抓握动作\n");
        SetFingers({"SetFingers", "1", "1500","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1500)); 
        SetFingers({"SetFingers", "5", "1000","1500", "6", "1000","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        SetFingers({"SetFingers", "3", "500","1100", "4", "500","1100","2", "200","400"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));   
        StopAll({"StopAll"});
        // SetFingers({"SetFingers", "3", "500","1100", "4", "500","1100","2", "200","400"});

    }
    else if (gesture_name == "cball") {
        printf("[INFO] 执行抓握动作\n");
        SetFingers({"SetFingers", "1", "1500","1600"});
        std::this_thread::sleep_for(std::chrono::milliseconds(1500)); 
        SetFingers({"SetFingers", "2", "200","400", "3", "500","1100","4", "500","1100","5", "700","1300","6", "800","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));   
        StopAll({"StopAll"});
        // SetFingers({"SetFingers", "3", "500","1100", "4", "500","1100","2", "200","400"});

    }
    else if (gesture_name == "test") {
        printf("[INFO] 执行压力测试\n");
        for (int i = 0; i < 10000; i++) {
            Gesture({"Gesture", "close"});
            printf("[INFO] 完成第 %d 次抓取\n", i+1);
        }
    }
    else if (gesture_name == "test2") {
        printf("[INFO] 执行提握负载测试\n");
        SetFingers({"SetFingers", "3", "1000","1500","4", "1000","1500","5", "1000","1500","6", "1000","1500"});
        std::this_thread::sleep_for(std::chrono::milliseconds(2000)); 
        SetFingers({"SetFingers", "2", "100","500"});
    }
    else {
        printf("[ERROR] 未知手势: %s\n", gesture_name.c_str());
    }

    return 0;   // 
}

class RoboticHandNode : public rclcpp::Node
{
public:
    RoboticHandNode() : Node("robotic_hand_controller")
    {
        ball_detector_subscriber_ = this->create_subscription<std_msgs::msg::String>(
            "ball_detected", 10,
            std::bind(&RoboticHandNode::ballDetectorCallback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "========================================");
        RCLCPP_INFO(this->get_logger(), "机械手ROS2节点已启动");
        RCLCPP_INFO(this->get_logger(), "订阅话题: ball_detected");
        RCLCPP_INFO(this->get_logger(), "等待球体检测信号...");
        RCLCPP_INFO(this->get_logger(), "========================================");
    }

private:
    void ballDetectorCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string signal = msg->data;
        // 只要检测到信号，就执行抓取
        if (!signal.empty()) {
            printf("[ROS2] 收到球体检测信号，执行抓取动作...\n");
            Gesture({"Gesture", "grab"});
            std::this_thread::sleep_for(std::chrono::milliseconds(2000));   
            Gesture({"Gesture", "open"});
        }
    }

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ball_detector_subscriber_;
};



// ============================================================================
// 主程序
// ============================================================================
int main(int argc, char** argv) {
    printf("EtherCAT Master(SOEM) Start:\n");
    ethercat_init("enP7p1s0");

    ethercat_thread_start();

    // // 初始化ROS2
    // rclcpp::init(argc, argv);
    
    // // 创建ROS2节点
    // auto node = std::make_shared<RoboticHandNode>();

    cr::Console cli("[RoboticHand] > ");

    // 注册机械手控制命令
    // cli.registerCommand("SetFinger", set_finger);
    cli.registerCommand("SetFingers", SetFingers);
    cli.registerCommand("SetFingersSeq", SetFingersSeq);
    cli.registerCommand("Gesture", Gesture);
    cli.registerCommand("WaveHand", WaveHand);
    cli.registerCommand("AdvancedWaveHand", AdvancedWaveHand);  
    // cli.registerCommand("SetFingerLoop", set_finger_loop);
    // cli.registerCommand("SendCANFrame", SendCANFrame);
    cli.registerCommand("Stopall", StopAll);  



    cli.registerCommand("SetFingersSmooth", SetFingersSmoothAdapter);

    cli.registerCommand("exit", [](const std::vector<std::string>& args) {
        printf("收到退出命令，程序即将结束...\n");
        return 1; 
    });

    // // 在独立线程中运行CLI
    // std::atomic<bool> running(true);
    // std::thread cli_thread([&cli, &running]() {
    //     int retCode = 0;
    //     while (retCode == 0 && running) {
    //         retCode = cli.readLine();
    //     }
    //     running = false;
    // });

    // 主循环
    int retCode = 0;
    while (retCode == 0) {
        retCode = cli.readLine();
    }
    
    // // 主线程运行ROS2 spin
    // RCLCPP_INFO(node->get_logger(), "开始ROS2消息循环...");
    // // while (rclcpp::ok() && running) {
    // //     rclcpp::spin_some(node);
    // //     std::this_thread::sleep_for(std::chrono::milliseconds(10));
    // // }
    // rclcpp::spin(node);

    // // 清理资源
    // printf("\n正在清理资源...\n");
    // running = false;
    // if (cli_thread.joinable()) {
    //     cli_thread.join();
    // }

    // if (hand_controller) {
    //     hand_controller->stopGraspSequence();
    //     hand_controller.reset();
    // }

    // rclcpp::shutdown();
    // ethercat_thread_jion();
    
//   // 清理资源
//     printf("\n正在清理资源...\n");
//     if (hand_controller) {
//         hand_controller->stopGraspSequence();
//         hand_controller.reset();
//     }
    

//     ethercat_thread_jion();



    printf("程序已退出\n");
    return 0;
}
