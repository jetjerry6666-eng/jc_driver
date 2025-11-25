#ifndef ROBOTIC_HAND_CONTROLLER_H
#define ROBOTIC_HAND_CONTROLLER_H

#include <algorithm> 
#include <cstdio>
#include <string>
#include <map>
#include <vector>
#include <functional>
#include <chrono>
#include <cmath>
#include <memory>

// 机械手状态枚举
enum class HandState {
    INIT,                      // 初始状态
    READY,                     // 准备就绪
    THUMB_ROTATING,            // 大拇指旋转中
    GRASPING,                  // 抓取中
    GRASPED,                   // 抓取成功
    COMPLETED,                 // 动作完成（限位停止）
    ERROR                      // 错误状态
};

// 电机类型枚举
enum class FingerType {
    THUMB_BASE,               // 大拇指旋转
    THUMB_FLEX,               // 大拇指弯曲
    INDEX,                    // 食指
    MIDDLE,                   // 中指
    RING,                     // 无名指
    PINKY                     // 小指
};

// 电机配置参数结构体
struct MotorConfig {
    int max_position;         // 最大位置
    int min_position;         // 最小位置 (默认0)
    int grasp_speed;          // 抓取速度 (0-100)
    int rotate_speed;         // 旋转速度 (0-100)
    int position_tolerance;   // 位置误差容忍度
    MotorConfig()
        : max_position(0), min_position(0), grasp_speed(50), 
          rotate_speed(40), position_tolerance(2) {}
    MotorConfig(int max_pos, int min_pos = 0, int g_speed = 50, 
                int r_speed = 40, int tolerance = 2)
        : max_position(max_pos), min_position(min_pos), 
          grasp_speed(g_speed), rotate_speed(r_speed), 
          position_tolerance(tolerance) {}
};

// 传感器配置参数结构体
struct SensorConfig {
    double voltage_threshold;  // 电压变化阈值 (V)
    double debounce_time;      // 去抖时间 (s)

    SensorConfig(double threshold = 0.3, double debounce = 0.2)
        : voltage_threshold(threshold), debounce_time(debounce) {}
};

// 传感器数据处理器类
class SensorProcessor {
private:
    SensorConfig config;
    double base_value;
    bool is_triggered;
    double trigger_start_time;
    double last_voltage;

public:
    SensorProcessor(const SensorConfig& sensor_config, double base_val = 0.0)
        : config(sensor_config), base_value(base_val), is_triggered(false),
          trigger_start_time(0.0), last_voltage(0.0) {}

    void setBaseValue(double base_val) {
        base_value = base_val;
    }

    bool checkTrigger(double current_voltage, double current_time) {
        last_voltage = current_voltage;
        double voltage_delta = std::abs(current_voltage - base_value);

        // 阈值检测
        if (voltage_delta >= config.voltage_threshold) {
            if (!is_triggered) {
                // 首次触发，记录时间
                trigger_start_time = current_time;
                is_triggered = true;
                printf("[DEBUG] 传感器首次触发，ΔV: %.3fV\n", voltage_delta);
            }

            // 检查是否持续超过去抖时间
            if (current_time - trigger_start_time >= config.debounce_time) {
                return true;
            }
        } else {
            // 信号低于阈值，重置触发状态
            is_triggered = false;
        }

        return false;
    }

    double getVoltageDelta() const {
        return std::abs(last_voltage - base_value);
    }

    void reset() {
        is_triggered = false;
        trigger_start_time = 0.0;
    }

    // Getters for status
    double getBaseValue() const { return base_value; }
    double getLastVoltage() const { return last_voltage; }
    bool getIsTriggered() const { return is_triggered; }
};

// 同步运动控制器类
class SynchronizedMotionController {
private:
    std::map<FingerType, double> speed_ratios;

public:
    void configureSpeedRatios(const std::map<FingerType, double>& ratios) {
        speed_ratios = ratios;
    }

    std::map<FingerType, int> calculateSynchronizedSpeeds(
        const std::vector<FingerType>& active_fingers, int base_speed) {
        std::map<FingerType, int> speeds;
        for (const auto& finger : active_fingers) {
            double ratio = 1.0;
            auto it = speed_ratios.find(finger);
            if (it != speed_ratios.end()) {
                ratio = it->second;
            }
            speeds[finger] = static_cast<int>(base_speed * ratio);
        }
        return speeds;
    }
};

// 字符串转换辅助函数
std::string fingerTypeToString(FingerType finger) {
    switch (finger) {
        case FingerType::THUMB_BASE: return "thumb_base";
        case FingerType::THUMB_FLEX: return "thumb_flex";
        case FingerType::INDEX: return "index";
        case FingerType::MIDDLE: return "middle";
        case FingerType::RING: return "ring";
        case FingerType::PINKY: return "pinky";
        default: return "unknown";
    }
}

std::string handStateToString(HandState state) {
    switch (state) {
        case HandState::INIT: return "INIT";
        case HandState::READY: return "READY";
        case HandState::THUMB_ROTATING: return "THUMB_ROTATING";
        case HandState::GRASPING: return "GRASPING";
        case HandState::GRASPED: return "GRASPED";
        case HandState::COMPLETED: return "COMPLETED";
        case HandState::ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}

// 获取当前时间戳（秒）
double getCurrentTime() {
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = now.time_since_epoch();
    return std::chrono::duration<double>(duration).count();
}

// 机械手控制器主类
class RoboticHandController {
private:
    // 底层接口回调函数
    std::function<void(const std::string&, int, int)> control_motor;
    std::function<double(int)> read_sensor;
    std::function<void(const std::string&)> stop_motor;
    std::function<int(const std::string&)> get_motor_position;

    // 配置参数
    std::map<FingerType, MotorConfig> motor_configs;
    SensorConfig sensor_config;

    // 传感器处理器（5个传感器）
    std::vector<std::unique_ptr<SensorProcessor>> sensor_processors;

    // 同步运动控制器
    std::unique_ptr<SynchronizedMotionController> sync_controller;

    // 状态变量
    HandState state;
    bool is_running;
    std::vector<FingerType> active_fingers;
    std::vector<FingerType> stopped_fingers;

    // 初始化电机配置
    void initializeMotorConfigs() {
        motor_configs[FingerType::THUMB_BASE] = MotorConfig(30, 0, 50, 40, 2);
        motor_configs[FingerType::THUMB_FLEX] = MotorConfig(30, 0, 50, 40, 2);
        motor_configs[FingerType::INDEX] = MotorConfig(30, 0, 50, 40, 2);
        motor_configs[FingerType::MIDDLE] = MotorConfig(30, 0, 50, 40, 2);
        motor_configs[FingerType::RING] = MotorConfig(30, 0, 50, 40, 2);
        motor_configs[FingerType::PINKY] = MotorConfig(30, 0, 50, 40, 2);
    }

    // 配置同步运动参数
    void configureSyncMotion() {
        std::map<FingerType, double> speed_ratios = {
            {FingerType::THUMB_FLEX, 0.8},   // 大拇指稍慢
            {FingerType::INDEX, 1.0},        // 食指
            {FingerType::MIDDLE, 1.0},       // 中指
            {FingerType::RING, 1.0},         // 无名指
            {FingerType::PINKY, 1.0}         // 小指
        };
        sync_controller->configureSpeedRatios(speed_ratios);
    }

    // 更新大拇指旋转状态
    void updateThumbRotating() {
        const auto& thumb_config = motor_configs[FingerType::THUMB_BASE];
        int current_position = get_motor_position(fingerTypeToString(FingerType::THUMB_BASE));

        // 检查是否到达目标位置
        if (current_position >= (thumb_config.max_position - thumb_config.position_tolerance)) {
            printf("[INFO] 大拇指旋转完成，开始抓取\n");
            startGrasping();
        }
    }

    // 开始抓取动作
    void startGrasping() {
        printf("[INFO] 开始同步抓取动作\n");
        state = HandState::GRASPING;

        // 设置活动手指列表
        active_fingers = {
            FingerType::THUMB_FLEX, FingerType::INDEX,
            FingerType::MIDDLE, FingerType::RING, FingerType::PINKY
        };

        // 计算同步速度
        auto speeds = sync_controller->calculateSynchronizedSpeeds(active_fingers, 50);

        // 启动所有抓取电机
        for (const auto& finger : active_fingers) {
            const auto& config = motor_configs[finger];
            int speed = speeds.count(finger) ? speeds[finger] : config.grasp_speed;
            control_motor(fingerTypeToString(finger), config.max_position, speed);
            printf("[DEBUG] 启动 %s - 目标位置: %d, 速度: %d\n",
                   fingerTypeToString(finger).c_str(), config.max_position, speed);
        }
    }

    // 更新抓取状态
    void updateGrasping(double current_time) {
        bool grasp_confirmed = false;

        // 检查传感器状态（传感器索引对应手指索引）
        std::map<int, FingerType> finger_sensor_map = {
            {0, FingerType::THUMB_FLEX},
            {1, FingerType::INDEX},
            {2, FingerType::MIDDLE},
            {3, FingerType::RING},
            {4, FingerType::PINKY}
        };

        for (const auto& pair : finger_sensor_map) {
            int sensor_idx = pair.first;
            FingerType finger_type = pair.second;

            // 检查手指是否在活动列表中且未停止
            if (std::find(active_fingers.begin(), active_fingers.end(), finger_type) == active_fingers.end()) {
                continue;
            }
            if (std::find(stopped_fingers.begin(), stopped_fingers.end(), finger_type) != stopped_fingers.end()) {
                continue;
            }

            try {
                double current_voltage = read_sensor(sensor_idx);
                auto& processor = sensor_processors[sensor_idx];

                if (processor->checkTrigger(current_voltage, current_time)) {
                    double voltage_delta = processor->getVoltageDelta();
                    printf("[INFO] 传感器 %d (%s) 确认抓取，ΔV: %.3fV\n",
                           sensor_idx, fingerTypeToString(finger_type).c_str(), voltage_delta);
                    stop_motor(fingerTypeToString(finger_type));
                    stopped_fingers.push_back(finger_type);
                    grasp_confirmed = true;
                }
            } catch (const std::exception& e) {
                printf("[ERROR] 传感器 %d 处理错误: %s\n", sensor_idx, e.what());
            }
        }

        // 检查限位情况
        checkLimitPositions();

        // 判断抓取完成
        if (grasp_confirmed) {
            state = HandState::GRASPED;
            stopAllMotors();
            printf("[INFO] 抓取成功完成\n");
            is_running = false;
        } else if (stopped_fingers.size() >= active_fingers.size()) {
            state = HandState::COMPLETED;
            printf("[INFO] 手指到达限位，抓取完成\n");
            is_running = false;
        }
    }

    // 检查限位位置
    void checkLimitPositions() {
        for (const auto& finger : active_fingers) {
            if (std::find(stopped_fingers.begin(), stopped_fingers.end(), finger) != stopped_fingers.end()) {
                continue;
            }

            const auto& config = motor_configs[finger];
            int current_position = get_motor_position(fingerTypeToString(finger));

            // 检查是否到达限位
            if (std::abs(current_position - config.max_position) <= config.position_tolerance) {
                printf("[INFO] %s 到达限位位置\n", fingerTypeToString(finger).c_str());
                stop_motor(fingerTypeToString(finger));
                stopped_fingers.push_back(finger);
            }
        }
    }

    // 停止所有电机
    void stopAllMotors() {
        std::vector<FingerType> all_fingers = {
            FingerType::THUMB_BASE, FingerType::THUMB_FLEX, FingerType::INDEX,
            FingerType::MIDDLE, FingerType::RING, FingerType::PINKY
        };
        for (const auto& finger : all_fingers) {
            stop_motor(fingerTypeToString(finger));
        }
        printf("[DEBUG] 所有电机已停止\n");
    }

public:
    RoboticHandController(
        std::function<void(const std::string&, int, int)> motor_control_callback,
        std::function<double(int)> sensor_read_callback,
        std::function<void(const std::string&)> stop_motor_callback,
        std::function<int(const std::string&)> get_motor_position_callback)
        : control_motor(motor_control_callback),
          read_sensor(sensor_read_callback),
          stop_motor(stop_motor_callback),
          get_motor_position(get_motor_position_callback),
          sensor_config(),
          state(HandState::INIT),
          is_running(false) {

        // 初始化配置
        initializeMotorConfigs();

        // 创建传感器处理器（5个传感器）
        for (int i = 0; i < 5; ++i) {
            sensor_processors.push_back(std::make_unique<SensorProcessor>(sensor_config));
        }

        // 创建同步运动控制器
        sync_controller = std::make_unique<SynchronizedMotionController>();
        configureSyncMotion();

        printf("[INFO] 机械手控制器初始化完成\n");
    }

    // 初始化系统并校准传感器
    bool initialize() {
        try {
            printf("[INFO] 开始初始化机械手控制器...\n");

            // 校准传感器基准值
            printf("[INFO] 校准传感器基准值...\n");
            for (size_t i = 0; i < sensor_processors.size(); ++i) {
                // 读取当前电压作为基准值
                double base_voltage = read_sensor(static_cast<int>(i));
                sensor_processors[i]->setBaseValue(base_voltage);
                printf("[INFO] 传感器 %zu 基准值: %.3fV\n", i, base_voltage);
            }

            state = HandState::READY;
            printf("[INFO] 机械手控制器初始化完成\n");
            return true;

        } catch (const std::exception& e) {
            printf("[ERROR] 初始化失败: %s\n", e.what());
            state = HandState::ERROR;
            return false;
        }
    }

    // 启动抓取序列
    bool startGraspSequence() {
        if (state != HandState::READY) {
            printf("[WARNING] 无法启动抓取序列，当前状态: %s\n", handStateToString(state).c_str());
            return false;
        }

        printf("[INFO] 开始抓取序列\n");
        is_running = true;
        state = HandState::THUMB_ROTATING;
        stopped_fingers.clear();

        // 重置传感器状态
        for (auto& processor : sensor_processors) {
            processor->reset();
        }

        // 启动大拇指旋转
        const auto& thumb_config = motor_configs[FingerType::THUMB_BASE];
        control_motor(
            fingerTypeToString(FingerType::THUMB_BASE),
            thumb_config.max_position,
            thumb_config.rotate_speed
        );

        return true;
    }

    // 停止抓取序列
    void stopGraspSequence() {
        printf("[INFO] 停止抓取序列\n");
        is_running = false;
        stopAllMotors();
        state = HandState::READY;
        active_fingers.clear();
        stopped_fingers.clear();
    }

    // 主更新函数
    void update(double current_time) {
        if (!is_running) {
            return;
        }

        try {
            // 状态机处理
            if (state == HandState::THUMB_ROTATING) {
                updateThumbRotating();
            } else if (state == HandState::GRASPING) {
                updateGrasping(current_time);
            }
        } catch (const std::exception& e) {
            printf("[ERROR] 更新错误: %s\n", e.what());
            state = HandState::ERROR;
            stopAllMotors();
        }
    }

    // 获取状态信息
    void printStatus() const {
        printf("=== 机械手状态 ===\n");
        printf("状态: %s\n", handStateToString(state).c_str());
        printf("运行中: %s\n", is_running ? "是" : "否");
        printf("活跃手指数: %zu\n", active_fingers.size());
        printf("已停止手指数: %zu\n", stopped_fingers.size());

        printf("传感器状态:\n");
        for (size_t i = 0; i < sensor_processors.size(); ++i) {
            const auto& processor = sensor_processors[i];
            printf("  传感器%zu: 基准=%.3fV, 当前=%.3fV, 变化=%.3fV\n",
                   i, processor->getBaseValue(), processor->getLastVoltage(),
                   processor->getVoltageDelta());
        }

        printf("电机位置:\n");
        std::vector<FingerType> all_fingers = {
            FingerType::THUMB_BASE, FingerType::THUMB_FLEX, FingerType::INDEX,
            FingerType::MIDDLE, FingerType::RING, FingerType::PINKY
        };
        for (const auto& finger : all_fingers) {
            try {
                int position = get_motor_position(fingerTypeToString(finger));
                printf("  %s: %d\n", fingerTypeToString(finger).c_str(), position);
            } catch (...) {
                printf("  %s: 读取失败\n", fingerTypeToString(finger).c_str());
            }
        }
    }

    // 重置控制器状态
    void reset() {
        stopGraspSequence();
        for (auto& processor : sensor_processors) {
            processor->reset();
        }
        state = HandState::READY;
        printf("[INFO] 控制器已重置\n");
    }

    // 更新传感器配置
    void updateSensorConfig(double voltage_threshold = -1.0, double debounce_time = -1.0) {
        if (voltage_threshold >= 0.0) {
            sensor_config.voltage_threshold = voltage_threshold;
            for (auto& processor : sensor_processors) {
                // 注意：需要在SensorProcessor中添加updateConfig方法
                // processor->updateConfig(sensor_config);
            }
            printf("[INFO] 更新电压阈值为: %.3fV\n", voltage_threshold);
        }

        if (debounce_time >= 0.0) {
            sensor_config.debounce_time = debounce_time;
            for (auto& processor : sensor_processors) {
                // 注意：需要在SensorProcessor中添加updateConfig方法
                // processor->updateConfig(sensor_config);
            }
            printf("[INFO] 更新去抖时间为: %.3fs\n", debounce_time);
        }
    }

    // Getters
    HandState getState() const { return state; }
    bool getIsRunning() const { return is_running; }
};

#endif // ROBOTIC_HAND_CONTROLLER_H