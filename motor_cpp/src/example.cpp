#include <iostream>
#include <iomanip>
#include <cmath>
#include <chrono>
#include <thread>
#include <vector>
#include "haitai_motor.h"

// PD控制参数
constexpr float KP = 0.4;       // 位置比例增益
constexpr float KD = 0.04;      // 速度微分增益
constexpr int MAX_SPEED = 3000; // 最大速度限制 (0.1RPM)，相当于300RPM

// 内部速度闭环PID参数
constexpr float SPEED_KP = 0.8;     // 速度环比例增益
constexpr float SPEED_KI = 0.2;     // 速度环积分增益
constexpr float SPEED_FILTER = 0.8; // 速度环滤波系数（0-1）

// 正弦轨迹参数
constexpr float AMPLITUDE = 100.0;  // 振幅（度）
constexpr float FREQUENCY = 0.5;   // 频率（Hz）

// 控制参数
constexpr int CONTROL_FREQUENCY = 100;  // 控制频率（Hz）
constexpr float DURATION = 30.0;        // 运行持续时间（秒）
constexpr const char* PORT = "/dev/ttyUSB0";  // 串口设备

// PD控制函数
int pd_control(float target_position, float current_position, float current_speed) {
    // 计算位置误差
    float position_error = target_position - current_position;
    
    // PD控制算法 - 输出为期望速度
    float speed_command = KP * position_error - KD * current_speed;
    
    // 将速度命令转换为0.1RPM单位的整数
    int speed_command_int = static_cast<int>(speed_command * 10.0f);
    
    // 速度限幅
    if (speed_command_int > MAX_SPEED)
        speed_command_int = MAX_SPEED;
    else if (speed_command_int < -MAX_SPEED)
        speed_command_int = -MAX_SPEED;
    
    return speed_command_int;
}

// 生成正弦轨迹目标位置
float generate_sine_target(float elapsed_time) {
    return AMPLITUDE * std::sin(2.0f * M_PI * FREQUENCY * elapsed_time);
}

int main() {
    std::cout << "\n===== 海泰电机正弦轨迹PD控制器 (优化速度闭环PID) =====" << std::endl;
    std::cout << "控制参数: Kp=" << KP << ", Kd=" << KD 
              << ", 最大速度=" << MAX_SPEED/10.0 << "RPM" << std::endl;
    std::cout << "内部速度环参数: Speed_Kp=" << SPEED_KP 
              << ", Speed_Ki=" << SPEED_KI << ", Filter=" << SPEED_FILTER << std::endl;
    std::cout << "轨迹参数: 振幅=" << AMPLITUDE << "度, 频率=" << FREQUENCY << "Hz" << std::endl;
    std::cout << "控制频率: " << CONTROL_FREQUENCY << "Hz, 持续时间: " << DURATION << "秒" << std::endl;
    std::cout << "=====================================\n" << std::endl;
    
    try {
        // 初始化电机
        std::cout << "正在连接电机 (" << PORT << ")..." << std::endl;
        HaitaiMotor motor(PORT);
        
        // 读取电机信息
        auto info = motor.getDeviceInfo();
        std::cout << "连接成功 - 电机型号: " << info["model"] 
                  << ", 软件版本: " << info["sw_version"] << std::endl;
        
        // 读取电机状态
        auto status = motor.readMotorStatus();
        std::cout << "电机状态: 电压=" << status["voltage"] 
                  << "V, 温度=" << status["temperature"] << "℃" << std::endl;
        
        // 如果有故障，尝试清除
        if (status["fault_code"] != 0) {
            std::cout << "检测到故障码: 0x" << std::hex << static_cast<int>(status["fault_code"]) 
                      << std::dec << "，尝试清除..." << std::endl;
            motor.clearFaults();
        }
        
        // 读取当前系统参数
        auto original_params = motor.readSystemParams();
        std::cout << "\n当前系统参数:" << std::endl;
        std::cout << "位置环Kp: " << original_params["position_kp"] << std::endl;
        std::cout << "速度环Kp: " << original_params["speed_kp"] << std::endl;
        std::cout << "速度环Ki: " << original_params["speed_ki"] << std::endl;
        std::cout << "速度滤波系数: " << original_params["speed_filter"] << std::endl;
        
        // 设置优化后的PID参数
        std::cout << "\n配置优化的速度环PID参数..." << std::endl;
        auto new_params = original_params;
        
        // 更新参数
        new_params["speed_kp"] = SPEED_KP;
        new_params["speed_ki"] = SPEED_KI;
        new_params["speed_filter"] = SPEED_FILTER;
        
        try {
            motor.writeSystemParamsTemp(new_params);
            std::cout << "PID参数已更新（临时）" << std::endl;
        } catch (const std::exception& e) {
            std::cerr << "更新PID参数失败: " << e.what() << std::endl;
            std::cerr << "将继续使用原始参数" << std::endl;
        }
        
        // 将当前位置设置为零点
        std::cout << "\n正在设置当前位置为零点..." << std::endl;
        auto result = motor.setCurrentPositionAsOrigin();
        if (result["success"] > 0.5f) {
            std::cout << "零点设置成功！原始角度值: " << result["raw_angle"] << std::endl;
        } else {
            std::cout << "警告：零点设置失败，将使用当前位置作为参考" << std::endl;
        }
        
        // 等待一小段时间，确保设置生效
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
            
        // 读取设置零点后的位置
        auto encoder_data = motor.readEncoderData();
        std::cout << "零点设置后的角度：" << encoder_data["multi_turn_angle"] << "°" << std::endl;
        
        // 初始化控制循环参数
        auto start_time = std::chrono::steady_clock::now();
        std::chrono::milliseconds loop_period(1000 / CONTROL_FREQUENCY);
        
        // 用于保存数据的容器
        std::vector<float> time_data;
        std::vector<float> target_data;
        std::vector<float> position_data;
        std::vector<float> speed_cmd_data;
        std::vector<float> actual_speed_data;
        std::vector<float> error_data;
        
        std::cout << "\n开始控制循环，按Ctrl+C中断..." << std::endl;
        
        // 主控制循环
        while (true) {
            // 检查是否达到运行时间
            auto now = std::chrono::steady_clock::now();
            float elapsed_time = std::chrono::duration<float>(now - start_time).count();
            
            if (elapsed_time >= DURATION)
                break;
                
            // 记录循环开始时间
            auto loop_start_time = std::chrono::steady_clock::now();
            
            // 1. 计算目标位置
            float target_position = generate_sine_target(elapsed_time);
            
            // 2. 读取当前电机状态
            auto motor_data = motor.readSystemData();
            float current_position = motor_data["multi_turn_angle"];
            float current_speed = motor_data["speed"];
            
            // 3. 计算PD控制输出 - 速度命令
            int speed_command = pd_control(target_position, current_position, current_speed);
            
            // 4. 发送速度闭环控制命令到电机
            motor.speedClosedLoop(speed_command);
            
            // 5. 保存数据用于分析
            time_data.push_back(elapsed_time);
            target_data.push_back(target_position);
            position_data.push_back(current_position);
            speed_cmd_data.push_back(speed_command/10.0f);
            actual_speed_data.push_back(current_speed);
            error_data.push_back(target_position - current_position);
            
            // 6. 输出状态信息
            std::cout << "\r时间: " << std::fixed << std::setprecision(2) << elapsed_time << "s | "
                      << "目标: " << target_position << "° | "
                      << "当前: " << current_position << "° | "
                      << "误差: " << (target_position - current_position) << "° | "
                      << "速度命令: " << (speed_command/10.0f) << "RPM | "
                      << "实际速度: " << current_speed << "RPM" << std::flush;
            
            // 7. 控制循环频率
            auto loop_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - loop_start_time);
            
            auto sleep_duration = loop_period - loop_duration;
            
            if (sleep_duration.count() > 0) {
                std::this_thread::sleep_for(sleep_duration);
            } else {
                std::cout << "\n警告: 控制循环延迟 " << -sleep_duration.count() << "ms" << std::endl;
            }
        }
        
        std::cout << "\n\n控制完成，正在停止电机..." << std::endl;
        motor.speedClosedLoop(0);  // 发送速度为0的命令停止电机
        
        // 计算控制性能统计
        float mean_error = 0.0f;
        float max_error = 0.0f;
        
        for (float err : error_data) {
            mean_error += std::abs(err);
            if (std::abs(err) > max_error) {
                max_error = std::abs(err);
            }
        }
        
        mean_error /= error_data.size();
        
        std::cout << "\n控制性能统计:" << std::endl;
        std::cout << "平均绝对误差: " << mean_error << "°" << std::endl;
        std::cout << "最大绝对误差: " << max_error << "°" << std::endl;
        
        // 关闭电机
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        motor.shutdownMotor();
        motor.close();
        std::cout << "电机连接已关闭" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "\n\n发生错误: " << e.what() << std::endl;
        return 1;
    }
    
    return 0;
}
