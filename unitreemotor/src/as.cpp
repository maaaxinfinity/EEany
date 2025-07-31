#include <unistd.h>
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>  // 用于 sin 函数
#include <vector>

using namespace std::chrono_literals;

float PD_out(MotorData data, float kp, float kd, float target)
{
    float t = kp * (target * queryGearRatio(data.motorType) - data.q) + kd * (0 - data.dq);
    if (t > 2) t = 2;
    if (t < -2) t = -2;
    return t;
}

int main() {
    SerialPort serial("/dev/ttyUSB0");
    MotorCmd cmd;
    MotorData data;
    serial.sendRecv(&cmd, &data);

    // 设定正弦运动参数（可以根据实际情况进行调整）
    const float amplitude = 1.0f;   // 幅值
    const float frequency = 0.5f;   // 频率（Hz）

    // 记录程序启动时间用于计算正弦函数的时间参数 t
    auto start_time = std::chrono::steady_clock::now();

    float KP = 0.3;  // 比例增益
    float KD = 0.03; // 微分增益

    // 定义循环周期为2毫秒
    const auto loop_period = 2ms;

    while (true)
    {
        // 记录当前循环的开始时间
        auto loop_start_time = std::chrono::steady_clock::now();

        // 初始化电机配置
        cmd.motorType = MotorType::GO_M8010_6;
        data.motorType = MotorType::GO_M8010_6;
        cmd.mode = queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC);
        cmd.id = 0;

        // 计算当前时间距离程序启动的时间
        auto current_time = std::chrono::steady_clock::now();
        float elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count() / 1000.0f;

        // 计算目标角度（或位置），这里假设单位是弧度
        float target_angle = amplitude * std::sin(2 * M_PI * frequency * elapsed_time);

        // 使用 PD 控制器计算输出
        cmd.tau = PD_out(data, KP, KD, target_angle) ;

        // 发送命令并接收电机反馈
        serial.sendRecv(&cmd, &data);

        // 打印电机数据和目标角度
        std::cout << "Elapsed Time: " << elapsed_time << " seconds" << std::endl;
        std::cout << "Target Angle: " << target_angle << " radians" << std::endl;
        std::cout << "motor.q: " << data.q << std::endl;
        std::cout << "motor.temp: " << data.temp << std::endl;
        std::cout << "motor.W: " << data.dq << std::endl;
        std::cout << "motor.merror: " << data.merror << std::endl;

        // 计算当前循环的结束时间
        auto loop_end_time = std::chrono::steady_clock::now();

        // 计算当前循环的执行时间
        auto loop_duration = std::chrono::duration_cast<std::chrono::milliseconds>(loop_end_time - loop_start_time);

        // 计算需要延时的时间
        auto sleep_duration = loop_period - loop_duration;

        // 如果计算的延时时间大于0，则休眠
        if (sleep_duration > 0ms) {
            std::this_thread::sleep_for(sleep_duration);
        } else {
            std::cerr << "Loop exceeded the desired period of " << loop_period.count() << " ms by " << -sleep_duration.count() << " ms" << std::endl;
        }
    }

    return 0;
}
