#include <iostream>
#include <cmath>
#include <vector>
#include <string>
#include <thread>
#include <mutex>
#include <condition_variable> // 条件变量头文件
#include <optional>
#include <deque> // 使用双端队列作为缓冲区
#include <numeric> // for std::accumulate
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "haitai_motor.h"
#include <iomanip>
#include <chrono>

// 定义一个简单的四元数结构体，方便计算
struct Quaternion {
    double w, x, y, z;
};

class PID
{
    public:
        /**
         * @brief 构造函数
         * @param kp 比例系数
         * @param ki 积分系数
         * @param kd 微分系数
         */
        PID(double kp, double ki, double kd) 
            : kp_(kp), ki_(ki), kd_(kd),
            last_error_(0.0),
            prev_error_(0.0)
        {
            // 构造函数中可以添加日志或初始化信息
            std::cout << "Incremental PID Controller created with Kp=" << kp_ 
                    << ", Ki=" << ki_ << ", Kd=" << kd_ << std::endl;
        }

        /**
         * @brief 计算增量式PID的控制增量
         * @param target 目标值
         * @param actual 实际测量值
         * @return double 控制量的增量 (Δu)
         */
        double update(double target, double actual)
        {
            // 1. 计算当前误差
            double error = target - actual;

            // 2. 计算增量式PID的三个部分
            // 比例项增量: Kp * (e(k) - e(k-1))
            double p_term_delta = kp_ * (error - last_error_);
            
            // 积分项增量: Ki * e(k)
            double i_term_delta = ki_ * error;
            
            // 微分项增量: Kd * (e(k) - 2*e(k-1) + e(k-2))
            double d_term_delta = kd_ * (error - 2 * last_error_ + prev_error_);
            
            // 3. 计算总的控制增量
            double output_delta = p_term_delta + i_term_delta + d_term_delta;

            // 4. 更新历史误差值，为下一次计算做准备
            // 上上次误差 = 上次误差
            prev_error_ = last_error_;
            // 上次误差 = 当前误差
            last_error_ = error;

            // 5. 返回计算出的控制增量
            return output_delta;
        }

        /**
         * @brief 重置PID控制器的内部状态
         *        当目标值发生突变或系统重新启动时调用，可以避免旧的历史误差影响新的控制过程。
         */
        void reset()
        {
            last_error_ = 0.0;
            prev_error_ = 0.0;
            std::cout << "PID controller has been reset." << std::endl;
        }

    private:
        // PID参数
        double kp_;
        double ki_;
        double kd_;

        // 误差历史
        double last_error_; // 上一次的误差 e(k-1)
        double prev_error_; // 上上次的误差 e(k-2)
};


class MotorController : public rclcpp::Node
{
public:
    MotorController()
    : Node("motor_controller")
    {
        this->declare_parameter("motor_port", "/dev/ttyUSB0");
        motor_port_ = this->get_parameter("motor_port").as_string();

        subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "imu", 10, std::bind(&MotorController::imu_callback, this, std::placeholders::_1));

        // 启动主控制任务线程
        std::thread t(&MotorController::task, this);
        t.detach();
    }

    // [改进] 使用条件变量和队列，实现高效的生产者-消费者模式
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            imu_data_queue_.push_back(msg);
        }
        cv_.notify_one(); // 唤醒正在等待数据的task线程
    }

private:
    // [新] 智能标定函数
    bool calibrateInitialOrientation()
    {
        const int STABILITY_WINDOW = 20;    // 需要连续多少个样本稳定
        const double GYRO_STABILITY_THRESHOLD = 0.01; // 角速度范数的稳定阈值 (rad/s), 需要根据你的IMU调整
        const int CALIBRATION_SAMPLES = 50; // 稳定后采集的样本数

        std::cout << "Waiting for IMU to stabilize..." << std::endl;

        std::deque<sensor_msgs::msg::Imu::SharedPtr> stability_check_vec;
        int stable_count = 0;

        // 1. 等待IMU稳定
        while (rclcpp::ok()) {
            sensor_msgs::msg::Imu::SharedPtr imu_data;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return !imu_data_queue_.empty(); });
                imu_data = imu_data_queue_.front();
                imu_data_queue_.pop_front();
            }

            // 计算角速度的范数（长度）
            double gyro_norm = std::sqrt(
                std::pow(imu_data->angular_velocity.x, 2) +
                std::pow(imu_data->angular_velocity.y, 2) +
                std::pow(imu_data->angular_velocity.z, 2)
            );

            if (gyro_norm < GYRO_STABILITY_THRESHOLD) {
                stable_count++;
            } else {
                stable_count = 0; // 如果任何一个样本不稳定，计数器重置
                std::cout << "IMU moving, resetting stability count. (Gyro Norm: " << gyro_norm << ")" << std::endl;
            }

            if (stable_count >= STABILITY_WINDOW) {
                std::cout << "IMU has stabilized. Starting calibration." << std::endl;
                break; // IMU已稳定，跳出等待循环
            }
        }

        // 2. 采集用于标定的数据
        std::vector<sensor_msgs::msg::Imu::SharedPtr> calibration_vec;
        calibration_vec.reserve(CALIBRATION_SAMPLES);
        while (calibration_vec.size() < CALIBRATION_SAMPLES && rclcpp::ok()) {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this] { return !imu_data_queue_.empty(); });
            while (!imu_data_queue_.empty() && calibration_vec.size() < CALIBRATION_SAMPLES) {
                calibration_vec.push_back(imu_data_queue_.front());
                imu_data_queue_.pop_front();
            }
        }

        std::cout << "Collected " << calibration_vec.size() << " samples for calibration." << std::endl;
        
        // 3. [正确方法] 计算平均四元数
        if (calibration_vec.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to collect any data for calibration.");
            return false;
        }

        // 以第一个四元数为基准
        const auto& first_quat_msg = calibration_vec[0]->orientation;
        double avg_qw = 0.0, avg_qx = 0.0, avg_qy = 0.0, avg_qz = 0.0;

        for (const auto& data : calibration_vec) {
            const auto& q = data->orientation;
            // 点乘检查，确保所有四元数在同一半球，避免求和抵消
            double dot = first_quat_msg.w * q.w + first_quat_msg.x * q.x + first_quat_msg.y * q.y + first_quat_msg.z * q.z;
            if (dot < 0.0) {
                avg_qw -= q.w; avg_qx -= q.x; avg_qy -= q.y; avg_qz -= q.z;
            } else {
                avg_qw += q.w; avg_qx += q.x; avg_qy += q.y; avg_qz += q.z;
            }
        }
        
        double norm = std::sqrt(avg_qw*avg_qw + avg_qx*avg_qx + avg_qy*avg_qy + avg_qz*avg_qz);
        initial_bias_quat_.w = avg_qw / norm;
        initial_bias_quat_.x = avg_qx / norm;
        initial_bias_quat_.y = avg_qy / norm;
        initial_bias_quat_.z = avg_qz / norm;

        // 将平均四元数转换为欧拉角作为参考（可选，主要用于显示）
        double roll_bias_rad, pitch_bias_rad, yaw_bias_rad;
        quaternionToRPY(initial_bias_quat_, roll_bias_rad, pitch_bias_rad, yaw_bias_rad);
        
        RCLCPP_INFO(this->get_logger(), "Calibration complete!");
        RCLCPP_INFO(this->get_logger(), "Bias (degrees) -> Roll: %.2f, Pitch: %.2f, Yaw: %.2f",
            roll_bias_rad * 180.0 / M_PI, pitch_bias_rad * 180.0 / M_PI, yaw_bias_rad * 180.0 / M_PI);

        return true;
    }

    void task()
    {
        RCLCPP_INFO(this->get_logger(), "Control task started.");
        
        HaitaiMotor motor_pitch(motor_port_, 115200, 0x01, 1.0);
        HaitaiMotor motor_yaw(motor_port_, 115200, 0x02, 1.0);
        
        RCLCPP_INFO(this->get_logger(), "Motors returning to origin...");
        motor_pitch.returnToOriginShortest();
        motor_yaw.returnToOriginShortest();
        // 等待电机回零完成，具体时间根据你的电机情况调整
        std::this_thread::sleep_for(std::chrono::seconds(5));
        RCLCPP_INFO(this->get_logger(), "Motors homed.");

        // ------------------ 标定阶段 ------------------
        if (!calibrateInitialOrientation()) {
            RCLCPP_FATAL(this->get_logger(), "IMU calibration failed. Shutting down.");
            return;
        }
        
        // 标定完成后，将电机设置到绝对零位，与IMU的零位姿态对齐
        auto pitch_motor_data = motor_pitch.absolutePositionControl(0);
        auto yaw_motor_data = motor_yaw.absolutePositionControl(0);
        
        RCLCPP_INFO(this->get_logger(), "System calibrated. Entering control loop.");
        
        // ------------------ 主控制循环 ------------------
        while (rclcpp::ok()) 
        {
            sensor_msgs::msg::Imu::SharedPtr current_imu_data;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                // 高效等待新数据
                if (cv_.wait_for(lock, std::chrono::milliseconds(100), [this] { return !imu_data_queue_.empty(); })) {
                    current_imu_data = imu_data_queue_.front();
                    // 清空旧数据，只处理最新的
                    while(imu_data_queue_.size() > 1) imu_data_queue_.pop_front();
                    imu_data_queue_.pop_front();
                } else {
                    RCLCPP_WARN(this->get_logger(), "No IMU data received in 100ms.");
                    continue; // 超时，继续下一次循环
                }
            }

            // 获取当前姿态的四元数
            Quaternion current_quat = {
                current_imu_data->orientation.w,
                current_imu_data->orientation.x,
                current_imu_data->orientation.y,
                current_imu_data->orientation.z
            };

            // 计算从初始姿态到当前姿态的旋转 (delta_q = q_current * conjugate(q_bias))
            Quaternion delta_quat = multiplyQuaternions(current_quat, conjugate(initial_bias_quat_));

            // 将这个“变化量”四元数转换为欧拉角
            double roll, pitch, yaw; // 默认单位：弧度
            quaternionToRPY(delta_quat, roll, pitch, yaw);

            // 控制电机以抵消这个姿态变化
            // 注意：电机控制的目标值单位是度数，所以需要转换
            // `absolutePositionControl` 的目标值是角度，这里是弧度，需要转换
            double pitch_= pitch * 180.0 / M_PI;
            double yaw_= -yaw * 180.0 / M_PI; // 你的yaw控制逻辑，这里暂时为0
            
            // 输出调试信息
            std::cout << std::fixed << std::setprecision(2)
                      << "Delta RPY (deg): Roll=" << roll * 180.0/M_PI
                      << ", Pitch=" << pitch * 180.0/M_PI
                      << ", Yaw=" << yaw * 180.0/M_PI
                      << std::endl;
            
            pitch_pid_.update(0, pitch_);

            // 控制电机
            motor_pitch.speedClosedLoop(pitch_pid_.update(0, pitch_));
            motor_yaw.speedClosedLoop(yaw_pid_.update(0, yaw_));

            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    // 将四元数转换为欧拉角 (RPY)，输出弧度
    void quaternionToRPY(const Quaternion& q, double& roll, double& pitch, double& yaw) 
    {
        // roll (x-axis rotation)
        double sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
        double cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
        roll = std::atan2(sinr_cosp, cosr_cosp);

        // pitch (y-axis rotation)
        double sinp = 2 * (q.w * q.y - q.z * q.x);
        if (std::abs(sinp) >= 1)
            pitch = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
        else
            pitch = std::asin(sinp);

        // yaw (z-axis rotation)
        double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
        yaw = std::atan2(siny_cosp, cosy_cosp);
    }
    
    // 四元数共轭
    Quaternion conjugate(const Quaternion& q) {
        return {q.w, -q.x, -q.y, -q.z};
    }

    // 四元数乘法
    Quaternion multiplyQuaternions(const Quaternion& q1, const Quaternion& q2) {
        Quaternion q_out;
        q_out.w = q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z;
        q_out.x = q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y;
        q_out.y = q1.w * q2.y - q1.x * q2.z + q1.y * q2.w + q1.z * q2.x;
        q_out.z = q1.w * q2.z + q1.x * q2.y - q1.y * q2.x + q1.z * q2.w;
        return q_out;
    }


private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
    std::string motor_port_;
    
    // 线程安全机制
    std::mutex mutex_; 
    std::condition_variable cv_;
    std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_data_queue_;

    // 标定结果 - 存储平均四元数
    Quaternion initial_bias_quat_ = {1.0, 0.0, 0.0, 0.0};

    PID pitch_pid_ = {10, 0.5, 0.13};
    PID yaw_pid_ = {1.5, 0.5, 0.07};
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorController>());
    rclcpp::shutdown();
    return 0;
}
