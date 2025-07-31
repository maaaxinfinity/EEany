#include <iostream>
#include <cmath>
#include <vector>
#include <string>
#include <thread>
#include <mutex>
#include <optional>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "haitai_motor.h"
#include <iomanip>
#include <chrono>

class Filter
{
public:
    Filter()
    {
        last_value_ = 0.0;
    }

    double filter(double value, double alpha)
    {
        double filtered_value = alpha * value + (1.0 - alpha) * last_value_;
        last_value_ = filtered_value;
        return filtered_value;
    }

private:
    double last_value_;
};


class MotorController : public rclcpp::Node
{
public:
    MotorController()
    : Node("motor_controller")
    {
        this->declare_parameter<std::string>("motor_port", "/dev/ttyUSB0");
        this->declare_parameter<double>("Yaw_PID_Kp", 100.0);
        // this->declare_parameter<double>("Yaw_PID_Ki", 0.1);
        // this->declare_parameter<double>("Yaw_PID_Kd", 0.05);
        this->declare_parameter<double>("Pitch_PID_Kp", 100.0);
        // this->declare_parameter<double>("Pitch_PID_Ki", 0.1);
        // this->declare_parameter<double>("Pitch_PID_Kd", 0.05);

        this->declare_parameter<double>("alpha_yaw", 0.5);
        this->declare_parameter<double>("alpha_pitch", 0.5);

        // --- Get all parameters ---
        yaw_alpha_ = this->get_parameter("alpha_yaw").as_double();
        pitch_alpha_ = this->get_parameter("alpha_pitch").as_double();
        motor_port_ = this->get_parameter("motor_port").as_string();
        yaw_kp = this->get_parameter("Yaw_PID_Kp").as_double();
        pitch_kp = this->get_parameter("Pitch_PID_Kp").as_double();
        // double yaw_ki = this->get_parameter("Yaw_PID_Ki").as_double();
        // double yaw_kd = this->get_parameter("Yaw_PID_Kd").as_double();
        // double pitch_ki = this->get_parameter("Pitch_PID_Ki").as_double();
        // double pitch_kd = this->get_parameter("Pitch_PID_Kd").as_double();


        RCLCPP_INFO(this->get_logger(), "motor_port: %s", motor_port_.c_str());
        RCLCPP_INFO(this->get_logger(), "Yaw PID parameters: Kp=%.2f", yaw_kp);
        RCLCPP_INFO(this->get_logger(), "Pitch PID parameters: Kp=%.2f", pitch_kp);
        RCLCPP_INFO(this->get_logger(), "Yaw filter alpha: %.2f", yaw_alpha_);
        RCLCPP_INFO(this->get_logger(), "Pitch filter alpha: %.2f", pitch_alpha_);
        // RCLCPP_INFO(this->get_logger(), "Yaw PID parameters: Kp=%.2f, Ki=%.2f, Kd=%.2f", yaw_kp, yaw_ki, yaw_kd);
        // RCLCPP_INFO(this->get_logger(), "Pitch PID parameters: Kp=%.2f, Ki=%.2f, Kd=%.2f", pitch_kp, pitch_ki, pitch_kd);



        cmd_vel_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, std::bind(&MotorController::cmd_vel_callback, this, std::placeholders::_1));

            
        // 启动主控制任务线程
        std::thread t(&MotorController::task, this);
        t.detach();
    }

    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cmd_vel_ = *msg;
        }
    }

private:

    void task()
    {

        Filter yaw_filter_ = Filter();
        Filter pitch_filter_ = Filter();

        RCLCPP_INFO(this->get_logger(), "Control task started.");
        HaitaiMotor motor_pitch(motor_port_, 115200, 0x01, 1.0);
        HaitaiMotor motor_yaw(motor_port_, 115200, 0x02, 1.0);
        
        RCLCPP_INFO(this->get_logger(), "Motors returning to origin...");

        // 等待电机回零完成，具体时间根据你的电机情况调整
        motor_pitch.returnToOriginShortest();
        motor_yaw.returnToOriginShortest();
        std::this_thread::sleep_for(std::chrono::seconds(5));
        RCLCPP_INFO(this->get_logger(), "Motors homed.");

        // 标定完成后，将电机设置到绝对零位，与IMU的零位姿态对齐
        auto pitch_motor_data = motor_pitch.absolutePositionControl(0);
        auto yaw_motor_data = motor_yaw.absolutePositionControl(0);
        RCLCPP_INFO(this->get_logger(), "System calibrated. Entering control loop.");
        

        double roll = 0.0, pitch = 0.0, yaw = 0.0;
        // ------------------ 主控制循环 ------------------
        while (rclcpp::ok()) 
        {
            // 读取时间 保持 100Hz
            geometry_msgs::msg::Twist cmd_vel;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                // 判断是否有新的控制指令
                if(cmd_vel_.has_value())
                {
                    cmd_vel = cmd_vel_.value();
                    cmd_vel_.reset();
                }
            }

            

            pitch = pitch_filter_.filter(cmd_vel.linear.y*yaw_kp, pitch_alpha_);
            yaw = yaw_filter_.filter(cmd_vel.angular.z*yaw_kp, yaw_alpha_);
            

            // 输出调试信息
            std::cout << std::fixed << std::setprecision(2)
                      << "Delta RPY (deg): Roll=" << roll * 180.0/M_PI
                      << ", Pitch=" << pitch * 180.0/M_PI
                      << ", Yaw=" << yaw * 180.0/M_PI
                      << std::endl;
            // 控制电机
            motor_pitch.speedClosedLoop(pitch);
            motor_yaw.speedClosedLoop(yaw);
        }
    }

private:
    // 线程安全机制
    double yaw_alpha_ = 0.5;
    double pitch_alpha_ = 0.8;
    double yaw_kp = 100.0;
    double pitch_kp = 100.0;


    std::mutex mutex_;
    std::string motor_port_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
    std::optional<geometry_msgs::msg::Twist> cmd_vel_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorController>());
    rclcpp::shutdown();
    return 0;
}














// #include <iostream>
// #include <cmath>
// #include <vector>
// #include <string>
// #include <thread>
// #include <mutex>
// #include <optional>
// #include "rclcpp/rclcpp.hpp"
// #include "geometry_msgs/msg/twist.hpp"
// #include "haitai_motor.h"
// #include <iomanip>
// #include <chrono>

// class Filter
// {
// public:
//     Filter()
//     {
//         last_value_ = 0.0;
//     }

//     double filter(double value, double alpha)
//     {
//         double filtered_value = alpha * value + (1.0 - alpha) * last_value_;
//         last_value_ = filtered_value;
//         return filtered_value;
//     }

// private:
//     double last_value_;
// };


// class MotorController : public rclcpp::Node
// {
// public:
//     MotorController()
//     : Node("motor_controller")
//     {
//         this->declare_parameter<std::string>("motor_port", "/dev/ttyUSB0");
//         this->declare_parameter<double>("Yaw_PID_Kp", 100.0);
//         this->declare_parameter<double>("Pitch_PID_Kp", 100.0);
//         this->declare_parameter<double>("alpha_yaw", 0.5);
//         this->declare_parameter<double>("alpha_pitch", 0.5);

//         // --- Get all parameters ---
//         yaw_alpha_ = this->get_parameter("alpha_yaw").as_double();
//         pitch_alpha_ = this->get_parameter("alpha_pitch").as_double();
//         motor_port_ = this->get_parameter("motor_port").as_string();
//         yaw_kp = this->get_parameter("Yaw_PID_Kp").as_double();
//         pitch_kp = this->get_parameter("Pitch_PID_Kp").as_double();

//         RCLCPP_INFO(this->get_logger(), "motor_port: %s", motor_port_.c_str());

//         cmd_vel_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
//             "cmd_vel", 10, std::bind(&MotorController::cmd_vel_callback, this, std::placeholders::_1));

//         // 启动主控制任务线程
//         std::thread t(&MotorController::task, this);
//         t.detach();
//     }

//     void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
//     {
//         // 读取控制指令
//         {
//             std::lock_guard<std::mutex> lock(mutex_);
//             // FIX 1: Use assignment (=) instead of .value() to set the optional's value.
//             cmd_vel_ = *msg;
//         }
//     }

// private:
//     void task()
//     {
//         Filter yaw_filter_ = Filter();
//         Filter pitch_filter_ = Filter();

//         RCLCPP_INFO(this->get_logger(), "Control task started.");
//         HaitaiMotor motor_pitch(motor_port_, 115200, 0x01, 1.0);
//         HaitaiMotor motor_yaw(motor_port_, 115200, 0x02, 1.0);
        
//         RCLCPP_INFO(this->get_logger(), "Motors returning to origin...");

//         // 等待电机回零完成，具体时间根据你的电机情况调整
//         motor_pitch.returnToOriginShortest();
//         motor_yaw.returnToOriginShortest();
//         std::this_thread::sleep_for(std::chrono::seconds(5));
//         RCLCPP_INFO(this->get_logger(), "Motors homed.");

//         // 标定完成后，将电机设置到绝对零位，与IMU的零位姿态对齐
//         motor_pitch.absolutePositionControl(0);
//         motor_yaw.absolutePositionControl(0);
//         RCLCPP_INFO(this->get_logger(), "System calibrated. Entering control loop.");
        
//         double roll = 0.0, pitch = 0.0, yaw = 0.0;

//         // FIX 2: Declare the command variable outside the loop to persist its value.
//         geometry_msgs::msg::Twist last_cmd_vel;

//         // ------------------ 主控制循环 ------------------
//         while (rclcpp::ok()) 
//         {
//             // 读取时间 保持 100Hz
//             auto start_time = std::chrono::steady_clock::now();

//             {
//                 std::unique_lock<std::mutex> lock(mutex_);
//                 // Check for a new command
//                 if(cmd_vel_.has_value())
//                 {
//                     // If one exists, update our persistent command variable
//                     last_cmd_vel = cmd_vel_.value();
//                     cmd_vel_.reset(); // Clear the optional so we know we've processed it
//                 }
//             }

//             // Always use the last received command for control calculations
//             pitch = pitch_filter_.filter(last_cmd_vel.linear.y * pitch_kp, pitch_alpha_);
//             yaw = yaw_filter_.filter(last_cmd_vel.angular.z * yaw_kp, yaw_alpha_);
            
//             // 输出调试信息
//             std::cout << std::fixed << std::setprecision(2)
//                       << "Delta RPY (deg): Roll=" << roll * 180.0/M_PI
//                       << ", Pitch=" << pitch * 180.0/M_PI
//                       << ", Yaw=" << yaw * 180.0/M_PI
//                       << std::endl;
//             // 控制电机
//             motor_pitch.speedClosedLoop(pitch);
//             motor_yaw.speedClosedLoop(yaw);
//             auto end_time = std::chrono::steady_clock::now();
//             auto elapsed_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
//             if(elapsed_time < 10)
//             {
//                 std::this_thread::sleep_for(std::chrono::milliseconds(10 - elapsed_time));
//             }
//         }
//     }

// private:
//     // 线程安全机制
//     double yaw_alpha_ = 0.5;
//     double pitch_alpha_ = 0.5;
//     double yaw_kp = 100.0;
//     double pitch_kp = 100.0;

//     std::mutex mutex_;
//     std::string motor_port_;
//     rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
//     std::optional<geometry_msgs::msg::Twist> cmd_vel_;
// };

// int main(int argc, char * argv[])
// {
//     rclcpp::init(argc, argv);
//     rclcpp::spin(std::make_shared<MotorController>());
//     rclcpp::shutdown();
//     return 0;
// }
