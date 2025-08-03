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
//     Filter() : last_value_(0.0) {}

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
//     : Node("motor_controller"),
//       // ---- IMPROVEMENT 2: Initialize motor objects as member variables ----
//       // Use the member initializer list to construct the motors once.
//       // Note: We use this->get_parameter() here because we can't access motor_port_ before the constructor body.
//       motor_pitch_(this->declare_parameter<std::string>("motor_port", "/dev/ttyUSB0"), 115200, 0x01, 1.0),
//       motor_yaw_(this->get_parameter("motor_port").as_string(), 115200, 0x02, 1.0)
//     {
//         // --- IMPROVEMENT 1: Correctly declare AND get parameters ---
//         this->declare_parameter<double>("Yaw_PID_Kp", 100.0);
//         this->declare_parameter<double>("Pitch_PID_Kp", 100.0);
//         this->declare_parameter<double>("alpha_yaw", 0.5);
//         this->declare_parameter<double>("alpha_pitch", 0.5);

//         // Now, get the parameter values and store them in the member variables
//         motor_port_ = this->get_parameter("motor_port").as_string();
//         yaw_kp = this->get_parameter("Yaw_PID_Kp").as_double();
//         pitch_kp = this->get_parameter("Pitch_PID_Kp").as_double();
//         yaw_alpha_ = this->get_parameter("alpha_yaw").as_double();
//         pitch_alpha_ = this->get_parameter("alpha_pitch").as_double();

//         // Logging the actual values being used
//         RCLCPP_INFO(this->get_logger(), "Using motor_port: %s", motor_port_.c_str());
//         RCLCPP_INFO(this->get_logger(), "Yaw PID Kp: %.2f", yaw_kp);
//         RCLCPP_INFO(this->get_logger(), "Pitch PID Kp: %.2f", pitch_kp);
//         RCLCPP_INFO(this->get_logger(), "Yaw filter alpha: %.2f", yaw_alpha_);
//         RCLCPP_INFO(this->get_logger(), "Pitch filter alpha: %.2f", pitch_alpha_);

//         cmd_vel_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
//             "cmd_vel", 10, std::bind(&MotorController::cmd_vel_callback, this, std::placeholders::_1));

//         // --- IMPROVEMENT 3: Initialize the persistent member motors ---
//         RCLCPP_INFO(this->get_logger(), "Homing motors...");
//         motor_pitch_.returnToOriginShortest();
//         motor_yaw_.returnToOriginShortest();
//         std::this_thread::sleep_for(std::chrono::seconds(5)); // Give motors time to home
//         pitch_data = motor_pitch_.absolutePositionControl(0);
//         yaw_data = motor_yaw_.absolutePositionControl(0);
//         RCLCPP_INFO(this->get_logger(), "Motor initialization complete.");
//     }

//     void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
//     {
//         // ---- REMOVED: Do NOT create motor objects here ----
//         // HaitaiMotor motor_pitch(motor_port_, 115200, 0x01, 1.0);
//         // HaitaiMotor motor_yaw(motor_port_, 115200, 0x02, 1.0);

//         // Read sensor data using the persistent member motor objects
//         pitch_data = motor_pitch_.readEncoderData();
//         yaw_data = motor_yaw_.readEncoderData();

//         // --- Step 2: Calculate motor speeds from the last command ---
//         auto desired_pitch_speed = msg->angular.y * pitch_kp + (0 - pitch_data["speed"]) * kd_pitch;
//         auto desired_yaw_speed = msg->angular.z * yaw_kp + (0 - yaw_data["speed"]) * kd_yaw;

//         // Filter the desired speeds
//         auto filtered_pitch_speed = pitch_filter.filter(desired_pitch_speed, pitch_alpha_);
//         auto filtered_yaw_speed = yaw_filter.filter(desired_yaw_speed, yaw_alpha_);

//         // ---- FIX: Removed the conflicting, duplicate declarations ----
//         // auto filtered_pitch_speed = pitch_filter.filter(desired_pitch_speed, pitch_alpha_);
//         // auto filtered_yaw_speed = yaw_filter.filter(desired_yaw_speed, yaw_alpha_);

//         std::cout << std::fixed << std::setprecision(2)
//                   << "Pitch (cmd | filtered): " << desired_pitch_speed << " | " << filtered_pitch_speed
//                   << ", Yaw (cmd | filtered): " << desired_yaw_speed << " | " << filtered_yaw_speed << std::endl;

//         // --- Step 3: Send commands to motors using the member objects ---
//         motor_pitch_.speedClosedLoop(filtered_pitch_speed);
//         motor_yaw_.speedClosedLoop(filtered_yaw_speed);
//     }

// private:
//     // Member variables for parameters
//     std::string motor_port_;
//     double yaw_alpha_;
//     double pitch_alpha_;
//     double yaw_kp;
//     double pitch_kp;
//     double kd_yaw{0.4};
//     double kd_pitch{0.4};

//     // --- IMPROVEMENT 2: Add motor objects as class members ---
//     HaitaiMotor motor_pitch_;
//     HaitaiMotor motor_yaw_;

//     std::map<std::string, float> pitch_data;
//     std::map<std::string, float> yaw_data;

//     rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
//     Filter yaw_filter;
//     Filter pitch_filter;
// };

// int main(int argc, char * argv[])
// {
//     rclcpp::init(argc, argv);
//     rclcpp::spin(std::make_shared<MotorController>());
//     rclcpp::shutdown();
//     return 0;
// }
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
    Filter() : last_value_(0.0) {}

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
        // Parameter declaration...

        // // Get all parameters...
        // yaw_alpha_ = this->get_parameter("alpha_yaw").as_double();
        // pitch_alpha_ = this->get_parameter("alpha_pitch").as_double();
        // motor_port_ = this->get_parameter("motor_port").as_string();
        // yaw_kp = this->get_parameter("Yaw_PID_Kp").as_double();
        // pitch_kp = this->get_parameter("Pitch_PID_Kp").as_double();

        this->declare_parameter<std::string>("motor_port", "/dev/ttyUSB0");
        this->declare_parameter<double>("Yaw_PID_Kp", 100.0);
        this->declare_parameter<double>("Pitch_PID_Kp", 100.0);
        this->declare_parameter<double>("alpha_yaw", 0.5);
        this->declare_parameter<double>("alpha_pitch", 0.5);

        // Logging...
        RCLCPP_INFO(this->get_logger(), "motor_port: %s", motor_port_.c_str());
        RCLCPP_INFO(this->get_logger(), "Yaw PID parameters: Kp=%.2f", yaw_kp);
        RCLCPP_INFO(this->get_logger(), "Pitch PID parameters: Kp=%.2f", pitch_kp);
        RCLCPP_INFO(this->get_logger(), "Yaw filter alpha: %.2f", yaw_alpha_);
        RCLCPP_INFO(this->get_logger(), "Pitch filter alpha: %.2f", pitch_alpha_);

        cmd_vel_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, std::bind(&MotorController::cmd_vel_callback, this, std::placeholders::_1));

        // OPTIMIZATION 4: Manage the thread's lifetime instead of detaching it.
        // Start the thread and store it in the member variable.
        control_thread_ = std::thread(&MotorController::task, this);
    }

    // OPTIMIZATION 4: Add a destructor to safely shut down the thread.
    ~MotorController()
    {
        // When the MotorController object is destroyed, ensure the thread is finished.
        if (control_thread_.joinable())
        {
            control_thread_.join();
        }
    }

    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cmd_vel_ = *msg;
        }
        std::cout << "Received new XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX command: " << msg->angular.y << ", " << msg->angular.z << std::endl;
    }

private:
    void task()
    {
        RCLCPP_INFO(this->get_logger(), "Control task waiting for rclcpp to be ready...");
        while (!rclcpp::ok())
        {
            if (!rclcpp::ok())
                return; // Exit if shutdown is requested during setup
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        Filter yaw_filter;
        Filter pitch_filter;

        RCLCPP_INFO(this->get_logger(), "Control task started.");
        HaitaiMotor motor_pitch(motor_port_, 115200, 0x01, 1.0);
        HaitaiMotor motor_yaw(motor_port_, 115200, 0x02, 1.0);

        RCLCPP_INFO(this->get_logger(), "Motors returning to origin...");
        motor_pitch.returnToOriginShortest();
        motor_yaw.returnToOriginShortest();
        std::this_thread::sleep_for(std::chrono::seconds(5));
        RCLCPP_INFO(this->get_logger(), "Motors homed.");

        auto pitch_data = motor_pitch.absolutePositionControl(0);
        auto yaw_data = motor_yaw.absolutePositionControl(0);
        RCLCPP_INFO(this->get_logger(), "System calibrated. Entering control loop.");

        // OPTIMIZATION 1: Declare the command variable OUTSIDE the loop.
        // This makes it "remember" the last command received.
        geometry_msgs::msg::Twist last_cmd_vel;

        // OPTIMIZATION 3: Use a Rate object for efficient, stable loop timing.
        rclcpp::Rate loop_rate(200); // 100 Hz

        while (rclcpp::ok())
        {
            // --- Step 1: Get the latest command ---
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (cmd_vel_.has_value())
                {
                    // A new command has arrived, update our persistent variable
                    last_cmd_vel = cmd_vel_.value();
                    cmd_vel_.reset(); // Clear the optional
                }
            }

            // --- Step 2: Calculate motor speeds from the last command ---
            double desired_pitch_speed = last_cmd_vel.angular.y * pitch_kp + (0 - pitch_data["speed"]) * kd_yaw;
            double desired_yaw_speed = last_cmd_vel.angular.z * yaw_kp + (0 - yaw_data["speed"]) * kd_pitch;

            // std::cout << std::fixed << std::setprecision(2)
            // << "Pitch (cmd | filtered): " << desired_pitch_speed << ", Yaw (cmd | filtered): " << desired_yaw_speed <<  std::endl;

            // OPTIMIZATION 2: Apply the filter and USE the result.
            // The filtered value is assigned back to the variable.
            double filtered_pitch_speed = pitch_filter.filter(desired_pitch_speed, pitch_alpha_);
            double filtered_yaw_speed = yaw_filter.filter(desired_yaw_speed, yaw_alpha_);

            // --- Step 3: Send commands to motors ---
            pitch_data = motor_pitch.speedClosedLoop(filtered_pitch_speed);
            yaw_data = motor_yaw.speedClosedLoop(filtered_yaw_speed);

            // Optional: A cleaner way to print debug info

            // OPTIMIZATION 3: Sleep to maintain the loop rate.
            loop_rate.sleep();
        }
        // RCLCPP_INFO(this->get_logger(), "Control task finished.");
    }

private:
    double yaw_alpha_{0.15};
    double pitch_alpha_{0.3};
    double yaw_kp{350.0};
    double pitch_kp{180.0};
    double kd_yaw{0.1};
    double kd_pitch{0.3};

    std::mutex mutex_;
    std::string motor_port_ = "/dev/ttyUSB0";
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscription_;
    std::optional<geometry_msgs::msg::Twist> cmd_vel_;

    // OPTIMIZATION 4: Member variable for the thread
    std::thread control_thread_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorController>());
    rclcpp::shutdown();
    return 0;
}