#include <iostream>
#include <cmath>
#include <vector>
#include <string>
// 线程头文件
#include <thread>
// 共享变量头文件
#include <mutex>
// 条件变量头文件
#include <optional>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "haitai_motor.h"
#include <iomanip>
#include <cmath>
#include <chrono>
// 四元数头文件


class MotorController : public rclcpp::Node
{
    public:
        MotorController()
        : Node("motor_controller")
        {

            // 获取参数
            this->declare_parameter("motor_port", "/dev/ttyUSB0");

            subscription_ = this->create_subscription<sensor_msgs::msg::Imu>(
                "imu", 10, std::bind(&MotorController::imu_callback, this, std::placeholders::_1));

            std::thread t(&MotorController::task, this);
            t.detach();

        }

        void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                data = msg;
            }
        }


        void task()
        {

            // 创建两个电机对象指针
            HaitaiMotor motor_pitch(motor_port,115200,0x01,1.0);
            HaitaiMotor motor_yaw(motor_port,115200,0x02,1.0);

            // motor_yaw.close();

            double pitch = 0;
            double yaw = 0;
            double roll = 0;

            sensor_msgs::msg::Imu::SharedPtr data_imu;
            std::cout << "task" << std::endl;
            int flag = 0;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            auto pitch_motor_data = motor_pitch.readEncoderData();
            auto yaw_motor_data = motor_yaw.readEncoderData();


            // 回0
            motor_pitch.returnToOriginMultiTurn();
            motor_yaw.returnToOriginMultiTurn();


            // 求 pitch_bai, yaw_bais, roll_bai
            std::vector<sensor_msgs::msg::Imu::SharedPtr > data_vec;
            while(data_vec.size()<50)
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                // 不为空 data
                    if (data.has_value())
                    {
                        data_imu = data.value();
                        data_vec.push_back(data_imu);
                        data.reset();
                    // std::cout << "Angular velocity: " << data_imu->orientation.x << " " << data_imu->orientation.y << " " << data_imu->orientation.z << std::endl;
                    }
                    else 
                    {
                        continue;
                    }
                }
                
            }

            std::cout << "data_vec size: " << data_vec.size() << std::endl;
            // 计算 pitch_bai, yaw_bais, roll_bai
            for(int i=0;i<data_vec.size();i++)
            {
                double roll_temp, pitch_temp, yaw_temp;
                quaternionToRPY(data_vec[i]->orientation.x, data_vec[i]->orientation.y, data_vec[i]->orientation.z, data_vec[i]->orientation.w, roll_temp, pitch_temp, yaw_temp,true);
                roll_bai += roll_temp;
                pitch_bai += pitch_temp;
                yaw_bai += yaw_temp;
            }
            roll_bai = roll_bai/data_vec.size();
            pitch_bai = pitch_bai/data_vec.size();
            yaw_bai = yaw_bai/data_vec.size();
            std::cout << "roll_bai: " << roll_bai << " pitch_bai: " << pitch_bai << " yaw_bai: " << yaw_bai << std::endl;


            pitch_motor_data = motor_pitch.absolutePositionControl(0);
            yaw_motor_data = motor_yaw.absolutePositionControl(0);

            // 主体
            while (true)
            {
                // 获取数据
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    // 不为空 data
                    if (data.has_value())
                    {
                        data_imu = data.value();
                        flag = 1;
                        data.reset();
                        // std::cout << "Angular velocity: " << data_imu->orientation.x << " " << data_imu->orientation.y << " " << data_imu->orientation.z << std::endl;
                    }
                    else 
                    {
                        continue;
                    }
                }

                // 四元数转欧拉角
                quaternionToRPY(data_imu->orientation.x, data_imu->orientation.y, data_imu->orientation.z, data_imu->orientation.w, roll, pitch, yaw,true);


                // 计算输出
                //  auto pitch_u = PD_control(pitch_motor_data, pich,0,0.2,0.08);
                // double yaw_u = PD_control(data2, yaw);


                // 输出
                try
                {
                    pitch_motor_data = motor_pitch.absolutePositionControl(-pitch-pitch_bai);
                    yaw_motor_data = motor_yaw.absolutePositionControl(0);
                    std::cout<< pitch_motor_data["single_turn_angle"]<< " " << -pitch-pitch_bai <<roll-roll_bai<< " " << yaw-yaw_bai << std::endl;
                    yaw_motor_data = motor_yaw.absolutePositionControl(0);
                //     std::cout<< roll << " " << pich << " " << yaw << std::endl;
                //     flag = 0;
                //     std::this_thread::sleep_for(std::chrono::milliseconds(50));
                }
                catch (std::exception& e) {
                    std::cerr << "Error: " << e.what() << std::endl;
                    continue;
                }
            }
        }



        double PD_control(std::map<std::string, float> result,double postion, double velocity=0, double kp=3, double kd=0)
        {
            double error = postion - result["single_turn_angle"];
            double u = kp * error + kd * (velocity - result["speed"]);
            return u;
        }



        // 新增：四元数转欧拉角 (RPY) 函数
        // 输入：四元数 x, y, z, w
        // 输出：欧拉角 roll, pitch, yaw (弧度)
        // 修改：四元数转欧拉角 (RPY) 函数，支持可选转换为度数
        void quaternionToRPY(double x, double y, double z, double w, double& roll, double& pitch, double& yaw, bool is_degree = false) 
        {
            // 定义 PI 常量（替换 M_PI 以提高兼容性）
            const double PI = 3.141592653589793;

            // 计算 roll (X 轴旋转)
            double sinr_cosp = 2 * (w * x + y * z);
            double cosr_cosp = 1 - 2 * (x * x + y * y);
            roll = std::atan2(sinr_cosp, cosr_cosp);

            // 计算 pitch (Y 轴旋转)
            double sinp = 2 * (w * y - z * x);
            if (std::abs(sinp) >= 1) {
                pitch = std::copysign(PI / 2, sinp);  // 处理 gimbal lock (±90°)
            } else {
                pitch = std::asin(sinp);
            }

            // 计算 yaw (Z 轴旋转)
            double siny_cosp = 2 * (w * z + x * y);
            double cosy_cosp = 1 - 2 * (y * y + z * z);
            yaw = std::atan2(siny_cosp, cosy_cosp);

            // 可选：转换为度数
            if (is_degree) {
                roll = roll * 180.0 / PI;
                pitch = pitch * 180.0 / PI;
                yaw = yaw * 180.0 / PI;
            }
        }

        // 新增：欧拉角转四元数 函数
        void rpyToQuaternion(double roll, double pitch, double yaw, double& x, double& y, double& z, double& w) {
            double cy = std::cos(yaw * 0.5);
            double sy = std::sin(yaw * 0.5);
            double cp = std::cos(pitch * 0.5);
            double sp = std::sin(pitch * 0.5);
            double cr = std::cos(roll * 0.5);
            double sr = std::sin(roll * 0.5);

            w = cr * cp * cy + sr * sp * sy;
            x = sr * cp * cy - cr * sp * sy;
            y = cr * sp * cy + sr * cp * sy;
            z = cr * cp * sy - sr * sp * cy;
        }


    private:
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_;
        std::optional<sensor_msgs::msg::Imu::SharedPtr> data;
        std::mutex mutex_; 
        double roll_bai = 0;
        double pitch_bai = 0;
        double yaw_bai = 0;
        const std::string motor_port = "/dev/ttyUSB0";
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorController>());
    rclcpp::shutdown();
    return 0;
}