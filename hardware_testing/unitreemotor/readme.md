# Unitree电机正弦轨迹跟踪控制系统

## 项目概述

本项目实现了一个基于PD（比例-微分）控制器的Unitree电机正弦轨迹跟踪系统。通过串口通信与GO-M8010-6电机建立连接，系统能够实时控制电机按照预定义的正弦波轨迹运动，同时监控电机状态参数。该项目可作为机器人关节控制、动态测试平台和伺服系统开发的基础框架。

## 技术原理

### PD控制算法

系统采用经典的PD（比例-微分）控制算法，具有以下特点：

```
控制输出τ = Kp * (目标位置 - 当前位置) + Kd * (目标速度 - 当前速度)
```

其中：
- Kp（比例增益）：决定了系统对位置误差的响应强度，增大Kp可提高系统响应速度但可能引入振荡
- Kd（微分增益）：提供阻尼效果，抑制超调和振荡，但过大可能放大噪声

本系统中，PD控制器的输出被限制在[-2, 2]范围内，这对应于电机的力矩限制，可有效防止电机过载并提高系统稳定性。

### 正弦轨迹生成

系统生成一个连续的正弦轨迹作为电机的目标位置：

```
目标位置 = 幅值 * sin(2π * 频率 * 时间)
```

- 幅值：决定运动范围大小（当前设置为1.0弧度）
- 频率：决定运动快慢（当前设置为0.5Hz，即每秒完成半个周期）

正弦轨迹不仅能全面测试电机的动态性能，也是评估控制系统稳定性和精度的理想基准。

### 实时控制循环

控制循环以固定的2毫秒间隔（500Hz频率）执行，确保系统具有足够的带宽响应电机动态变化。每个循环中执行以下操作：

1. 计算当前应执行的正弦轨迹点
2. 通过PD控制器计算所需力矩
3. 发送力矩命令到电机
4. 接收并处理电机状态反馈
5. 实时显示关键参数

控制循环采用精确的时间管理策略，确保稳定的控制频率，这对于高性能伺服系统至关重要。

## 硬件要求

- Unitree GO-M8010-6电机（或兼容型号）
- USB转串口转换器（连接到/dev/ttyUSB0）
- 稳定的电源系统（根据电机规格提供）

## 软件依赖

- C++11或更高版本
- Unitree Motor SDK（提供SerialPort和unitreeMotor类）
- Linux操作系统（依赖于unistd.h库）
- 标准C++库（iostream, chrono, thread等）

## 代码实现解析

### PD控制器

PD控制器实现了精确的位置控制，同时考虑了电机的减速比：

```cpp
float PD_out(MotorData data, float kp, float kd, float target)
{
    float t = kp * (target * queryGearRatio(data.motorType) - data.q) + kd * (0 - data.dq);
    if (t > 2) t = 2;
    if (t < -2) t = -2;
    return t;
}
```

注意到目标位置乘以了减速比，这是将控制算法从输出轴空间转换到电机轴空间所必需的。此外，由于使用的是位置跟踪控制，目标速度被设为零，这使得系统在每个设定点趋于稳定。

### 时间管理

代码采用现代C++的chrono库进行精确时间控制：

```cpp
// 定义循环周期为2毫秒
const auto loop_period = 2ms;

// 记录循环开始时间
auto loop_start_time = std::chrono::steady_clock::now();

// 计算需要延时的时间
auto sleep_duration = loop_period - loop_duration;

// 如果计算的延时时间大于0，则休眠
if (sleep_duration > 0ms) {
    std::this_thread::sleep_for(sleep_duration);
}
```

这种实现确保了控制循环的时间精度，即使在系统负载变化时也能保持稳定的控制频率。

### 运动参数监控

系统实时监控和输出多项关键参数：

```cpp
std::cout << "Elapsed Time: " << elapsed_time << " seconds" << std::endl;
std::cout << "Target Angle: " << target_angle << " radians" << std::endl;
std::cout << "motor.q: " << data.q << std::endl;
std::cout << "motor.temp: " << data.temp << std::endl;
std::cout << "motor.W: " << data.dq << std::endl;
std::cout << "motor.merror: " << data.merror << std::endl;
```

这些信息对于调试、性能评估和安全监控至关重要。

## 使用指南

### 编译与构建

1. 确保已安装Unitree Motor SDK
2. 将代码保存为`sine_trajectory_control.cpp`
3. 创建CMakeLists.txt：

```cmake
cmake_minimum_required(VERSION 3.0.0)
project(unitree_motor_control)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

include_directories(include)
link_directories(lib)

# 根据系统架构选择不同的库
if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "aarch64") 
    set(EXTRA_LIBS libUnitreeMotorSDK_Arm64.so)
else()
    set(EXTRA_LIBS libUnitreeMotorSDK_Linux64.so)
endif()

add_executable(unitreemotor src/sine_trajectory_control.cpp)
target_link_libraries(unitreemotor ${EXTRA_LIBS})
```

4. 编译项目：

```bash
mkdir build && cd build
cmake ..
make
```

### 运行程序

1. 连接Unitree电机到USB端口
2. 确保电机已上电
3. 执行编译好的程序：

```bash
./unitreemotor
```

4. 程序会自动启动，电机将按照正弦轨迹运动
5. 按Ctrl+C终止程序

## 参数调优指南

### 控制参数

PD控制器的参数对系统性能有重要影响：

- **KP = 0.3**：比例增益，影响系统对位置偏差的响应速度
  - 增大：提高响应速度，但可能导致振荡
  - 减小：降低响应速度，系统更稳定但跟踪精度下降

- **KD = 0.03**：微分增益，提供系统阻尼
  - 增大：抑制振荡，但可能放大噪声和降低响应速度
  - 减小：减少阻尼，可能导致系统振荡

### 轨迹参数

- **振幅 = 1.0**：正弦波幅值（弧度）
  - 可根据电机工作范围和应用需求调整

- **频率 = 0.5Hz**：正弦波频率
  - 增大：提高测试电机动态性能的难度
  - 减小：降低对电机的动态要求

### 循环频率

- **循环周期 = 2ms（500Hz）**：
  - 提高频率：增强控制精度，但增加CPU负载
  - 降低频率：减轻CPU负载，但可能降低控制精度

## 性能分析与优化

### 系统延迟监测

代码实现了超时监测功能，当控制循环执行时间超过预期时会发出警告：

```cpp
if (sleep_duration > 0ms) {
    std::this_thread::sleep_for(sleep_duration);
} else {
    std::cerr << "Loop exceeded the desired period of " << loop_period.count() 
              << " ms by " << -sleep_duration.count() << " ms" << std::endl;
}
```

这有助于检测性能瓶颈和系统过载情况。

### 常见性能问题及解决方案

1. **控制循环延迟**
   - 原因：系统负载过高或CPU性能不足
   - 解决：降低循环频率或优化代码效率

2. **轨迹跟踪误差大**
   - 原因：PD参数不合适或电机性能限制
   - 解决：调整KP/KD参数或降低轨迹要求

3. **电机过热**
   - 原因：长时间高负载运行或参数设置过激
   - 解决：降低运动强度或优化控制参数

## 进阶应用方向

1. **高级控制算法实现**
   - 添加前馈控制补偿系统动态
   - 实现自适应控制以应对参数变化
   - 集成扰动观测器提高鲁棒性

2. **多电机协调控制**
   - 扩展支持多电机同步运动
   - 实现关节空间和笛卡尔空间协调控制

3. **数据记录与分析**
   - 添加数据记录功能保存运行数据
   - 实现实时或离线分析工具评估性能

4. **用户界面开发**
   - 开发图形界面实时显示关键参数
   - 允许通过界面动态调整控制参数

## 总结

本项目实现了一个基于PD控制的电机正弦轨迹跟踪系统，通过精确的时间管理和适当的控制参数设计，确保了电机运动的平滑性和精确性。系统可以作为开发更复杂机器人控制算法的基础，或用于电机性能测试和分析。

该实现充分展示了现代C++在机器人控制领域的应用，以及如何通过软件设计实现高性能的实时控制系统。通过调整控制参数和运动轨迹，系统可以适应不同的应用场景，满足各种电机控制需求。