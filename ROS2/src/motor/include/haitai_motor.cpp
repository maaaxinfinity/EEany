// haitai_motor.cpp
#include "haitai_motor.h"

#include <stdexcept>
#include <iostream>
#include <chrono>
#include <thread>
#include <sstream>
#include <iomanip>
#include <cstring>

// Linux 串口操作头文件
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

// 添加这两行到 haitai_motor.cpp 文件开头
constexpr uint8_t HaitaiMotor::HEADER_HOST;
constexpr uint8_t HaitaiMotor::HEADER_SLAVE;

// CRC16-MODBUS 查找表
static const uint16_t CRC16_TABLE[256] = {
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
    0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
    0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
    0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
    0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
    0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
    0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
    0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
    0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
    0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
    0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
    0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
    0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
    0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
    0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
    0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
    0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
    0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
    0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
    0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
    0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
    0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
    0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
    0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
    0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
    0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
    0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
    0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
    0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
    0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
    0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040
};

// 构造函数
HaitaiMotor::HaitaiMotor(const std::string& port, int baudrate, uint8_t address, float timeout)
    : serial_fd_(-1), is_open_(false), address_(address), packet_seq_(0), timeout_(timeout)
{
    if (!openSerial(port, baudrate)) {
        throw std::runtime_error("无法打开串口: " + port);
    }
}

// 析构函数
HaitaiMotor::~HaitaiMotor()
{
    close();
}

// 关闭串口连接
void HaitaiMotor::close()
{
    closeSerial();
}

// 打开串口
bool HaitaiMotor::openSerial(const std::string& port, int baudrate)
{
    // 如果已经打开，先关闭
    if (is_open_) {
        closeSerial();
    }
    



    // 打开串口设备
    serial_fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd_ == -1) {
        return false;
    }
    
    // 设置为非阻塞模式
    fcntl(serial_fd_, F_SETFL, 0);
    
    // 获取当前设置
    struct termios options;
    tcgetattr(serial_fd_, &options);
    
    // 设置波特率
    speed_t baud;
    switch (baudrate) {
        case 4800:   baud = B4800;   break;
        case 9600:   baud = B9600;   break;
        case 19200:  baud = B19200;  break;
        case 38400:  baud = B38400;  break;
        case 57600:  baud = B57600;  break;
        case 115200: baud = B115200; break;
        default:     baud = B9600;   break;
    }
    
    cfsetispeed(&options, baud);
    cfsetospeed(&options, baud);
    
    // 配置控制选项
    options.c_cflag |= (CLOCAL | CREAD); // 启用接收器并忽略调制解调器控制线
    options.c_cflag &= ~PARENB;          // 无奇偶校验
    options.c_cflag &= ~CSTOPB;          // 1个停止位
    options.c_cflag &= ~CSIZE;           // 屏蔽字大小位
    options.c_cflag |= CS8;              // 8位数据位
    
    // 设置本地选项 - 原始输入
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    
    // 设置输入选项 - 禁用软件流控制
    options.c_iflag &= ~(IXON | IXOFF | IXANY);
    
    // 设置输出选项 - 原始输出
    options.c_oflag &= ~OPOST;
    
    // 设置超时
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = static_cast<cc_t>(timeout_ * 10); // 以0.1秒为单位
    
    // 应用设置
    tcsetattr(serial_fd_, TCSANOW, &options);
    
    // 刷新缓冲区
    tcflush(serial_fd_, TCIOFLUSH);
    
    is_open_ = true;
    return true;
}

// 写入数据到串口
void HaitaiMotor::writeSerial(const std::vector<uint8_t>& data)
{
    if (!is_open_) {
        throw std::runtime_error("串口未打开");
    }
    
    size_t bytes_written = 0;
    while (bytes_written < data.size()) {
        ssize_t result = ::write(serial_fd_, data.data() + bytes_written, data.size() - bytes_written);
        if (result < 0) {
            throw std::runtime_error("写入串口失败");
        }
        bytes_written += result;
    }
    
    // 等待数据发送完成
    tcdrain(serial_fd_);
}

// 从串口读取数据
std::vector<uint8_t> HaitaiMotor::readSerial(size_t bytes_to_read)
{
    if (!is_open_) {
        throw std::runtime_error("串口未打开");
    }
    
    std::vector<uint8_t> buffer(bytes_to_read);
    
    // 使用select等待数据
    fd_set readfds;
    struct timeval timeout;
    
    FD_ZERO(&readfds);
    FD_SET(serial_fd_, &readfds);
    
    timeout.tv_sec = static_cast<time_t>(timeout_);
    timeout.tv_usec = static_cast<suseconds_t>((timeout_ - timeout.tv_sec) * 1000000);
    
    int ready = select(serial_fd_ + 1, &readfds, nullptr, nullptr, &timeout);
    
    if (ready < 0) {
        throw std::runtime_error("串口读取错误");
    }
    
    if (ready == 0) {
        // 超时，无数据可读
        return std::vector<uint8_t>();
    }
    
    // 有数据可读
    ssize_t bytes_read = ::read(serial_fd_, buffer.data(), bytes_to_read);
    if (bytes_read < 0) {
        throw std::runtime_error("串口读取失败");
    }
    
    buffer.resize(bytes_read);
    return buffer;
}

// 关闭串口
void HaitaiMotor::closeSerial()
{
    if (is_open_) {
        ::close(serial_fd_);
        serial_fd_ = -1;
        is_open_ = false;
    }
}

// 获取下一个包序号
uint8_t HaitaiMotor::nextSeq()
{
    packet_seq_ = (packet_seq_ + 1) % 0x100;
    return packet_seq_;
}

// 计算CRC16校验码
uint16_t HaitaiMotor::calculateCRC16(const std::vector<uint8_t>& data)
{
    uint16_t crc = 0xFFFF;
    for (uint8_t byte : data) {
        crc = (crc >> 8) ^ CRC16_TABLE[(crc ^ byte) & 0xFF];
    }
    return crc;
}

// 构建通信数据包
std::vector<uint8_t> HaitaiMotor::buildPacket(uint8_t cmd, const std::vector<uint8_t>& data)
{
    uint8_t seq = nextSeq();
    uint8_t packet_len = static_cast<uint8_t>(data.size());
    
    std::vector<uint8_t> packet;
    packet.push_back(HEADER_HOST);
    packet.push_back(seq);
    packet.push_back(address_);
    packet.push_back(cmd);
    packet.push_back(packet_len);
    packet.insert(packet.end(), data.begin(), data.end());
    
    uint16_t crc = calculateCRC16(packet);
    packet.push_back(crc & 0xFF);        // 低字节
    packet.push_back((crc >> 8) & 0xFF); // 高字节
    
    return packet;
}

// 发送命令并接收响应
std::vector<uint8_t> HaitaiMotor::sendAndReceive(uint8_t cmd, const std::vector<uint8_t>& data, int expected_response_len)
{
    auto packet = buildPacket(cmd, data);
    
    writeSerial(packet);
    std::this_thread::sleep_for(std::chrono::milliseconds(10)); // 等待响应
    
    auto response = readSerial(1024); // 最多读取1024字节
    
    // 检查响应是否有效
    if (response.empty()) {
        throw std::runtime_error("未收到来自电机的响应");
    }
    
    if (response.size() < 7) {
        throw std::runtime_error("响应过短，无法解析");
    }
    
    // 解析响应头部
    uint8_t header = response[0];
    uint8_t seq = response[1];
    uint8_t addr = response[2];
    uint8_t rcmd = response[3];
    uint8_t rlen = response[4];
    
    // 校验头部
    if (header != HEADER_SLAVE || addr != address_ || rcmd != cmd) {
        throw std::runtime_error("响应头部不匹配");
    }
    
    size_t data_end = 5 + rlen;
    if (response.size() < data_end + 2) {
        throw std::runtime_error("响应数据长度不足");
    }
    
    // 检查CRC
    uint16_t crc_received = response[data_end] | (response[data_end + 1] << 8);
    uint16_t crc_calculated = calculateCRC16(std::vector<uint8_t>(response.begin(), response.begin() + data_end));
    
    // if (crc_received != crc_calculated) {
    //     // 添加调试日志
    //     std::cerr << "CRC校验失败 - 接收数据包:";
    //     for (auto b : response) {
    //         std::cerr << " " << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(b);
    //     }
    //     std::cerr << "\n计算CRC: " << std::hex << crc_calculated 
    //              << " 接收CRC: " << crc_received << std::endl;
    //     // throw std::runtime_error("CRC校验不通过");
    //     std::runtime_error("CRC校验不通过");
    // }
    
    // 提取数据部分
    std::vector<uint8_t> rdata(response.begin() + 5, response.begin() + data_end);
    
    if (expected_response_len >= 0 && static_cast<int>(rdata.size()) != expected_response_len) {
        throw std::runtime_error("响应数据长度不符: 预期" + std::to_string(expected_response_len) + 
                               ", 实际" + std::to_string(rdata.size()));
    }
    
    return rdata;
}

// 打包浮点数
std::vector<uint8_t> HaitaiMotor::packFloat(float value)
{
    std::vector<uint8_t> result(4);
    memcpy(result.data(), &value, 4);
    return result;
}

// 打包16位有符号整数
std::vector<uint8_t> HaitaiMotor::packInt16(int16_t value)
{
    std::vector<uint8_t> result(2);
    result[0] = value & 0xFF;
    result[1] = (value >> 8) & 0xFF;
    return result;
}

// 打包16位无符号整数
std::vector<uint8_t> HaitaiMotor::packUInt16(uint16_t value)
{
    std::vector<uint8_t> result(2);
    result[0] = value & 0xFF;
    result[1] = (value >> 8) & 0xFF;
    return result;
}

// 打包32位有符号整数
std::vector<uint8_t> HaitaiMotor::packInt32(int32_t value)
{
    std::vector<uint8_t> result(4);
    result[0] = value & 0xFF;
    result[1] = (value >> 8) & 0xFF;
    result[2] = (value >> 16) & 0xFF;
    result[3] = (value >> 24) & 0xFF;
    return result;
}

// 打包32位无符号整数
std::vector<uint8_t> HaitaiMotor::packUInt32(uint32_t value)
{
    std::vector<uint8_t> result(4);
    result[0] = value & 0xFF;
    result[1] = (value >> 8) & 0xFF;
    result[2] = (value >> 16) & 0xFF;
    result[3] = (value >> 24) & 0xFF;
    return result;
}

// 解析浮点数
float HaitaiMotor::unpackFloat(const std::vector<uint8_t>& data, size_t offset)
{
    float result;
    memcpy(&result, data.data() + offset, 4);
    return result;
}

// 解析16位有符号整数
int16_t HaitaiMotor::unpackInt16(const std::vector<uint8_t>& data, size_t offset)
{
    return static_cast<int16_t>(data[offset] | (data[offset + 1] << 8));
}

// 解析16位无符号整数
uint16_t HaitaiMotor::unpackUInt16(const std::vector<uint8_t>& data, size_t offset)
{
    return static_cast<uint16_t>(data[offset] | (data[offset + 1] << 8));
}

// 解析32位有符号整数
int32_t HaitaiMotor::unpackInt32(const std::vector<uint8_t>& data, size_t offset)
{
    return static_cast<int32_t>(
        data[offset] | 
        (data[offset + 1] << 8) | 
        (data[offset + 2] << 16) | 
        (data[offset + 3] << 24)
    );
}

// 解析32位无符号整数
uint32_t HaitaiMotor::unpackUInt32(const std::vector<uint8_t>& data, size_t offset)
{
    return static_cast<uint32_t>(
        data[offset] | 
        (data[offset + 1] << 8) | 
        (data[offset + 2] << 16) | 
        (data[offset + 3] << 24)
    );
}

// 获取设备信息
std::map<std::string, int> HaitaiMotor::getDeviceInfo()
{
    auto data = sendAndReceive(0x0A, {}, 0x14);
    
    std::map<std::string, int> result;
    result["model"] = unpackUInt16(data, 0);
    result["hw_version"] = data[2];
    result["hw_config"] = data[3];
    result["sw_version"] = unpackUInt16(data, 4);
    
    // MCU ID (12字节)是二进制数据，转换为十六进制字符串
    std::stringstream ss;
    for (size_t i = 6; i < 18; ++i) {
        ss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(data[i]);
    }
    result["mcu_id"] = 0; // 实际上这是字符串，简化处理
    
    result["rs485_version"] = data[18];
    result["can_version"] = data[19];
    
    return result;
}

// 读取系统数据
std::map<std::string, float> HaitaiMotor::readSystemData()
{
    auto data = sendAndReceive(0x0B, {}, 0x0D);
    
    std::map<std::string, float> result;
    result["single_turn_angle"] = unpackUInt16(data, 0) * (360.0f / 16384.0f);
    result["multi_turn_angle"] = unpackInt32(data, 2) * (360.0f / 16384.0f);
    result["speed"] = unpackInt16(data, 6) * 0.1f;
    result["voltage"] = data[8] * 0.2f;
    result["current"] = data[9] * 0.03f;
    result["temperature"] = data[10] * 0.4f;
    result["fault_code"] = data[11];
    result["run_state"] = data[12];
    
    return result;
}

// 读取系统参数
std::map<std::string, float> HaitaiMotor::readSystemParams()
{
    auto data = sendAndReceive(0x0C, {}, 0x1A);
    return parseSystemParams(data);
}

// 解析系统参数
std::map<std::string, float> HaitaiMotor::parseSystemParams(const std::vector<uint8_t>& data)
{
    std::map<std::string, float> result;
    
    result["device_address"] = data[0];
    result["current_threshold"] = data[1] * 0.03f;
    result["voltage_threshold"] = data[2] * 0.2f;
    result["baudrates"] = data[3];
    result["position_kp"] = unpackFloat(data, 4);
    result["position_target_speed"] = unpackFloat(data, 8) * 0.1f;
    result["speed_kp"] = unpackFloat(data, 12);
    result["speed_ki"] = unpackFloat(data, 16);
    result["reserved"] = unpackFloat(data, 20);
    result["speed_filter"] = data[24] / 100.0f;
    result["power_percent"] = data[25];
    
    return result;
}

// 打包系统参数
std::vector<uint8_t> HaitaiMotor::packSystemParams(const std::map<std::string, float>& params)
{
    std::vector<uint8_t> result(26);
    
    // 设备地址
    result[0] = params.count("device_address") ? static_cast<uint8_t>(params.at("device_address")) : address_;
    
    // 电流阈值
    float current_threshold = params.at("current_threshold");
    result[1] = static_cast<uint8_t>(current_threshold / 0.03f);
    
    // 电压阈值
    float voltage_threshold = params.at("voltage_threshold");
    result[2] = static_cast<uint8_t>(voltage_threshold / 0.2f);
    
    // 波特率
    result[3] = static_cast<uint8_t>(params.at("baudrates"));
    
    // 处理可能的键名差异 - 位置比例增益
    float pos_kp_value = 1.0f;
    if (params.count("position_kp")) {
        pos_kp_value = params.at("position_kp");
    } else if (params.count("positional_kp")) {
        pos_kp_value = params.at("positional_kp");
    }
    auto pos_kp_bytes = packFloat(pos_kp_value);
    std::copy(pos_kp_bytes.begin(), pos_kp_bytes.end(), result.begin() + 4);
    
    // 处理可能的键名差异 - 位置目标速度
    float pos_target_speed_value = 10.0f;
    if (params.count("position_target_speed")) {
        pos_target_speed_value = params.at("position_target_speed");
    } else if (params.count("positional_target_speed")) {
        pos_target_speed_value = params.at("positional_target_speed");
    }
    auto pos_target_speed_bytes = packFloat(pos_target_speed_value / 0.1f);
    std::copy(pos_target_speed_bytes.begin(), pos_target_speed_bytes.end(), result.begin() + 8);
    
    // 速度Kp
    auto speed_kp_bytes = packFloat(params.at("speed_kp"));
    std::copy(speed_kp_bytes.begin(), speed_kp_bytes.end(), result.begin() + 12);
    
    // 速度Ki
    auto speed_ki_bytes = packFloat(params.at("speed_ki"));
    std::copy(speed_ki_bytes.begin(), speed_ki_bytes.end(), result.begin() + 16);
    
    // 保留字段
    float reserved = params.count("reserved") ? params.at("reserved") : 0.0f;
    auto reserved_bytes = packFloat(reserved);
    std::copy(reserved_bytes.begin(), reserved_bytes.end(), result.begin() + 20);
    
    // 速度滤波系数
    result[24] = static_cast<uint8_t>(params.at("speed_filter") * 100);
    
    // 功率百分比
    result[25] = static_cast<uint8_t>(params.at("power_percent"));
    
    return result;
}

// 临时写入系统参数
std::map<std::string, float> HaitaiMotor::writeSystemParamsTemp(const std::map<std::string, float>& params)
{
    auto data = packSystemParams(params);
    auto response = sendAndReceive(0x0D, data, 0x1A);
    return parseSystemParams(response);
}

// 保存系统参数
std::map<std::string, float> HaitaiMotor::saveSystemParams(const std::map<std::string, float>& params)
{
    auto data = packSystemParams(params);
    auto response = sendAndReceive(0x0E, data, 0x1A);
    return parseSystemParams(response);
}

// 恢复出厂设置
std::map<std::string, float> HaitaiMotor::resetToFactory()
{
    auto response = sendAndReceive(0x0F, {}, 0x1A);
    return parseSystemParams(response);
}

// 校准编码器
void HaitaiMotor::calibrateEncoder()
{
    sendAndReceive(0x20);
}

// 设置当前位置为原点
std::map<std::string, float> HaitaiMotor::setCurrentPositionAsOrigin()
{
    auto data = sendAndReceive(0x21, {}, 0x03);
    
    std::map<std::string, float> result;
    result["raw_angle"] = unpackUInt16(data, 0);
    result["success"] = (data[2] == 0x01) ? 1.0f : 0.0f;
    
    return result;
}

// 读取编码器数据
std::map<std::string, float> HaitaiMotor::readEncoderData()
{
    auto data = sendAndReceive(0x2F, {}, 0x08);
    return parseEncoderData(data);
}

// 解析编码器数据
std::map<std::string, float> HaitaiMotor::parseEncoderData(const std::vector<uint8_t>& data)
{
    std::map<std::string, float> result;
    
    result["single_turn_angle"] = unpackUInt16(data, 0) * (360.0f / 16384.0f);
    result["multi_turn_angle"] = unpackInt32(data, 2) * (360.0f / 16384.0f);
    result["speed"] = unpackInt16(data, 6) * 0.1f;
    
    return result;
}

// 读取电机状态
std::map<std::string, float> HaitaiMotor::readMotorStatus()
{
    auto data = sendAndReceive(0x40, {}, 0x05);
    
    std::map<std::string, float> result;
    result["voltage"] = data[0] * 0.2f;
    result["current"] = data[1] * 0.03f;
    result["temperature"] = data[2] * 0.4f;
    result["fault_code"] = data[3];
    result["run_state"] = data[4];
    
    return result;
}

// 清除故障
std::map<std::string, float> HaitaiMotor::clearFaults()
{
    auto response = sendAndReceive(0x41, {}, 0x05);
    
    std::map<std::string, float> result;
    result["voltage"] = response[0] * 0.2f;
    result["current"] = response[1] * 0.03f;
    result["temperature"] = response[2] * 0.4f;
    result["fault_code"] = response[3];
    result["run_state"] = response[4];
    
    return result;
}

// 关闭电机
std::map<std::string, float> HaitaiMotor::shutdownMotor()
{
    auto response = sendAndReceive(0x50, {}, 0x08);
    return parseEncoderData(response);
}

// 返回原点（多转）
std::map<std::string, float> HaitaiMotor::returnToOriginMultiTurn()
{
    auto response = sendAndReceive(0x51, {}, 0x08);
    return parseEncoderData(response);
}

// 返回原点（最短路径）
std::map<std::string, float> HaitaiMotor::returnToOriginShortest()
{
    auto response = sendAndReceive(0x52, {}, 0x08);
    return parseEncoderData(response);
}

// 开环控制
std::map<std::string, float> HaitaiMotor::openLoopControl(int16_t power)
{
    auto data = packInt16(power);
    auto response = sendAndReceive(0x53, data, 0x08);
    return parseEncoderData(response);
}

// 速度闭环控制
std::map<std::string, float> HaitaiMotor::speedClosedLoop(float target_speed)
{
    int16_t scaled_speed = static_cast<int16_t>(target_speed * 10.0f);
    auto data = packInt16(scaled_speed);
    auto response = sendAndReceive(0x54, data, 0x08);
    return parseEncoderData(response);
}

// 绝对位置控制
std::map<std::string, float> HaitaiMotor::absolutePositionControl(float target_position, bool angle)
{
    uint32_t position;
    if (angle) {
        position = static_cast<uint32_t>(target_position / (360.0f / 16384.0f));
    } else {
        position = static_cast<uint32_t>(target_position);
    }
    
    auto data = packUInt32(position);
    auto response = sendAndReceive(0x55, data, 0x08);
    return parseEncoderData(response);
}

// 相对位置控制
std::map<std::string, float> HaitaiMotor::relativePositionControl(float relative_position, bool angle)
{
    int16_t position;
    if (angle) {
        position = static_cast<int16_t>(relative_position / (360.0f / 16384.0f));
    } else {
        position = static_cast<int16_t>(relative_position);
    }
    
    auto data = packInt16(position);
    auto response = sendAndReceive(0x56, data, 0x08);
    return parseEncoderData(response);
}

// 位置闭环目标速度
std::map<std::string, float> HaitaiMotor::positionTargetSpeed(bool read_only, int16_t target_speed)
{
    std::vector<uint8_t> data(3);
    data[0] = read_only ? 0x00 : 0x01;
    
    auto speed_bytes = packInt16(target_speed);
    data[1] = speed_bytes[0];
    data[2] = speed_bytes[1];
    
    auto response = sendAndReceive(0x57, data, 0x02);
    
    std::map<std::string, float> result;
    result["target_speed"] = unpackInt16(response, 0) * 0.1f;
    
    return result;
}
