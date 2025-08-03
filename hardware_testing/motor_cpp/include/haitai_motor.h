// haitai_motor.h
#pragma once

#include <string>
#include <vector>
#include <map>
#include <cstdint>

class HaitaiMotor {
public:
    // 构造和析构函数
    HaitaiMotor(const std::string& port, int baudrate = 115200, uint8_t address = 0x02, float timeout = 1.0);
    ~HaitaiMotor();

    // 系统命令
    std::map<std::string, int> getDeviceInfo();
    std::map<std::string, float> readSystemData();
    std::map<std::string, float> readSystemParams();
    std::map<std::string, float> writeSystemParamsTemp(const std::map<std::string, float>& params);
    std::map<std::string, float> saveSystemParams(const std::map<std::string, float>& params);
    std::map<std::string, float> resetToFactory();

    // 编码器命令
    void calibrateEncoder();
    std::map<std::string, float> setCurrentPositionAsOrigin();
    std::map<std::string, float> readEncoderData();

    // 电机状态命令
    std::map<std::string, float> readMotorStatus();
    std::map<std::string, float> clearFaults();

    // 电机控制命令
    std::map<std::string, float> shutdownMotor();
    std::map<std::string, float> returnToOriginMultiTurn();
    std::map<std::string, float> returnToOriginShortest();
    std::map<std::string, float> openLoopControl(int16_t power);
    std::map<std::string, float> speedClosedLoop(int16_t target_speed);
    std::map<std::string, float> absolutePositionControl(float target_position, bool angle = true);
    std::map<std::string, float> relativePositionControl(float relative_position, bool angle = true);
    std::map<std::string, float> positionTargetSpeed(bool read_only = true, int16_t target_speed = 0);

    // 关闭连接
    void close();

private:
    // 常量定义
    static constexpr uint8_t HEADER_HOST = 0x3E;
    static constexpr uint8_t HEADER_SLAVE = 0x3C;

    // 串口相关成员变量
    int serial_fd_;
    bool is_open_;
    uint8_t address_;
    uint8_t packet_seq_;
    float timeout_;

    // 串口操作函数
    bool openSerial(const std::string& port, int baudrate);
    void writeSerial(const std::vector<uint8_t>& data);
    std::vector<uint8_t> readSerial(size_t bytes_to_read);
    void closeSerial();

    // 协议辅助函数
    uint8_t nextSeq();
    std::vector<uint8_t> buildPacket(uint8_t cmd, const std::vector<uint8_t>& data = {});
    std::vector<uint8_t> sendAndReceive(uint8_t cmd, const std::vector<uint8_t>& data = {}, int expected_response_len = -1);
    uint16_t calculateCRC16(const std::vector<uint8_t>& data);
    
    // 参数打包和解析
    std::vector<uint8_t> packSystemParams(const std::map<std::string, float>& params);
    std::map<std::string, float> parseSystemParams(const std::vector<uint8_t>& data);
    
    // 编码器数据解析
    std::map<std::string, float> parseEncoderData(const std::vector<uint8_t>& data);

    // 数据转换函数
    std::vector<uint8_t> packFloat(float value);
    std::vector<uint8_t> packInt16(int16_t value);
    std::vector<uint8_t> packUInt16(uint16_t value);
    std::vector<uint8_t> packInt32(int32_t value);
    std::vector<uint8_t> packUInt32(uint32_t value);
    
    float unpackFloat(const std::vector<uint8_t>& data, size_t offset);
    int16_t unpackInt16(const std::vector<uint8_t>& data, size_t offset);
    uint16_t unpackUInt16(const std::vector<uint8_t>& data, size_t offset);
    int32_t unpackInt32(const std::vector<uint8_t>& data, size_t offset);
    uint32_t unpackUInt32(const std::vector<uint8_t>& data, size_t offset);
};
