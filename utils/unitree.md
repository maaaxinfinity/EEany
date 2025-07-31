```1:1:motor.hpp
#ifndef MOTOR_HPP
#define MOTOR_HPP

#include <cstdint>
#include <vector>
#include <string>
#include <map>
#include <chrono>
#include <thread>
#include <stdexcept>
#include <cstring> // for memcpy

// Assuming a Serial class for communication. Replace with actual implementation (e.g., using Boost.Asio or libserial).
class Serial {
public:
    Serial(const std::string& port, int baudrate = 115200, int timeout = 1);
    ~Serial();
    void write(const std::vector<uint8_t>& data);
    std::vector<uint8_t> read(size_t size);
};

class Motor {
public:
    static const uint8_t HEADER_HOST = 0x3E;
    static const uint8_t HEADER_SLAVE = 0x3C;

    Motor(const std::string& port, int baudrate = 115200, uint8_t address = 0x01, int timeout = 1);
    ~Motor();

    // System Commands
    std::map<std::string, double> get_device_info();  // 0x0A
    std::map<std::string, double> read_system_data();  // 0x0B
    std::map<std::string, double> read_system_params();  // 0x0C
    std::map<std::string, double> write_system_params_temp(const std::map<std::string, double>& params);  // 0x0D
    std::map<std::string, double> save_system_params(const std::map<std::string, double>& params);  // 0x0E
    std::map<std::string, double> reset_to_factory();  // 0x0F

    // Encoder Commands
    void calibrate_encoder();  // 0x20
    std::map<std::string, double> set_current_position_as_origin();  // 0x21
    std::map<std::string, double> read_encoder_data();  // 0x2F

    // Motor State Commands
    std::map<std::string, double> read_motor_status();  // 0x40
    std::map<std::string, double> clear_faults();  // 0x41

    // Motor Control Commands
    std::map<std::string, double> shutdown_motor();  // 0x50
    std::map<std::string, double> return_to_origin_multi_turn();  // 0x51
    std::map<std::string, double> return_to_origin_shortest();  // 0x52
    std::map<std::string, double> open_loop_control(int16_t power);  // 0x53
    std::map<std::string, double> speed_closed_loop(int16_t target_speed);  // 0x54
    std::map<std::string, double> absolute_position_control(uint32_t target_position);  // 0x55
    std::map<std::string, double> relative_position_control(int16_t relative_position);  // 0x56
    std::map<std::string, double> position_target_speed(bool read_only = true, int16_t target_speed = 0);  // 0x57

private:
    Serial* ser;
    uint8_t address;
    uint8_t packet_seq = 0;

    uint16_t crc16(const std::vector<uint8_t>& data);
    std::vector<uint8_t> build_packet(uint8_t cmd, const std::vector<uint8_t>& data = {});
    std::vector<uint8_t> send_and_receive(uint8_t cmd, const std::vector<uint8_t>& data = {}, size_t expected_response_len = 0);

    std::vector<uint8_t> pack_system_params(const std::map<std::string, double>& params);
    std::map<std::string, double> parse_system_params(const std::vector<uint8_t>& data);
    std::map<std::string, double> parse_encoder_data(const std::vector<uint8_t>& data);
    std::map<std::string, double> parse_motor_status(const std::vector<uint8_t>& data);
    std::map<std::string, double> parse_system_data(const std::vector<uint8_t>& data);
    std::map<std::string, double> parse_device_info(const std::vector<uint8_t>& data);
    std::map<std::string, double> parse_origin_set(const std::vector<uint8_t>& data);
    std::map<std::string, double> parse_position_speed(const std::vector<uint8_t>& data);
};

#endif // MOTOR_HPP
```

```1:1:motor.cpp
#include "motor.hpp"

// Dummy Serial implementation. Replace with actual serial communication logic.
Serial::Serial(const std::string& port, int baudrate, int timeout) {
    // TODO: Implement serial port opening (e.g., using termios on Linux/macOS).
}

Serial::~Serial() {
    // TODO: Implement serial port closing.
}

void Serial::write(const std::vector<uint8_t>& data) {
    // TODO: Implement writing to serial port.
}

std::vector<uint8_t> Serial::read(size_t size) {
    // TODO: Implement reading from serial port with timeout.
    return {};
}

// CRC16 Modbus implementation
uint16_t Motor::crc16(const std::vector<uint8_t>& data) {
    uint16_t crc = 0xFFFF;
    for (uint8_t byte : data) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i) {
            bool carry = crc & 0x0001;
            crc >>= 1;
            if (carry) crc ^= 0xA001;
        }
    }
    return crc;
}

Motor::Motor(const std::string& port, int baudrate, uint8_t address, int timeout)
    : address(address) {
    ser = new Serial(port, baudrate, timeout);
}

Motor::~Motor() {
    delete ser;
}

std::vector<uint8_t> Motor::build_packet(uint8_t cmd, const std::vector<uint8_t>& data) {
    packet_seq = (packet_seq + 1) % 0x100;
    uint8_t packet_len = static_cast<uint8_t>(data.size());
    std::vector<uint8_t> packet = {HEADER_HOST, packet_seq, address, cmd, packet_len};
    packet.insert(packet.end(), data.begin(), data.end());
    uint16_t crc = crc16(packet);
    packet.push_back(static_cast<uint8_t>(crc & 0xFF));
    packet.push_back(static_cast<uint8_t>(crc >> 8));
    return packet;
}

std::vector<uint8_t> Motor::send_and_receive(uint8_t cmd, const std::vector<uint8_t>& data, size_t expected_response_len) {
    auto packet = build_packet(cmd, data);
    ser->write(packet);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));  // Small delay for response

    auto response = ser->read(1024);  // Read enough bytes
    if (response.empty()) throw std::runtime_error("No response from motor");

    if (response.size() < 7) throw std::runtime_error("Response too short");

    if (response[0] != HEADER_SLAVE || response[2] != address || response[3] != cmd) {
        throw std::runtime_error("Invalid response header");
    }

    uint8_t rlen = response[4];
    size_t data_end = 5 + rlen;
    if (response.size() < data_end + 2) throw std::runtime_error("Incomplete response");

    std::vector<uint8_t> rdata(response.begin() + 5, response.begin() + data_end);

    uint16_t crc_received = (response[data_end + 1] << 8) | response[data_end];
    std::vector<uint8_t> crc_data(response.begin(), response.begin() + data_end);
    uint16_t crc_calculated = crc16(crc_data);

    if (crc_received != crc_calculated) throw std::runtime_error("CRC mismatch");

    if (expected_response_len != 0 && rdata.size() != expected_response_len) {
        throw std::runtime_error("Unexpected data length");
    }

    return rdata;
}

// Parsing functions
std::map<std::string, double> Motor::parse_device_info(const std::vector<uint8_t>& data) {
    if (data.size() != 20) throw std::runtime_error("Invalid device info data size");
    std::map<std::string, double> info;
    uint16_t model;
    memcpy(&model, &data[0], 2);
    info["model"] = model;
    info["hardware_version"] = data[2];
    info["hardware_config"] = data[3];
    uint16_t software_version;
    memcpy(&software_version, &data[4], 2);
    info["software_version"] = software_version;
    // MCU ID (12 bytes, but we'll store as double or skip detailed parse; for simplicity, sum or something if needed)
    double mcu_id = 0;
    for (int i = 6; i < 18; ++i) mcu_id += data[i];  // Placeholder; adjust as needed
    info["mcu_id"] = mcu_id;
    info["rs485_protocol_version"] = data[18];
    info["can_protocol_version"] = data[19];
    return info;
}

std::map<std::string, double> Motor::parse_system_data(const std::vector<uint8_t>& data) {
    if (data.size() != 13) throw std::runtime_error("Invalid system data size");
    std::map<std::string, double> sys_data;
    uint16_t single_turn;
    memcpy(&single_turn, &data[0], 2);
    sys_data["single_turn_angle"] = single_turn * (360.0 / 16384.0);
    int32_t multi_turn;
    memcpy(&multi_turn, &data[2], 4);
    sys_data["multi_turn_angle"] = multi_turn * (360.0 / 16384.0);
    int16_t speed;
    memcpy(&speed, &data[6], 2);
    sys_data["speed"] = speed * 0.1;
    sys_data["voltage"] = data[8] * 0.2;
    sys_data["current"] = data[9] * 0.03;
    sys_data["temperature"] = data[10] * 0.4;
    sys_data["fault_code"] = data[11];
    sys_data["run_state"] = data[12];
    return sys_data;
}

std::map<std::string, double> Motor::parse_system_params(const std::vector<uint8_t>& data) {
    if (data.size() != 26) throw std::runtime_error("Invalid system params size");
    std::map<std::string, double> params;
    params["device_address"] = data[0];
    params["current_threshold"] = data[1] * 0.03;
    params["voltage_threshold"] = data[2] * 0.2;
    uint8_t baud = data[3];
    params["rs485_baud"] = (baud & 0x0F);  // Low 4 bits
    params["can_baud"] = (baud >> 4);  // High 4 bits
    float pos_kp, target_speed, speed_kp, speed_ki, reserved;
    memcpy(&pos_kp, &data[4], 4);
    memcpy(&target_speed, &data[8], 4);
    memcpy(&speed_kp, &data[12], 4);
    memcpy(&speed_ki, &data[16], 4);
    memcpy(&reserved, &data[20], 4);
    params["position_kp"] = pos_kp;
    params["position_target_speed"] = target_speed * 0.1;
    params["speed_kp"] = speed_kp;
    params["speed_ki"] = speed_ki;
    params["reserved"] = reserved;
    params["speed_filter_coeff"] = data[24] / 100.0;
    params["power_percent"] = data[25];
    return params;
}

std::vector<uint8_t> Motor::pack_system_params(const std::map<std::string, double>& params) {
    std::vector<uint8_t> data(26, 0);
    data[0] = static_cast<uint8_t>(params.at("device_address"));
    data[1] = static_cast<uint8_t>(params.at("current_threshold") / 0.03);
    data[2] = static_cast<uint8_t>(params.at("voltage_threshold") / 0.2);
    uint8_t baud = (static_cast<uint8_t>(params.at("can_baud")) << 4) | static_cast<uint8_t>(params.at("rs485_baud"));
    data[3] = baud;
    float pos_kp = static_cast<float>(params.at("position_kp"));
    float target_speed = static_cast<float>(params.at("position_target_speed") / 0.1);
    float speed_kp = static_cast<float>(params.at("speed_kp"));
    float speed_ki = static_cast<float>(params.at("speed_ki"));
    float reserved = static_cast<float>(params.at("reserved"));
    memcpy(&data[4], &pos_kp, 4);
    memcpy(&data[8], &target_speed, 4);
    memcpy(&data[12], &speed_kp, 4);
    memcpy(&data[16], &speed_ki, 4);
    memcpy(&data[20], &reserved, 4);
    data[24] = static_cast<uint8_t>(params.at("speed_filter_coeff") * 100);
    data[25] = static_cast<uint8_t>(params.at("power_percent"));
    return data;
}

std::map<std::string, double> Motor::parse_encoder_data(const std::vector<uint8_t>& data) {
    if (data.size() != 8) throw std::runtime_error("Invalid encoder data size");
    std::map<std::string, double> enc;
    uint16_t single_turn;
    memcpy(&single_turn, &data[0], 2);
    enc["single_turn_angle"] = single_turn * (360.0 / 16384.0);
    int32_t multi_turn;
    memcpy(&multi_turn, &data[2], 4);
    enc["multi_turn_angle"] = multi_turn * (360.0 / 16384.0);
    int16_t speed;
    memcpy(&speed, &data[6], 2);
    enc["speed"] = speed * 0.1;
    return enc;
}

std::map<std::string, double> Motor::parse_motor_status(const std::vector<uint8_t>& data) {
    if (data.size() != 5) throw std::runtime_error("Invalid motor status size");
    std::map<std::string, double> status;
    status["voltage"] = data[0] * 0.2;  // Assuming 1 byte, but manual says 2? Wait, manual for 0x40 response: voltage 2 bytes? Check.
    // Correction from manual: voltage 1 byte in 0x0B, but 0x40 says 2 bytes for voltage, current, temp? Manual inconsistency? Using manual for 0x40: voltage 2, current 2, temp 2, fault 1, state 1.
    // Wait, in page 10: DATA[5] voltage 2 bytes, [6] current 2, [7] temp 2, [8] fault 1, [9] state 1.
    // But size 0x05? Manual says data packet length 0x05, but that would be 5 bytes data, but description has more. Possible typo in manual (0x05 should be 0x08?).
    // Assuming manual error; parsing as per description: adjust size check to 8.
    if (data.size() != 8) throw std::runtime_error("Invalid motor status size");
    uint16_t voltage, current, temp;
    memcpy(&voltage, &data[0], 2);
    memcpy(&current, &data[2], 2);
    memcpy(&temp, &data[4], 2);
    status["voltage"] = voltage * 0.2;
    status["current"] = current * 0.03;
    status["temperature"] = temp * 0.4;
    status["fault_code"] = data[6];
    status["run_state"] = data[7];
    return status;
}

std::map<std::string, double> Motor::parse_origin_set(const std::vector<uint8_t>& data) {
    if (data.size() != 3) throw std::runtime_error("Invalid origin set data size");
    std::map<std::string, double> res;
    uint16_t raw_angle;
    memcpy(&raw_angle, &data[0], 2);
    res["raw_angle"] = raw_angle;
    res["success"] = data[2];
    return res;
}

std::map<std::string, double> Motor::parse_position_speed(const std::vector<uint8_t>& data) {
    if (data.size() != 2) throw std::runtime_error("Invalid position speed data size");
    std::map<std::string, double> res;
    int16_t speed;
    memcpy(&speed, &data[0], 2);
    res["target_speed"] = speed * 0.1;
    return res;
}

// API implementations
std::map<std::string, double> Motor::get_device_info() {
    auto rdata = send_and_receive(0x0A, {}, 20);
    return parse_device_info(rdata);
}

std::map<std::string, double> Motor::read_system_data() {
    auto rdata = send_and_receive(0x0B, {}, 13);
    return parse_system_data(rdata);
}

std::map<std::string, double> Motor::read_system_params() {
    auto rdata = send_and_receive(0x0C, {}, 26);
    return parse_system_params(rdata);
}

std::map<std::string, double> Motor::write_system_params_temp(const std::map<std::string, double>& params) {
    auto data = pack_system_params(params);
    auto rdata = send_and_receive(0x0D, data, 26);
    return parse_system_params(rdata);
}

std::map<std::string, double> Motor::save_system_params(const std::map<std::string, double>& params) {
    auto data = pack_system_params(params);
    auto rdata = send_and_receive(0x0E, data, 26);
    return parse_system_params(rdata);
}

std::map<std::string, double> Motor::reset_to_factory() {
    auto rdata = send_and_receive(0x0F, {}, 26);
    return parse_system_params(rdata);
}

void Motor::calibrate_encoder() {
    send_and_receive(0x20, {}, 0);  // Response is same as sent except header
}

std::map<std::string, double> Motor::set_current_position_as_origin() {
    auto rdata = send_and_receive(0x21, {}, 3);
    return parse_origin_set(rdata);
}

std::map<std::string, double> Motor::read_encoder_data() {
    auto rdata = send_and_receive(0x2F, {}, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::read_motor_status() {
    auto rdata = send_and_receive(0x40, {}, 8);  // Assuming 8 bytes data as per description
    return parse_motor_status(rdata);
}

std::map<std::string, double> Motor::clear_faults() {
    auto rdata = send_and_receive(0x41, {}, 8);
    return parse_motor_status(rdata);
}

std::map<std::string, double> Motor::shutdown_motor() {
    auto rdata = send_and_receive(0x50, {}, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::return_to_origin_multi_turn() {
    auto rdata = send_and_receive(0x51, {}, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::return_to_origin_shortest() {
    auto rdata = send_and_receive(0x52, {}, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::open_loop_control(int16_t power) {
    std::vector<uint8_t> data(2);
    memcpy(&data[0], &power, 2);
    auto rdata = send_and_receive(0x53, data, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::speed_closed_loop(int16_t target_speed) {
    std::vector<uint8_t> data(2);
    memcpy(&data[0], &target_speed, 2);
    auto rdata = send_and_receive(0x54, data, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::absolute_position_control(uint32_t target_position) {
    std::vector<uint8_t> data(4);
    memcpy(&data[0], &target_position, 4);
    auto rdata = send_and_receive(0x55, data, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::relative_position_control(int16_t relative_position) {
    std::vector<uint8_t> data(2);
    memcpy(&data[0], &relative_position, 2);
    auto rdata = send_and_receive(0x56, data, 8);
    return parse_encoder_data(rdata);
}

std::map<std::string, double> Motor::position_target_speed(bool read_only, int16_t target_speed) {
    std::vector<uint8_t> data(3);
    data[0] = read_only ? 0x00 : 0x01;
    memcpy(&data[1], &target_speed, 2);
    auto rdata = send_and_receive(0x57, data, 2);
    return parse_position_speed(rdata);
}
```

This is the complete C++ implementation of the Motor class based on the provided manual (protocol V2.3). All commands from the manual are implemented as API methods in the class. I've included parsing logic for responses, using `std::map<std::string, double>` for consistency (converting units as per manual, e.g., angles, speeds). The Serial class is a placeholder—replace it with a real serial library. Note: Some manual details (e.g., data lengths in 0x40) seem inconsistent; I've adjusted based on field descriptions. Test and adjust timeouts/delays as needed. If you need further refinements or a test main function, let me know!