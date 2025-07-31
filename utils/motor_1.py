# motor.py
import serial  # 导入串口通信库
import crcmod  # 导入CRC校验库
import struct  # 导入数据打包解包库
import time    # 导入时间处理库

class Motor:
    """
    一个用于通过RS485协议控制电机的类，参考手册中的协议描述。
    提供每个协议命令的API方法。
    假设使用小端字节序，并采用CRC16_MODBUS校验方式。
    """

    # 定义协议中的头部字节（主机和从机）
    HEADER_HOST = 0x3E
    HEADER_SLAVE = 0x3C

    def __init__(self, port, baudrate=115200, address=0x01, timeout=1):
        """
        初始化Motor对象。
        :param port: 串口号（如'/dev/ttyUSB0'）
        :param baudrate: 波特率（默认115200）
        :param address: 设备地址（默认0x01）
        :param timeout: 串口超时时间（秒）
        """
        self.ser = serial.Serial(port, baudrate, timeout=timeout)  # 打开串口
        self.address = address  # 设备地址
        self.packet_seq = 0  # 包序号，用于区分不同包
        # 创建CRC16_MODBUS校验函数
        self.crc16 = crcmod.predefined.mkCrcFun('modbus')  

    def _next_seq(self):
        """
        获取下一个包的序列号，范围0-255循环。
        """
        self.packet_seq = (self.packet_seq + 1) % 0x100
        return self.packet_seq

    def _build_packet(self, cmd, data=b''):
        """
        构建完整的协议包。
        :param cmd: 命令字节
        :param data: 附加数据（字节串）
        :return: 完整的发送包（字节串）
        """
        seq = self._next_seq()
        packet_len = len(data)
        # 构造包头：头部、序列号、设备地址、命令、数据长度
        header = struct.pack('<BBBBB', self.HEADER_HOST, seq, self.address, cmd, packet_len)
        full_packet = header + data
        # 计算CRC
        crc = self.crc16(full_packet)
        # 附加CRC（小端存储）
        return full_packet + struct.pack('<H', crc)

    def _send_and_receive(self, cmd, data=b'', expected_response_len=None):
        """
        发送命令包并接收响应。
        :param cmd: 命令字节
        :param data: 附加数据
        :param expected_response_len: 期望响应数据长度（可选）
        :return: 响应中的数据部分（字节串）
        """
        packet = self._build_packet(cmd, data)
        self.ser.write(packet)  # 发送数据包
        time.sleep(0.01)  # 短暂等待对方响应

        response = self.ser.read(1024)  # 读取响应（最大1024字节）
        if not response:
            raise ValueError("未收到来自电机的响应")  # 无响应

        # 解析响应包头
        if len(response) < 7:
            raise ValueError("响应过短，无法解析")
        header, seq, addr, rcmd, rlen = struct.unpack('<BBBBB', response[:5])
        # 校验头部
        if header != self.HEADER_SLAVE or addr != self.address or rcmd != cmd:
            raise ValueError("响应头部不匹配")
        data_end = 5 + rlen
        if len(response) < data_end + 2:
            raise ValueError("响应数据长度不足")
        rdata = response[5:data_end]
        crc_received = struct.unpack('<H', response[data_end:data_end+2])[0]
        crc_calculated = self.crc16(response[:data_end])
        if crc_received != crc_calculated:
            raise ValueError("CRC校验不通过")
        if expected_response_len is not None and len(rdata) != expected_response_len:
            raise ValueError(f"响应数据长度不符：预期{expected_response_len}，实际{len(rdata)}")
        return rdata

    # 系统命令相关方法

    def get_device_info(self):
        """命令0x0A：获取电机型号、软件/硬件版本等信息"""
        data = self._send_and_receive(0x0A, expected_response_len=0x14)
        model = struct.unpack('<H', data[0:2])[0]
        hw_version = data[2]
        hw_config = data[3]
        sw_version = struct.unpack('<H', data[4:6])[0]
        mcu_id = data[6:18]
        rs485_ver = data[18]
        can_ver = data[19]
        return {
            'model': model,
            'hw_version': hw_version,
            'hw_config': hw_config,
            'sw_version': sw_version,
            'mcu_id': mcu_id,
            'rs485_version': rs485_ver,
            'can_version': can_ver
        }

    def read_system_data(self):
        """命令0x0B：读取实时系统数据"""
        data = self._send_and_receive(0x0B, expected_response_len=0x0D)
        single_turn_angle = struct.unpack('<H', data[0:2])[0] * (360 / 16384)
        multi_turn_angle = struct.unpack('<i', data[2:6])[0] * (360 / 16384)
        speed = struct.unpack('<h', data[6:8])[0] * 0.1
        voltage = data[8] * 0.2
        current = data[9] * 0.03
        temperature = data[10] * 0.4
        fault_code = data[11]
        run_state = data[12]
        return {
            'single_turn_angle': single_turn_angle,
            'multi_turn_angle': multi_turn_angle,
            'speed': speed,
            'voltage': voltage,
            'current': current,
            'temperature': temperature,
            'fault_code': fault_code,
            'run_state': run_state
        }

    def read_system_params(self):
        """命令0x0C：读取存储的系统参数"""
        data = self._send_and_receive(0x0C, expected_response_len=0x1A)
        dev_addr = data[0]
        current_threshold = data[1] * 0.03
        voltage_threshold = data[2] * 0.2
        baudrates = data[3]  # 低4位为RS485波特率，高4位为CAN波特率
        pos_kp = struct.unpack('<f', data[4:8])[0]
        pos_target_speed = struct.unpack('<f', data[8:12])[0] * 0.1
        speed_kp = struct.unpack('<f', data[12:16])[0]
        speed_ki = struct.unpack('<f', data[16:20])[0]
        reserved = struct.unpack('<f', data[20:24])[0]
        speed_filter = data[24] / 100
        power_percent = data[25]
        return {
            'device_address': dev_addr,
            'current_threshold': current_threshold,
            'voltage_threshold': voltage_threshold,
            'baudrates': baudrates,
            'position_kp': pos_kp,
            'position_target_speed': pos_target_speed,
            'speed_kp': speed_kp,
            'speed_ki': speed_ki,
            'reserved': reserved,
            'speed_filter': speed_filter,
            'power_percent': power_percent
        }

    def write_system_params_temp(self, params):
        """命令0x0D：写入临时系统参数（不存储）"""
        data = self._pack_system_params(params)
        response = self._send_and_receive(0x0D, data, expected_response_len=0x1A)
        return self._parse_system_params(response)  # 返回相应包的内容，格式同0x0C

    def save_system_params(self, params):
        """命令0x0E：保存系统参数到存储（重启后生效）"""
        data = self._pack_system_params(params)
        response = self._send_and_receive(0x0E, data, expected_response_len=0x1A)
        return self._parse_system_params(response)

    def _pack_system_params(self, params):
        """
        打包系统参数到字节串。
        :param params: 参数字典
        :return: 字节串
        """
        dev_addr = params.get('device_address', self.address)
        current_threshold = int(params['current_threshold'] / 0.03)
        voltage_threshold = int(params['voltage_threshold'] / 0.2)
        baudrates = params['baudrates']
        pos_kp = struct.pack('<f', params['position_kp'])
        pos_target_speed = struct.pack('<f', params['position_target_speed'] / 0.1)
        speed_kp = struct.pack('<f', params['speed_kp'])
        speed_ki = struct.pack('<f', params['speed_ki'])
        reserved = struct.pack('<f', params.get('reserved', 0.0))
        speed_filter = int(params['speed_filter'] * 100)
        power_percent = params['power_percent']
        return (struct.pack('<BBBB', dev_addr, current_threshold, voltage_threshold, baudrates) +
                pos_kp + pos_target_speed + speed_kp + speed_ki + reserved +
                struct.pack('<BB', speed_filter, power_percent))

    def _parse_system_params(self, data):
        """
        解析系统参数响应包内容。
        :param data: 字节串
        :return: 参数字典
        """
        dev_addr = data[0]
        current_threshold = data[1] * 0.03
        voltage_threshold = data[2] * 0.2
        baudrates = data[3]
        pos_kp = struct.unpack('<f', data[4:8])[0]
        pos_target_speed = struct.unpack('<f', data[8:12])[0] * 0.1
        speed_kp = struct.unpack('<f', data[12:16])[0]
        speed_ki = struct.unpack('<f', data[16:20])[0]
        reserved = struct.unpack('<f', data[20:24])[0]
        speed_filter = data[24] / 100
        power_percent = data[25]
        return {
            'device_address': dev_addr,
            'current_threshold': current_threshold,
            'voltage_threshold': voltage_threshold,
            'baudrates': baudrates,
            'position_kp': pos_kp,
            'position_target_speed': pos_target_speed,
            'speed_kp': speed_kp,
            'speed_ki': speed_ki,
            'reserved': reserved,
            'speed_filter': speed_filter,
            'power_percent': power_percent
        }

    def reset_to_factory(self):
        """命令0x0F：恢复出厂参数设置"""
        response = self._send_and_receive(0x0F, expected_response_len=0x1A)
        return self._parse_system_params(response)

    # 编码器相关命令

    def calibrate_encoder(self):
        """命令0x20：校准编码器"""
        self._send_and_receive(0x20)  # 响应与请求类似

    def set_current_position_as_origin(self):
        """命令0x21：将当前位置设为原点"""
        data = self._send_and_receive(0x21, expected_response_len=0x03)
        raw_angle = struct.unpack('<H', data[0:2])[0]
        success = data[2] == 0x01
        return {'raw_angle': raw_angle, 'success': success}

    def read_encoder_data(self):
        """命令0x2F：读取编码器角度和速度"""
        data = self._send_and_receive(0x2F, expected_response_len=0x08)
        single_turn = struct.unpack('<H', data[0:2])[0] * (360 / 16384)
        multi_turn = struct.unpack('<i', data[2:6])[0] * (360 / 16384)
        speed = struct.unpack('<h', data[6:8])[0] * 0.1
        return {'single_turn_angle': single_turn, 'multi_turn_angle': multi_turn, 'speed': speed}

    # 电机状态相关命令

    def read_motor_status(self):
        """命令0x40：读取电机状态（电压、电流、温度、故障码）"""
        data = self._send_and_receive(0x40, expected_response_len=0x05)
        voltage = data[0] * 0.2
        current = data[1] * 0.03
        temperature = data[2] * 0.4
        fault_code = data[3]
        run_state = data[4]
        return {
            'voltage': voltage,
            'current': current,
            'temperature': temperature,
            'fault_code': fault_code,
            'run_state': run_state
        }

    def clear_faults(self):
        """命令0x41：清除故障"""
        response = self._send_and_receive(0x41, expected_response_len=0x05)
        return self.read_motor_status()  # 状态与0x40返回格式相同

    # 电机控制命令

    def shutdown_motor(self):
        """命令0x50：关闭电机"""
        response = self._send_and_receive(0x50, expected_response_len=0x08)
        return self._parse_encoder_data(response)  # 和返回编码器数据相同

    def return_to_origin_multi_turn(self):
        """命令0x51：返回原点（多转角度方式）"""
        response = self._send_and_receive(0x51, expected_response_len=0x08)
        return self._parse_encoder_data(response)

    def return_to_origin_shortest(self):
        """命令0x52：返回原点（最短路径）"""
        response = self._send_and_receive(0x52, expected_response_len=0x08)
        return self._parse_encoder_data(response)

    def open_loop_control(self, power):
        """命令0x53：开环控制（-32768到32767）"""
        data = struct.pack('<h', power)
        response = self._send_and_receive(0x53, data, expected_response_len=0x08)
        return self._parse_encoder_data(response)

    def speed_closed_loop(self, target_speed):
        """命令0x54：速度闭环控制（-32768到32767，单位0.1 RPM）"""
        data = struct.pack('<h', target_speed)
        response = self._send_and_receive(0x54, data, expected_response_len=0x08)
        return self._parse_encoder_data(response)

    def absolute_position_control(self, target_position,angle:bool=True):
        """命令0x55：绝对位置控制（uint32计数值，单转16384)"""
        if angle:
            target_position = int(target_position / (360 / 16384))
        data = struct.pack('<I', target_position)
        response = self._send_and_receive(0x55, data, expected_response_len=0x08)
        return self._parse_encoder_data(response)

    def relative_position_control(self, relative_position,angle:bool=True):
        """命令0x56：相对位置控制（int16计数值，单转16384）"""
        if angle:
            relative_position = int(relative_position / (360 / 16384))
        data = struct.pack('<h', relative_position)
        response = self._send_and_receive(0x56, data, expected_response_len=0x08)
        return self._parse_encoder_data(response)

    def position_target_speed(self, read_only=True, target_speed=None):
        """命令0x57：读取或设置位置闭环目标速度（单位：*0.1 RPM）"""
        if read_only:
            flag = 0x00
            speed_data = struct.pack('<h', 0)  # 任意值，仅为了占位
        else:
            flag = 0x01
            speed_data = struct.pack('<h', target_speed)
        data = struct.pack('<B', flag) + speed_data
        response = self._send_and_receive(0x57, data, expected_response_len=0x02)
        speed = struct.unpack('<h', response)[0] * 0.1
        return {'target_speed': speed}

    def _parse_encoder_data(self, data):
        """
        解析编码器返回数据（封装成字典）
        :param data: 字节串
        :return: 包含角度和速度的字典
        """
        single_turn = struct.unpack('<H', data[0:2])[0] * (360 / 16384)
        multi_turn = struct.unpack('<i', data[2:6])[0] * (360 / 16384)
        speed = struct.unpack('<h', data[6:8])[0] * 0.1
        return {'single_turn_angle': single_turn, 'multi_turn_angle': multi_turn, 'speed': speed}

    def close(self):
        """关闭串口连接"""
        self.ser.close()
