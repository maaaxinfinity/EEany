import serial
import struct
import crcmod
from typing import Optional, Dict, Union
import time
class RS485Controller:
    def __init__(self, port: str, baudrate: int = 115200):
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1
        )
        self.packet_counter = 0  # 包序号计数器

    def _calc_crc(self, data: bytes) -> bytes:
        """计算MODBUS CRC16校验码"""
        crc16 = crcmod.mkCrcFun(0x18005, rev=True, initCrc=0xFFFF, xorOut=0x0000)
        crc = crc16(data)
        return struct.pack('<H', crc)

    def _send_command(self, address: int, cmd: int, data: bytes = b'') -> Optional[bytes]:
        """发送命令并接收响应核心方法"""
        # 构建请求报文
        header = b'\x3E'
        pkt_num = self.packet_counter.to_bytes(1, 'little')
        payload = header + pkt_num + bytes([address, cmd, len(data)]) + data
        crc = self._calc_crc(payload)
        full_packet = payload + crc

        # 发送数据
        self.ser.write(full_packet)
        self.packet_counter = (self.packet_counter + 1) % 256

        # 接收响应
        response = self.ser.read(64)  # 适当调整缓冲区大小
        if len(response) < 6:  # 最小响应长度检查
            return None

        # 验证CRC
        received_crc = response[-2:]
        calculated_crc = self._calc_crc(response[:-2])
        if received_crc != calculated_crc:
            raise ValueError("CRC校验失败")

        return response

    # ----------------- 系统类命令 -----------------
    def get_device_info(self, address: int) -> Dict:
        """0x0A - 获取设备信息"""
        resp = self._send_command(address, 0x0A)
        if not resp or resp[0] != 0x3C:
            raise RuntimeError("无效响应")

        data = resp[5:-2]  # 去除协议头、CRC等
        return {
            'motor_model': struct.unpack('<H', data[0:2])[0],
            'hw_version': f"{(data[2] >> 5)}.{(data[2] & 0x1F)}",
            'hw_config': {
                'address_configurable': bool(data[3] & 0x01),
                'can_support': bool(data[3] & 0x02)
            },
            'sw_version': struct.unpack('<H', data[4:6])[0],
            'mcu_id': data[6:18].hex(),
            'rs485_ver': f"{(data[18] >> 4)}.{data[18] & 0x0F}",
            'can_ver': f"{(data[19] >> 4)}.{data[19] & 0x0F}"
        }

    # ----------------- 实时数据命令 -----------------
    def read_realtime_data(self, address: int) -> Dict:
        """0x0B - 读取实时数据"""
        resp = self._send_command(address, 0x0B)
        data = resp[5:-2]
        return {
            'single_angle': struct.unpack('<H', data[0:2])[0] * (360/16384),
            'multi_angle': struct.unpack('<i', data[2:6])[0] * (360/16384),
            'speed': struct.unpack('<h', data[6:8])[0] * 0.1,
            'voltage': data[8] * 0.2,
            'current': data[9] * 0.03,
            'temperature': data[10] * 0.4,
            'fault_code': data[11],
            'status': data[12]
        }

    # ----------------- 控制类命令 -----------------
    def motor_stop(self, address: int):
        """0x50 - 关闭电机"""
        self._send_command(address, 0x50)

    def speed_control(self, address: int, rpm: float):
        """0x54 - 速度闭环控制"""
        speed_val = int(rpm * 10)
        data = struct.pack('<h', speed_val)
        self._send_command(address, 0x54, data)

    def position_control(self, address: int, position: Union[int, float], 
                        mode: str = 'absolute', speed: Optional[float] = None):
        """
        位置闭环控制
        :param mode: 'absolute'(0x55) 或 'relative'(0x56)
        """
        if mode == 'absolute':
            cmd = 0x55
            position_val = int(position * (16384/360))
            # Handle negative angles by converting to positive equivalent
            if position_val < 0:
                position_val = 0xFFFFFFFF + position_val + 1
            data = struct.pack('<I', position_val)
        else:
            cmd = 0x56
            position_val = int(position * (16384/360))
            data = struct.pack('<h', position_val)

        if speed is not None:
            self.set_position_speed(address, speed)
        
        self._send_command(address, cmd, data)

    def set_position_speed(self, address: int, speed: float):
        """0x57 - 配置位置模式速度"""
        speed_val = int(speed * 10)
        data = b'\x01' + struct.pack('<H', speed_val)  # 0x01表示写入
        self._send_command(address, 0x57, data)

    # ----------------- 编码器命令 -----------------
    def set_encoder_origin(self, address: int):
        """0x21 - 设置编码器原点"""
        self._send_command(address, 0x21)

    def read_encoder_data(self, address: int) -> Dict:
        """0x2F - 读取编码器数据"""
        resp = self._send_command(address, 0x2F)
        data = resp[5:-2]
        return {
            'single_angle': struct.unpack('<H', data[0:2])[0] * (360/16384),
            'multi_angle': struct.unpack('<i', data[2:6])[0] * (360/16384),
            'speed': struct.unpack('<h', data[6:8])[0] * 0.1
        }

    # ----------------- 系统配置命令 -----------------
    def restore_factory(self, address: int):
        """0x0F - 恢复出厂设置"""
        self._send_command(address, 0x0F)

    def save_parameters(self, address: int):
        """0x0E - 保存参数到Flash"""
        self._send_command(address, 0x0E)
# 使用示例
if __name__ == "__main__":
    
    controller = RS485Controller('/dev/ttyUSB0')
    
    # 获取设备信息
    # info = controller.get_device_info(0x01)
    # print(f"设备信息: {info}")
    
    # 读取实时数据speed_control
    controller.set_encoder_origin(0x01)
    controller.set_encoder_origin(0x02)

    # print(f"当前速度: {realtime['speed']} RPM")
    
    # 位置控制
    controller.speed_control(address=0x01,rpm=0.0)
    controller.speed_control(address=0x02,rpm=0)
    star_time = time.time()
    controller.read_encoder_data(0x01)
    end_time = time.time()
    print(end_time-star_time)