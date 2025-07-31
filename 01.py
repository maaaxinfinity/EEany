

import time
from utils import *  # 假设motor.py在同一目录下导入Motor类

def main():
    roll = 0
    pich = 0
    yaw = 0
    imu = WitIMU(port='/dev/ttyUSB1', baudrate=9600)
    m_x = RS485Controller('/dev/ttyUSB0')
    imu.unlock()
    print("设备已解锁")
    # 设置输出内容: 加速度、角速度和角度
    imu.set_output_content(acc=True, gyro=True, angle=True)
    print("已设置输出内容")
    imu.set_output_rate(0x06)  # 0x06 = 10Hz
    print("已设置输出速率: 10Hz")
    time.sleep(0.5)
    try:
        while True:
            satr_time = time.time() 
            data_type, data = imu.read_data()

            if data_type == imu.TYPE_ANGLE:
                roll = data['roll']
                pich = data['pitch']
                yaw = data['yaw']
            else:
                continue
            
            # print(f"roll:{roll:.2f}° pitch:{pich:.2f}° yaw:{yaw:.2f}°")
            # print(m_data)
            # # out = PD_control(m_data,target_position=roll)
            # m_x.position_control(address=0x01, position=roll, mode='absolute')
            print(roll)
            time.sleep(0.01)
            # print(f"输出:{out:.2f}")


        
    except ValueError as e:
        print(f"发生错误: {e} (检查连接、地址或CRC校验)")
    finally:
        m_x.motor_stop(address=0x01)
        print("串口连接已关闭")

if __name__ == "__main__":
    main()
