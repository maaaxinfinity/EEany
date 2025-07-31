from utils import *  # 修正拼写
import time
import threading
import queue


q_y = queue.Queue()
q_x = queue.Queue()
q_imu = queue.Queue()

imu = WitIMU(port='/dev/ttyUSB1', baudrate=9600)
motor = RS485Controller('/dev/ttyUSB0')

# roll_bais = 0
# pitch_bais = 0
# yaw_bais = 0


def XY_control(motor: RS485Controller, hz: int = 100):
    x = 0
    while True:
        if not q_imu.empty():
            start_time = time.time()
            while not q_imu.empty():
                data = q_imu.get()
            motor.position_control(address=0x01, position=data['yaw'], mode='absolute')
            motor.position_control(address=0x02, position=data['roll'], mode='absolute')
            end_time = time.time()
            # sleep_time = 1/hz - (end_time - start_time)
            # time.sleep(max(0.005, sleep_time))


def data_set(imu: WitIMU, hz: int = 500):
    try:
        imu.unlock()
        print("设备已解锁")
        # 设置输出内容: 加速度、角速度和角度
        imu.set_output_content(acc=True, gyro=True, angle=True)
        print("已设置输出内容")
        imu.set_output_rate(0x0)  # 0x06 = 10Hz
        print("已设置输出速率: 10Hz")
        time.sleep(0.5)
    except Exception as e:  # 添加了具体的异常类型
        print(f"配置失败: {e}")

    # 添加异常处理
    while True:
        data_type, data = imu.read_data()
        num = q_imu.qsize()
        if num > 20:  # 限制队列长度
            while not q_imu.empty():
                q_imu.get()
        if data_type == imu.TYPE_ANGLE:
            q_imu.put({'roll': data['roll'], 'pitch': data['pitch'], 'yaw': data['yaw']})
            print(f"角度: Roll={data['roll']:.2f}°, Pitch={data['pitch']:.2f}°, Yaw={data['yaw']:.2f}°")  # 修正了格式化字符串的错误



def main():

    try:
        t1 = threading.Thread(target=XY_control, args=(motor, 10))
        t2 = threading.Thread(target=data_set,args=(imu, 500))  # 修正了参数传递方式
        t2.start()
        t1.start()
        t1.join()
        t2.join()
    except KeyboardInterrupt:
        print("程序终止")

if __name__ == "__main__":
    main()
