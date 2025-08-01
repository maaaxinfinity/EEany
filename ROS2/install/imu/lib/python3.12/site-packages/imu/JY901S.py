import time
import datetime
import platform
import struct
import lib.device_model as deviceModel
from lib.data_processor.roles.jy901s_dataProcessor import JY901SDataProcessor
from lib.protocol_resolver.roles.wit_protocol_resolver import WitProtocolResolver
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
import math
from geometry_msgs.msg import Quaternion



class ImuPublisher(Node):
    def __init__(self):
        super().__init__('imu_publisher')
        self.publisher_ = self.create_publisher(Imu, '/imu', 10)
        self.last_accX =0.0
        self.last_accY =0.0
        self.last_accZ =0.0
        self.last_gyroX =0.0
        self.last_gyroY =0.0
        self.last_gyroZ =0.0
        self.last_angleX =0.0
        self.last_angleY =0.0
        self.last_angleZ =0.0
 
        


welcome = """
欢迎使用维特智能示例程序    Welcome to the Wit-Motoin sample program
"""

def readConfig(device):
    """
    读取配置信息示例    Example of reading configuration information
    :param device: 设备模型 Device model
    :return:
    """
    tVals = device.readReg(0x02,3)  #读取数据内容、回传速率、通讯速率   Read data content, return rate, communication rate
    if (len(tVals)>0):
        print("返回结果：" + str(tVals))
    else:
        print("无返回")
    tVals = device.readReg(0x23,2)  #读取安装方向、算法  Read the installation direction and algorithm
    if (len(tVals)>0):
        print("返回结果：" + str(tVals))
    else:
        print("无返回")

def setConfig(device):
    """
    设置配置信息示例    Example setting configuration information
    :param device: 设备模型 Device model
    :return:
    """
    device.unlock()                # 解锁 unlock
    time.sleep(0.1)                # 休眠100毫秒    Sleep 100ms
    device.writeReg(0x03, 9)       # 设置回传速率为10HZ    Set the transmission back rate to 10HZ
    time.sleep(0.1)                # 休眠100毫秒    Sleep 100ms
    device.writeReg(0x23, 0)       # 设置安装方向:水平、垂直   Set the installation direction: horizontal and vertical
    time.sleep(0.1)                # 休眠100毫秒    Sleep 100ms
    device.writeReg(0x24, 0)       # 设置安装方向:九轴、六轴   Set the installation direction: nine axis, six axis
    time.sleep(0.1)                # 休眠100毫秒    Sleep 100ms
    device.save()                  # 保存 Save

def AccelerationCalibration(device):
    """
    加计校准    Acceleration calibration
    :param device: 设备模型 Device model
    :return:
    """
    device.AccelerationCalibration()                 # Acceleration calibration
    print("加计校准结束")

def FiledCalibration(device):
    """
    磁场校准    Magnetic field calibration
    :param device: 设备模型 Device model
    :return:
    """
    device.BeginFiledCalibration()                   # 开始磁场校准   Starting field calibration
    if input("请分别绕XYZ轴慢速转动一圈，三轴转圈完成后，结束校准（Y/N)？").lower()=="y":
        device.EndFiledCalibration()                 # 结束磁场校准   End field calibration
        print("结束磁场校准")


def euler_to_quaternion(roll, pitch, yaw):
        """
        将欧拉角转换为四元数。
        roll: 横滚角
        pitch: 俯仰角
        yaw: 偏航角
        """
        qx = math.sin(roll / 2) * math.cos(pitch / 2) * math.cos(yaw / 2) - math.cos(roll / 2) * math.sin(pitch / 2) * math.sin(yaw / 2)
        qy = math.cos(roll / 2) * math.sin(pitch / 2) * math.cos(yaw / 2) + math.sin(roll / 2) * math.cos(pitch / 2) * math.sin(yaw / 2)
        qz = math.cos(roll / 2) * math.cos(pitch / 2) * math.sin(yaw / 2) - math.sin(roll / 2) * math.sin(pitch / 2) * math.cos(yaw / 2)
        qw = math.cos(roll / 2) * math.cos(pitch / 2) * math.cos(yaw / 2) + math.sin(roll / 2) * math.sin(pitch / 2) * math.sin(yaw / 2)
        
        return [qx, qy, qz, qw]


def onUpdate(deviceModel):
    """
    数据更新事件  Data update event
    :param deviceModel: 设备模型    Device model
    :return:
    """
    accX = float(deviceModel.getDeviceData("accX"))
    accY = float(deviceModel.getDeviceData("accY"))
    accZ = float(deviceModel.getDeviceData("accZ"))
    gyroX = float(deviceModel.getDeviceData("gyroX"))
    gyroY = float(deviceModel.getDeviceData("gyroY"))
    gyroZ = float(deviceModel.getDeviceData("gyroZ"))
    angleX = float(deviceModel.getDeviceData("angleX"))
    angleY = float(deviceModel.getDeviceData("angleY"))
    angleZ = float(deviceModel.getDeviceData("angleZ"))
    
    
    
    imu_msg = Imu()

    # 填充 header
    imu_msg.header = Header()
    imu_msg.header.stamp = node.get_clock().now().to_msg()
    imu_msg.header.frame_id = 'laser_link' 
    
            # 加速度 (单位通常是 m/s^2)
    imu_msg.linear_acceleration.x = -accX
    imu_msg.linear_acceleration.y = -accY
    imu_msg.linear_acceleration.z = accZ-0.99
    
    if abs(accX)<0.01:
        imu_msg.linear_acceleration.x = 0.0
    if abs(accY)<0.01:
        imu_msg.linear_acceleration.y = 0.0


    # 角速度 (单位是 rad/s)
    imu_msg.angular_velocity.x =-gyroX
    imu_msg.angular_velocity.y = -gyroY
    imu_msg.angular_velocity.z = gyroZ
    

    # 角度转换为四元数
    roll = math.radians(angleX)   # 横滚角 (roll)
    pitch = math.radians(angleY)  # 俯仰角 (pitch)
    yaw = math.radians(angleZ)   # 偏航角 (yaw)

    q = euler_to_quaternion(roll, pitch, yaw)
    imu_msg.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
    
    
    imu_msg.linear_acceleration_covariance = [0.0, 0.00, 0.00, 0.00, 0.0, 0.00, 0.00, 0.00, 0.0]

    imu_msg.angular_velocity_covariance = [0.0, 0.00, 0.00, 0.00, 0.0, 0.00, 0.00, 0.00, 0.0]

    imu_msg.orientation_covariance = [0.0,  0.0, 0.0, 0.00  , 0.0, 0.0, 0.0, 0.0 , 0.0]
    
    node.publisher_.publish(imu_msg)
    
    
    
    # node.get_logger().info(
    #                     f'加速度 : {imu_msg.linear_acceleration}, '
    #                     f'角速度: {imu_msg.angular_velocity}, '
    #                     f'四元数: {imu_msg.orientation}'
    #                     )

    
    print(
        #   " 温度:" + str(deviceModel.getDeviceData("temperature"))
        #  , " 加速度：" + str(deviceModel.getDeviceData("accX")) +","+  str(deviceModel.getDeviceData("accY")) +","+ str(deviceModel.getDeviceData("accZ"))
        #  ,  " 角速度:" + str(deviceModel.getDeviceData("gyroX")) +","+ str(deviceModel.getDeviceData("gyroY")) +","+ str(deviceModel.getDeviceData("gyroZ"))
        " 角度:" + str(deviceModel.getDeviceData("angleX")) +","+ str(deviceModel.getDeviceData("angleY")) +","+ str(deviceModel.getDeviceData("angleZ"))
        # , " 磁场:" + str(deviceModel.getDeviceData("magX")) +","+ str(deviceModel.getDeviceData("magY"))+","+ str(deviceModel.getDeviceData("magZ"))       
          )

def startRecord():
    """
    开始记录数据  Start recording data
    :return:
    """
    global _writeF
    global _IsWriteF
    _writeF = open(str(datetime.datetime.now().strftime('%Y%m%d%H%M%S')) + ".txt", "w")    #新建一个文件
    _IsWriteF = True                                                                        #标记写入标识
    Tempstr = "Chiptime"
    Tempstr +=  "\tax(g)\tay(g)\taz(g)"
    Tempstr += "\twx(deg/s)\twy(deg/s)\twz(deg/s)"
    Tempstr += "\tAngleX(deg)\tAngleY(deg)\tAngleZ(deg)"
    Tempstr += "\tT(°)"
    Tempstr += "\tmagx\tmagy\tmagz"
    Tempstr += "\tlon\tlat"
    Tempstr += "\tYaw\tSpeed"
    Tempstr += "\tq1\tq2\tq3\tq4"
    Tempstr += "\r\n"
    _writeF.write(Tempstr)
    print("开始记录数据")

def endRecord():
    """
    结束记录数据  End record data
    :return:
    """
    global _writeF
    global _IsWriteF
    _IsWriteF = False             # 标记不可写入标识    Tag cannot write the identity
    _writeF.close()               #关闭文件 Close file
    print("结束记录数据")


def main():
    global node
    rclpy.init(args=None)
    node= ImuPublisher()
    print(welcome)
    """
    初始化一个设备模型   Initialize a device model
    """
    device = deviceModel.DeviceModel(
        "我的JY901",
        WitProtocolResolver(),
        JY901SDataProcessor(),
        "51_0"
    )
    if (platform.system().lower() == 'linux'):
        device.serialConfig.portName = "/dev/ttyUSB1"   #设置串口   Set serial port
    else:
        device.serialConfig.portName = "COM17"          #设置串口   Set serial port
    device.serialConfig.baud = 9600                     #设置波特率  Set baud rate
    device.openDevice()
    setConfig(device)#打开串口   Open serial port
    readConfig(device)                                  #读取配置信息 Read configuration information
    AccelerationCalibration(device)                     #加计校准 Acceleration calibration
    device.dataProcessor.onVarChanged.append(onUpdate)  #数据更新事件 Data update event
    input()
    device.closeDevice()
    endRecord()
    rclpy.spin(node) # 保持节点运行，检测是否收到退出指令（Ctrl+C）#结束记录数据 End record data
    rclpy.shutdown() # 关闭rclpy


if __name__ == '__main__':
    
    main()
    