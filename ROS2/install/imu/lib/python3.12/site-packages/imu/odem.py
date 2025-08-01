import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
import numpy as np
from scipy.spatial.transform import Rotation as R 

class PosePublisher(Node):
    def __init__(self):
        super().__init__('pose_publisher')
        self.publisher_ = self.create_publisher(PoseStamped, 'robot_pose', 10)
        self.sub = self.create_subscription( Imu, '/imu', self.pose_cmd_callback, 10)

        self.position = np.array([0.0, 0.0, 0.0])  # 位置
        self.orientation = np.array([0.0, 0.0, 0.0, 1.0])  # 初始四元数
        self.linear_velocity = np.array([0.0, 0.0, 0.0])  # 线速度
        self.angular_velocity = np.array([0.0, 0.0, 0.0])  # 角速度
        self.previous_time = self.get_clock().now()
        self.t=0
        self.dt=0.01

    def pose_cmd_callback(self, msg):
        current_time = self.get_clock().now()
        # dt = (current_time - self.previous_time).nanoseconds * 1e-9
        self.previous_time = current_time

        # 获取加速度和四元数
        acceleration = np.array([msg.linear_acceleration.x,
                                 msg.linear_acceleration.y,
                                 0.0])
        quat = np.array([msg.orientation.x, 
                         msg.orientation.y, 
                         msg.orientation.z, 
                         msg.orientation.w])

        # 更新姿态
        self.orientation = quat  # 直接使用IMU中的四元数

        # 将加速度从机体坐标系转换到世界坐标系
        linear_accel_world = self.rotate_vector(acceleration, quat)

        # 更新线速度和位置
        self.linear_velocity += linear_accel_world * self.dt
        self.position += self.linear_velocity * self.dt

        self.get_logger().info(f'Position: {self.position}, Orientation: {self.orientation}')
        #tong



        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'laser_link'   # 可以根据需要调整

        # 设置位姿
        pose_msg.pose.position.x = self.position[0]  # 例如 x=0.0
        pose_msg.pose.position.y = self.position[1]  # 例如 y=0.0
        pose_msg.pose.position.z = self.position[2]  # 例如 z=0.0

        pose_msg.pose.orientation.w = msg.orientation.w  # 四元数的w
        pose_msg.pose.orientation.x = msg.orientation.x  # 四元数的x
        pose_msg.pose.orientation.y = msg.orientation.y  # 四元数的y
        pose_msg.pose.orientation.z = msg.orientation.z  # 四元数的z

        self.publisher_.publish(pose_msg)


    def rotate_vector(self, vector, quat):
        """ 使用四元数旋转向量 """
        q = R.from_quat(quat)
        return q.apply(vector)
      

def main(args=None):
    rclpy.init(args=args)
    pose_publisher = PosePublisher()
    rclpy.spin(pose_publisher)
    pose_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
    
  
