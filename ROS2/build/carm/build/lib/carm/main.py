
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import numpy as np
import traceback
import threading

# Import custom utility functions
from utils.Black_dected import black_region_detection, zoom_and_smooth_region
from utils.minAera_filter import min_area_filter
from utils.Polygon import approximate_contour_to_rectangle, draw_corners, get_most_rectangular_contour
from utils.lbvs import calculate_interaction_matrix, draw_simple_coordinate_axes, epnp_calculate_pose, ibvs_control_law, world_corners


class VisualServoingNode(Node):
    def __init__(self):
        super().__init__('visual_servoing_node')

        # 定义参数 --- 相机内参矩阵和畸变系数
        self.declare_parameter('intrinsics_matrix', [1.02270237e+03, 0.00000000e+00, 9.98744363e+02,
                                                0.00000000e+00, 1.02660068e+03, 5.39934150e+02,
                                                0.00000000e+00, 0.00000000e+00, 1.00000000e+00])
        self.declare_parameter('distortion_coeffs', [0.15463824, -0.39018244, 0.00528446, 0.00863767, 0.38494542])
        
        # 定义相机端口 "/dev/video0"
        self.declare_parameter('camera_port', "/dev/video0")
        self.declare_parameter('image_width', 1920)
        self.declare_parameter('image_height', 1080)
        # 30帧数/秒
        self.declare_parameter('frame_rate', 30)
        
        # 读取参数  并且转换为 numpy 数组
        # =====================================================================
        # FIX: Reshape the 1D array of 9 elements into a 3x3 matrix
        self.intrinsics_matrix = np.array(self.get_parameter('intrinsics_matrix').value).reshape((3, 3))
        # =====================================================================
        self.distortion_coeffs = np.array(self.get_parameter('distortion_coeffs').value)
        self.camera_port = self.get_parameter('camera_port').value
        self.image_width = self.get_parameter('image_width').value
        self.image_height = self.get_parameter('image_height').value
        
        # 打印参数
        self.get_logger().info(f"Camera intrinsics matrix:\n{self.intrinsics_matrix}")
        self.get_logger().info(f"Camera distortion coefficients: {self.distortion_coeffs}")
        self.get_logger().info(f"Image width: {self.image_width}")
        self.get_logger().info(f"Image height: {self.image_height}")
        self.get_logger().info(f"Camera port: {self.camera_port}")
        
        # 创建发布者
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # 初始化追踪变量
        self.refined_corners = None
        self.tracking_mode = False
        
        # 定义参数 --- 
        try:
            task = threading.Thread(target=self.run)
            task.start()
        except Exception as e:
            self.get_logger().error(f"Error starting thread: {e}")
            traceback.print_exc()
        
    def run(self):
        # 相机初始化
        camere = cv2.VideoCapture(self.camera_port)
        if not camere.isOpened():
            self.get_logger().error(f"Could not open camera at port: {self.camera_port}")
            return
            
        # 设置分辨率
        camere.set(cv2.CAP_PROP_FRAME_WIDTH, self.image_width)
        camere.set(cv2.CAP_PROP_FRAME_HEIGHT, self.image_height)
        camere.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))

        # 设置帧率为30 fps
        camere.set(cv2.CAP_PROP_FPS, 30.0)
        
        while rclpy.ok(): # Loop until ROS is shut down
            # 读取图像
            ret, frame = camere.read()
            if not ret:
                self.get_logger().warn("Failed to grab frame from camera. Retrying...")
                continue
            
            frame = cv2.rotate(frame, cv2.ROTATE_180)
            frame_copy = frame.copy()

            # 将彩色图像转换为灰度图像
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            _, gray = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

            # 创建彩色图像用于绘制轮廓
            contour_image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

            # 应用黑色区域检测
            binary_mask = black_region_detection(gray)

            # 追踪逻辑
            if self.tracking_mode and self.refined_corners is not None:
                # 追踪模式：先进行快速粗略检测更新角点位置，再进行精确缩放检测
                # 1. 快速粗略检测：使用上一次的refined_corners作为初始估计
                contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                rectangle_contours, rectangle_corners = get_most_rectangular_contour(contours, gray.shape)
                
                # 绘制角点
                if rectangle_corners is not None:
                    contour_image, rectangle_corners, center_point = draw_corners(contour_image, rectangle_corners)
                    # 将中心点转换到世界坐标系
                    feature_3d_world = np.array([135, 85, 0])
                    
                    if new_refined_corners is not None:
                        # 追踪成功，更新refined_corners
                        self.refined_corners = new_refined_corners
                        final_corners = self.refined_corners
                        self.get_logger().info(f"追踪模式：使用细化角点，平均像素差: {np.mean(pixel_diff):.2f}")
                    else:
                        # 缩放检测失败，但粗略检测成功
                        # 检查粗略检测的角点与上一次精确角点的差异
                        if self.refined_corners is not None:
                            corner_diff = np.linalg.norm(rectangle_corners - self.refined_corners, axis=1)
                            avg_diff = np.mean(corner_diff)
                            
                            # 计算v_c - 使用棋盘中心的像素坐标作为当前特征
                            feature_3d_world_reshaped = feature_3d_world.reshape(1, 1, 3).astype(np.float32)
                            current_pixel, _ = cv2.projectPoints(feature_3d_world_reshaped, pose, translation, self.intrinsics_matrix, self.distortion_coeffs)
                            current_pixel = current_pixel.reshape(2)
                        
                            desired_pixel = np.array([960, 540])
                            v_c, error = ibvs_control_law(current_pixel, L, desired_pixel, self.intrinsics_matrix, gain=0.2)

                            # 速度限制
                            max_linear_velocity = 0.1
                            max_angular_velocity = 0.1
                            
                            linear_velocity = v_c[:3]
                            linear_velocity_norm = np.linalg.norm(linear_velocity)
                            if linear_velocity_norm > max_linear_velocity:
                                linear_velocity = linear_velocity * max_linear_velocity / linear_velocity_norm
                            
                            angular_velocity = v_c[3:]
                            angular_velocity_norm = np.linalg.norm(angular_velocity)
                            if angular_velocity_norm > max_angular_velocity:
                                angular_velocity = angular_velocity * max_angular_velocity / angular_velocity_norm
                            
                            v_c_limited = np.concatenate([linear_velocity, angular_velocity])
                            self.get_logger().info(f"Original v_c: {v_c}")                            
                            self.get_logger().info(f"Limited v_c: {v_c_limited}")
                            self.get_logger().info(f"Error: {error}")
                            
                            # 发布控制指令
                            cmd_vel_msg = Twist()
                            cmd_vel_msg.linear.x = v_c_limited[0]
                            cmd_vel_msg.linear.y = v_c_limited[1]
                            cmd_vel_msg.linear.z = v_c_limited[2]
                            cmd_vel_msg.angular.x = 0.0 # Should be float
                            cmd_vel_msg.angular.y = v_c_limited[3]  # pitch
                            cmd_vel_msg.angular.z = v_c_limited[4]  # yaw
                            self.cmd_vel_pub.publish(cmd_vel_msg)
                            
                            # 在图像上绘制当前特征点和期望特征点
                            cv2.circle(pose_visualization, (int(current_pixel[0]), int(current_pixel[1])), 8, (0, 255, 255), -1)
                            cv2.circle(pose_visualization, (int(desired_pixel[0]), int(desired_pixel[1])), 8, (0, 0, 255), -1)
                            # cv2.putText(pose_visualization, f"Current: ({current_pixel[0]:.1f}, {current_pixel[1]:.1f})", 
                            #         (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                            # cv2.putText(pose_visualization, f"Desired: ({desired_pixel[0]}, {desired_pixel[1]})", 
                            #         (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                            # cv2.putText(pose_visualization, f"Error: ({error[0]:.4f}, {error[1]:.4f})", 
                            #         (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                            
                          #  cv2.imshow('Pose Visualization', pose_visualization)
                            cv2.waitKey(1)
                            
                    except Exception as e:
                        self.get_logger().error(f"Pose calculation error: {e}")
                        self.get_logger().error(f"Traceback: {traceback.format_exc()}")
            else:
                # 初始检测模式：进行完整的轮廓检测
                contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                rectangle_contours, rectangle_corners = get_most_rectangular_contour(contours, gray.shape)
                
                if rectangle_contours is not None:
                    # 显示矩形轮廓
                    cv2.drawContours(contour_image, [rectangle_contours], -1, (0, 255, 0), 2)
                    rectangle_corners = approximate_contour_to_rectangle(rectangle_contours)
                    zoomed_region, smoothed_region, original_corners, refined_corners, pixel_diff = zoom_and_smooth_region(binary_mask, rectangle_corners)
                    
                    if refined_corners is not None:
                        # 初始检测成功，进入追踪模式
                        self.tracking_mode = True
                        self.refined_corners = refined_corners
                        final_corners = refined_corners
                        self.get_logger().info(f"初始检测成功，进入追踪模式，平均像素差: {np.mean(pixel_diff):.2f}")
                    else:
                        final_corners = rectangle_corners
                        self.get_logger().info("初始检测失败，使用原始角点")
                else:
                    final_corners = None
                    self.get_logger().info("未检测到目标")

            # 显示追踪状态
            if self.tracking_mode:
                status_text = "MODE: TRACKING"
            else:
                status_text = "MODE: DETECTING"
            cv2.putText(contour_image, status_text, (10, 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            # 绘制角点
            if final_corners is not None:
                contour_image, final_corners, center_point = draw_corners(contour_image, final_corners)
                
                # 显示角点类型信息
                if self.tracking_mode:
                    if np.array_equal(final_corners, self.refined_corners):
                        corner_type = "REFINED"
                    else:
                        corner_type = "PREVIOUS_REFINED"
                else:
                    corner_type = "DETECTED"
                
                cv2.putText(contour_image, f"CORNERS: {corner_type}", (10, 60), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                
                # 将中心点转换到世界坐标系
                feature_3d_world = np.array([135, 90, 0])
                
                # 计算位姿和平移向量
                try:
                    # 确保角点顺序正确：左上、右上、右下、左下
                    # 重新排序角点以确保与world_corners的顺序一致
                    if final_corners is not None:
                        # 计算质心
                        center = np.mean(final_corners, axis=0)
                        
                        # 计算每个角点相对于质心的角度
                        angles = []
                        for corner in final_corners:
                            angle = np.arctan2(corner[1] - center[1], corner[0] - center[0])
                            angles.append(angle)
                        
                        # 根据角度排序（确保顺序：左上、右上、右下、左下）
                        sorted_indices = np.argsort(angles)
                        ordered_corners = final_corners[sorted_indices]
                        
                        # 角点排序完成
                        
                        pose, translation, rotation_matrix = epnp_calculate_pose(ordered_corners)
                        
                                                # 位姿估计完成
                    else:
                        pose, translation, rotation_matrix = None, None, None
                    
                    # 可视化位姿估计结果
                    if pose is not None and translation is not None:
                        pose_visualization = draw_simple_coordinate_axes(
                            frame_copy, pose, translation, axis_length=200, intrinsics_matrix=self.intrinsics_matrix
                        )

                        L = calculate_interaction_matrix(feature_3d_world, pose, translation)
                        
                        # 计算v_c - 使用棋盘中心的像素坐标作为当前特征
                        feature_3d_world_reshaped = feature_3d_world.reshape(1, 1, 3).astype(np.float32)
                        current_pixel, _ = cv2.projectPoints(feature_3d_world_reshaped, pose, translation, self.intrinsics_matrix, self.distortion_coeffs)
                        current_pixel = current_pixel.reshape(2)
                    
                        desired_pixel = np.array([960, 540])
                        v_c, error = ibvs_control_law(current_pixel, L, desired_pixel, self.intrinsics_matrix, gain=0.2)

                        # 速度限制
                        max_linear_velocity = 0.1
                        max_angular_velocity = 0.1
                        
                        linear_velocity = v_c[:3]
                        linear_velocity_norm = np.linalg.norm(linear_velocity)
                        if linear_velocity_norm > max_linear_velocity:
                            linear_velocity = linear_velocity * max_linear_velocity / linear_velocity_norm
                        
                        angular_velocity = v_c[3:]
                        angular_velocity_norm = np.linalg.norm(angular_velocity)
                        if angular_velocity_norm > max_angular_velocity:
                            angular_velocity = angular_velocity * max_angular_velocity / angular_velocity_norm
                        
                        v_c_limited = np.concatenate([linear_velocity, angular_velocity])
                        self.get_logger().info(f"Original v_c: {v_c}")                            
                        self.get_logger().info(f"Limited v_c: {v_c_limited}")
                        self.get_logger().info(f"Error: {error}")
                        
                        # 发布控制指令
                        cmd_vel_msg = Twist()
                        cmd_vel_msg.linear.x = v_c_limited[0]
                        cmd_vel_msg.linear.y = v_c_limited[1]
                        cmd_vel_msg.linear.z = v_c_limited[2]
                        cmd_vel_msg.angular.x = 0.0 # Should be float
                        cmd_vel_msg.angular.y = v_c_limited[3]  # pitch
                        cmd_vel_msg.angular.z = v_c_limited[4]  # yaw
                        self.cmd_vel_pub.publish(cmd_vel_msg)
                        
                        # 在图像上绘制当前特征点和期望特征点
                        cv2.circle(pose_visualization, (int(current_pixel[0]), int(current_pixel[1])), 8, (0, 255, 255), -1)
                        cv2.circle(pose_visualization, (int(desired_pixel[0]), int(desired_pixel[1])), 8, (0, 0, 255), -1)
                        # cv2.putText(pose_visualization, f"Current: ({current_pixel[0]:.1f}, {current_pixel[1]:.1f})", 
                        #         (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        # cv2.putText(pose_visualization, f"Desired: ({desired_pixel[0]}, {desired_pixel[1]})", 
                        #         (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                        # cv2.putText(pose_visualization, f"Error: ({error[0]:.4f}, {error[1]:.4f})", 
                        #         (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                        
                        cv2.imshow('Pose Visualization', pose_visualization)
                        cv2.waitKey(1)
                        
                except Exception as e:
                    self.get_logger().error(f"Pose calculation error: {e}")
                    self.get_logger().error(f"Traceback: {traceback.format_exc()}")
        else:
            # 没有检测到目标，发送零速度命令
            cmd_vel_msg = Twist()
            cmd_vel_msg.linear.x = 0.0
            cmd_vel_msg.linear.y = 0.0
            cmd_vel_msg.linear.z = 0.0
            cmd_vel_msg.angular.x = 0.0 # Should be float
            cmd_vel_msg.angular.y = 0.0
            cmd_vel_msg.angular.z = 0.0
            self.cmd_vel_pub.publish(cmd_vel_msg)
                
            # cv2.imshow('corners_img', contour_image)
  
        
        # 释放资源
        self.get_logger().info("Shutting down, releasing camera and destroying windows...")
        camere.release()
        cv2.destroyAllWindows()
            
def main(args=None):
    rclpy.init(args=args)
    visual_servoing_node = VisualServoingNode()
    
    # =====================================================================
    # FIX: The run() method is started in a thread from __init__.
    # We just need to spin to keep the node alive and responsive.
    # Do not call visual_servoing_node.run() here.
    try:
        rclpy.spin(visual_servoing_node)
    except KeyboardInterrupt:
        pass
    finally:
        # This part runs after rclpy.spin() is interrupted
        visual_servoing_node.destroy_node()
        rclpy.shutdown()
    # =====================================================================
            
if __name__ == "__main__":
    main()
