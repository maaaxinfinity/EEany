# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist
# import cv2
# import numpy as np
# import traceback

# # Import custom utility functions
# from utils.Black_dected import black_region_detection
# from utils.minAera_filter import min_area_filter
# from utils.Polygon import approximate_contour_to_rectangle, draw_corners, get_most_rectangular_contour
# from utils.lbvs import calculate_interaction_matrix, draw_simple_coordinate_axes, epnp_calculate_pose, ibvs_control_law
# from utils.warp import map_points_back_to_original, perspective_transform

# import threading


# class VisualServoingNode(Node):
#     def __init__(self):
#         super().__init__('visual_servoing_node')


#         # 定义参数 --- 相机内参矩阵和畸变系数
#         self.declare_parameter('intrinsics_matrix', [1.26717269e+03, 0.00000000e+00, 9.56173679e+02,
#                                                 0.00000000e+00, 1.21763217e+03, 5.95422063e+02,
#                                                 0.00000000e+00, 0.00000000e+00, 1.00000000e+00])
#         self.declare_parameter('distortion_coeffs', [0.27145625, -0.45892921, 0.02925994, -0.00150121, 0.57255435])
#         # NEW LINE


#         # 定义相机端口 "/dev/video0"
#         self.declare_parameter('camera_port', "/dev/video0")
#         self.declare_parameter('image_width', 1920)
#         self.declare_parameter('image_height', 1080)
        
#         # 读取参数  并且转换为 numpy 数组
#         self.intrinsics_matrix = np.array(self.get_parameter('intrinsics_matrix').value).reshape((3, 3))
#         self.distortion_coeffs = np.array(self.get_parameter('distortion_coeffs').value)
#         self.camera_port = self.get_parameter('camera_port').value
#         self.image_width = self.get_parameter('image_width').value
#         self.image_height = self.get_parameter('image_height').value
        
#         # 打印参数
#         self.get_logger().info(f"Camera intrinsics matrix: {self.intrinsics_matrix}")
#         self.get_logger().info(f"Camera distortion coefficients: {self.distortion_coeffs}")
#         self.get_logger().info(f"Image width: {self.image_width}")
#         self.get_logger().info(f"Image height: {self.image_height}")
#         self.get_logger().info(f"Camera port: {self.camera_port}")
        
#         # 创建发布者
#         self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        
#         # 定义参数 --- 
#         try:
#             task = threading.Thread(target=self.run)
#             task.start()
#         except Exception as e:
#             self.get_logger().error(f"Error starting thread: {e}")
#             traceback.print_exc()
        
#     def run(self):
#         # 相机初始化
#         camere = cv2.VideoCapture(self.camera_port)
#         # 设置分辨率
#         camere.set(cv2.CAP_PROP_FRAME_WIDTH, self.image_width)
#         camere.set(cv2.CAP_PROP_FRAME_HEIGHT, self.image_height)
        
#         while True:
#             # 读取图像
#             ret, frame = camere.read()
#             if not ret:
#                 self.get_logger().warn("Failed to grab frame from camera. Retrying...")
#                 continue
#             frame = cv2.rotate(frame, cv2.ROTATE_180)
#             self.get_logger().info(f"Frame shape: {frame.shape}")
#             frame_copy = frame.copy()

#             # 将彩色图像转换为灰度图像
#             gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

#             # 创建彩色图像用于绘制轮廓
#             contour_image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

#             # 应用同态滤波
#             #filtered_gray = homomorphic_filter(gray)

#             # 应用黑色区域检测
#             binary_mask = black_region_detection(gray)

#             # 去掉小面积的轮廓
#             binary_mask = min_area_filter(binary_mask, min_area=20000)


#             # 开运算
#             binary_mask = cv2.morphologyEx(binary_mask, cv2.MORPH_OPEN, np.ones((5,5),np.uint8))

#             cv2.imshow('binary_mask', binary_mask)

#             # 得到轮廓
#             contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

#             # 获得最接近矩形的轮廓
#             rectangle_contours, rectangle_corners = get_most_rectangular_contour(contours, gray.shape)
#             if rectangle_contours is not None:
#                 cv2.drawContours(contour_image, [rectangle_contours], -1, (0, 255, 0), 2)
#                 # 打印轮廓的面积
#                 # logger.info(f"Rectangle area: {cv2.contourArea(rectangle_contours)}")
#             cv2.imshow('rectangle_contours', contour_image)

#             # 同多轮廓得到二值图mask
#             rectangle_mask = np.zeros_like(binary_mask)
#             if rectangle_contours is not None:
#                 cv2.drawContours(rectangle_mask, [rectangle_contours], -1, 255, -1)
#             cv2.imshow('rectangle_mask', rectangle_mask)

#             # 得到角点
#             if rectangle_contours is not None:
#                 rectangle_corners = approximate_contour_to_rectangle(rectangle_contours)
#                 #logger.info(f"Rectangle corners: {rectangle_corners}")
                
#                 # 绘制角点
#                 if rectangle_corners is not None:
#                     contour_image, rectangle_corners,center_point = draw_corners(contour_image, rectangle_corners)
#                     # 将中心点转换到世界坐标系
#                     feature_3d_world = np.array([270, 180, 0])
                    
#                     # 计算位姿和平移向量
#                     try:
#                         pose, translation = epnp_calculate_pose(rectangle_corners)
                        
#                         # 可视化位姿估计结果
#                         if pose is not None and translation is not None:
#                             pose_visualization = draw_simple_coordinate_axes(
#                                 frame_copy, pose, translation, axis_length=200, intrinsics_matrix=self.intrinsics_matrix
#                             )

#                             # 交互矩阵 - 使用棋盘中心点作为特征点
#                             #feature_3d_world = np.array([center_point[0], center_point[1], 0])
#                             L = calculate_interaction_matrix(feature_3d_world, pose, translation)
#                             self.get_logger().info(f"PnP output tvec: {translation.flatten()}")
#                             self.get_logger().info(f"PnP output tvec norm (distance from world origin to camera): {np.linalg.norm(translation):.4f}")
                            
#                             # 计算v_c - 使用棋盘中心的像素坐标作为当前特征
#                             feature_3d_world_reshaped = feature_3d_world.reshape(1, 1, 3).astype(np.float32)
#                             current_pixel, _ = cv2.projectPoints(feature_3d_world_reshaped, pose, translation, self.intrinsics_matrix, self.distortion_coeffs)
#                             current_pixel = current_pixel.reshape(2)
                        
#                             desired_pixel = np.array([960, 540])  # 期望的像素位置，这里目的是将靶子的中心移动到图像中心
#                             v_c, error = ibvs_control_law(current_pixel, L, desired_pixel, self.intrinsics_matrix, gain=0.5)

#                             # 速度限制
#                             max_linear_velocity = 0.1  # 最大线速度
#                             max_angular_velocity = 0.1  # 最大角速度
                            
#                             # 限制平移速度
#                             linear_velocity = v_c[:3]
#                             linear_velocity_norm = np.linalg.norm(linear_velocity)
#                             if linear_velocity_norm > max_linear_velocity:
#                                 linear_velocity = linear_velocity * max_linear_velocity / linear_velocity_norm
                            
#                             # 限制旋转速度
#                             angular_velocity = v_c[3:]
#                             angular_velocity_norm = np.linalg.norm(angular_velocity)
#                             if angular_velocity_norm > max_angular_velocity:
#                                 angular_velocity = angular_velocity * max_angular_velocity / angular_velocity_norm
                            
#                             v_c_limited = np.concatenate([linear_velocity, angular_velocity])
                            
#                             self.get_logger().info(f"Original v_c: {v_c}")
#                             self.get_logger().info(f"Limited v_c: {v_c_limited}")
#                             self.get_logger().info(f"Linear velocity norm: {linear_velocity_norm:.6f}")
#                             self.get_logger().info(f"Angular velocity norm: {angular_velocity_norm:.6f}")
#                             self.get_logger().info(f"Error: {error}")
                            
#                             # 发布控制指令
#                             cmd_vel_msg = Twist()
#                             cmd_vel_msg.linear.x = v_c_limited[0]
#                             cmd_vel_msg.linear.y = v_c_limited[1]
#                             cmd_vel_msg.linear.z = v_c_limited[2]
#                             cmd_vel_msg.angular.x = 0.0
#                             cmd_vel_msg.angular.y = v_c_limited[3]
#                             cmd_vel_msg.angular.z = v_c_limited[4]
#                             self.cmd_vel_pub.publish(cmd_vel_msg)
                            
                            
#                             self.get_logger().info(f"w_p: {v_c_limited[3]}")
#                             self.get_logger().info(f"w_y: {v_c_limited[4]}")
                            
#                             # 控制电机
#                             # 在图像上绘制当前特征点和期望特征点
#                             cv2.circle(pose_visualization, (int(current_pixel[0]), int(current_pixel[1])), 8, (0, 255, 255), -1)  # 黄色：当前位置
#                             cv2.circle(pose_visualization, (int(desired_pixel[0]), int(desired_pixel[1])), 8, (0, 0, 255), -1)  # 红色：期望位置
#                             cv2.putText(pose_visualization, f"Current: ({current_pixel[0]:.1f}, {current_pixel[1]:.1f})", 
#                                     (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
#                             cv2.putText(pose_visualization, f"Desired: ({desired_pixel[0]}, {desired_pixel[1]})", 
#                                     (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
#                             cv2.putText(pose_visualization, f"Error: ({error[0]:.4f}, {error[1]:.4f})", 
#                                     (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                            
#                             cv2.imshow('Pose Visualization', pose_visualization)
                            
#                     except Exception as e:
#                         self.get_logger().error(f"Pose calculation error: {e}")
#                         import traceback
#                         self.get_logger().error(f"Traceback: {traceback.format_exc()}")
#             else:
#                 rectangle_corners = None
                
#             cv2.imshow('corners_img', contour_image)

#             # 视觉伺服参照点
#             reference_point = [200,200]

#             # 进行透视变换
#             if rectangle_corners is not None:
#                 try:
#                     warped_image,transform_matrix = perspective_transform(gray,rectangle_corners,[[0,0],[540,0],[540,360],[0,360]])
#                     cv2.imshow('warped_image', warped_image)
#                     # 计算参照点在变换后的图像中的位置
#                     transformed_point = map_points_back_to_original(reference_point, transform_matrix)
#                     # 绘制参照点
#                     cv2.circle(gray, (int(transformed_point[0]), int(transformed_point[1])), 5, (0, 0, 255), -1)
#                 except Exception as e:  
#                     self.get_logger().error(f"Perspective transform error: {e}")
            
#             # 显示原始灰度图像
#             cv2.imshow('1', gray)
            
#             # 显示带轮廓的彩色图像
#             cv2.imshow('color', contour_image)
            
#             # 按'q'键退出
#             if cv2.waitKey(1) & 0xFF == ord('q'):            
#                 # 释放资源
#                 #pipeline.stop()
#                 cv2.destroyAllWindows()
#                 break      
            
# def main(args=None):
#     rclpy.init(args=args)
#     visual_servoing_node = VisualServoingNode()
#     visual_servoing_node.run()
#     rclpy.spin(visual_servoing_node)
#     visual_servoing_node.destroy_node()
#     rclpy.shutdown()
            
            
 
# if __name__ == "__main__":
#     main()
    
    
    
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import numpy as np
import traceback
import threading

# Import custom utility functions
from utils.Black_dected import black_region_detection
from utils.minAera_filter import min_area_filter
from utils.Polygon import approximate_contour_to_rectangle, draw_corners, get_most_rectangular_contour
from utils.lbvs import calculate_interaction_matrix, draw_simple_coordinate_axes, epnp_calculate_pose, ibvs_control_law
from utils.warp import map_points_back_to_original, perspective_transform
from utils.pt_reader import RealSensePredictor  

class VisualServoingNode(Node):
    def __init__(self):
        super().__init__('visual_servoing_node')

        # 定义参数 --- 相机内参矩阵和畸变系数
        self.declare_parameter('intrinsics_matrix', [1.26717269e+03, 0.00000000e+00, 9.56173679e+02,
                                                0.00000000e+00, 1.21763217e+03, 5.95422063e+02,
                                                0.00000000e+00, 0.00000000e+00, 1.00000000e+00])
        self.declare_parameter('distortion_coeffs', [0.27145625, -0.45892921, 0.02925994, -0.00150121, 0.57255435])
        
        # 定义相机端口 "/dev/video0"
        self.declare_parameter('camera_port', "/dev/video0")
        self.declare_parameter('image_width', 1920)
        self.declare_parameter('image_height', 1080)
        self.realsense_predictor = RealSensePredictor(conf_threshold=0.5)
        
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
        
        while rclpy.ok(): # Loop until ROS is shut down
            # 读取图像
            ret, frame = camere.read()
            if not ret:
                self.get_logger().warn("Failed to grab frame from camera. Retrying...")
                continue
                
            frame = cv2.rotate(frame, cv2.ROTATE_180)
            frame_copy = frame.copy()

            # 开始预测
            annotated_frame, box_xyxy = self.realsense_predictor.run_prediction(frame)
            # 如果获取到了box_xyxy，创建掩膜而不是裁切
            if box_xyxy is not None:
                # 先扩展边界并确保是整数
                expanded_box = np.array([
                    max(0, int(box_xyxy[0])),  # x1
                    max(0, int(box_xyxy[1])),  # y1
                    min(frame.shape[1], int(box_xyxy[2])),  # x2
                    min(frame.shape[0], int(box_xyxy[3]))   # y2
                ], dtype=np.int32)

                # 确保边界有效
                if expanded_box[2] > expanded_box[0] and expanded_box[3] > expanded_box[1]:
                    # 创建掩膜：检测区域保留，其他区域设为0
                    mask = np.zeros(frame.shape[:2], dtype=np.uint8)
                    mask[expanded_box[1]:expanded_box[3], expanded_box[0]:expanded_box[2]] = 255
                    
                    # 应用掩膜到图像
                    if len(frame.shape) == 3:  # 彩色图像
                        frame_masked = frame.copy()
                        frame_masked[mask == 0] = 0
                    else:  # 灰度图像
                        frame_masked = frame.copy()
                        frame_masked[mask == 0] = 0
                    
                    frame = frame_masked

            # 将彩色图像转换为灰度图像
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            _,gray = cv2.threshold(gray,0,255,cv2.THRESH_BINARY + cv2.THRESH_OTSU)
             # 腐蚀 
            kernel = np.ones((1,1),np.uint8)
            gray = cv2.erode(gray, kernel, iterations = 1)

            # 创建彩色图像用于绘制轮廓
            contour_image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

            # 应用黑色区域检测
            binary_mask = black_region_detection(gray)
            
            # 开运算
            binary_mask = cv2.morphologyEx(binary_mask, cv2.MORPH_OPEN, np.ones((5,5),np.uint8))
            # cv2.imshow('binary_mask', binary_mask)

            # 得到轮廓
            contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            # 获得最接近矩形的轮廓
            rectangle_contours, rectangle_corners = get_most_rectangular_contour(contours, gray.shape)
            if rectangle_contours is not None:
                cv2.drawContours(contour_image, [rectangle_contours], -1, (0, 255, 0), 2)
            # cv2.imshow('rectangle_contours', contour_image)

            # 同多轮廓得到二值图mask
            rectangle_mask = np.zeros_like(binary_mask)
            if rectangle_contours is not None:
                cv2.drawContours(rectangle_mask, [rectangle_contours], -1, 255, -1)
            # cv2.imshow('rectangle_mask', rectangle_mask)

            # 得到角点
            if rectangle_contours is not None:
                rectangle_corners = approximate_contour_to_rectangle(rectangle_contours)
                
                # 绘制角点
                if rectangle_corners is not None:
                    contour_image, rectangle_corners, center_point = draw_corners(contour_image, rectangle_corners)
                    # 将中心点转换到世界坐标系
                    feature_3d_world = np.array([270, 180, 0])
                    
                    # 计算位姿和平移向量
                    try:
                        pose, translation = epnp_calculate_pose(rectangle_corners)
                        
                        # 可视化位姿估计结果
                        if pose is not None and translation is not None:
                            pose_visualization = draw_simple_coordinate_axes(
                                frame_copy, pose, translation, axis_length=200, intrinsics_matrix=self.intrinsics_matrix
                            )

                            L = calculate_interaction_matrix(feature_3d_world, pose, translation)
                            # self.get_logger().info(f"PnP output tvec: {translation.flatten()}")
                            # self.get_logger().info(f"PnP output tvec norm (distance from world origin to camera): {np.linalg.norm(translation):.4f}")
                            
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
                            
                    except Exception as e:
                        self.get_logger().error(f"Pose calculation error: {e}")
                        self.get_logger().error(f"Traceback: {traceback.format_exc()}")
            else:
                rectangle_corners = None
                cmd_vel_msg = Twist()
                cmd_vel_msg.linear.x = 0.0
                cmd_vel_msg.linear.y = 0.0
                cmd_vel_msg.linear.z = 0.0
                cmd_vel_msg.angular.x = 0.0 # Should be float
                cmd_vel_msg.angular.y = 0.0
                cmd_vel_msg.angular.z = 0.0
                self.cmd_vel_pub.publish(cmd_vel_msg)
                
            # cv2.imshow('corners_img', contour_image)

            # 视觉伺服参照点
            reference_point = [200, 200]

            # 进行透视变换
            if rectangle_corners is not None:
                try:
                    warped_image, transform_matrix = perspective_transform(gray, rectangle_corners, [[0,0], [540,0], [540,360], [0,360]])
                    # cv2.imshow('warped_image', warped_image)
                    transformed_point = map_points_back_to_original(reference_point, transform_matrix)
                    cv2.circle(gray, (int(transformed_point[0]), int(transformed_point[1])), 5, (0, 0, 255), -1)
                except Exception as e:  
                    self.get_logger().error(f"Perspective transform error: {e}")
            
            # 按'q'键退出
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break      
        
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
