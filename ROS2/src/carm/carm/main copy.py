class VisualServoingNode(Node):
    def __init__(self):
        super().__init__('visual_servoing_node')

        # 定义原始分辨率下的参数
        self.declare_parameter('intrinsics_matrix_1080p', [1.26717269e+03, 0.0, 9.56173679e+02,
                                                          0.0, 1.21763217e+03, 5.95422063e+02,
                                                          0.0, 0.0, 1.0])
        self.declare_parameter('distortion_coeffs', [0.27145625, -0.45892921, 0.02925994, -0.00150121, 0.57255435])
        
        self.declare_parameter('camera_port', "/dev/video0")
        # --- 优化点 1: 降低默认分辨率 ---
        self.declare_parameter('image_width', 960)
        self.declare_parameter('image_height', 540)
        
        # 读取参数
        intrinsics_matrix_1080p = np.array(self.get_parameter('intrinsics_matrix_1080p').value).reshape((3, 3))
        self.distortion_coeffs = np.array(self.get_parameter('distortion_coeffs').value)
        self.camera_port = self.get_parameter('camera_port').value
        self.image_width = self.get_parameter('image_width').value
        self.image_height = self.get_parameter('image_height').value
        
        # --- 优化点 1.2: 根据分辨率缩放相机内参 ---
        self.intrinsics_matrix = intrinsics_matrix_1080p.copy()
        original_width = 1920.0 
        scale_factor = self.image_width / original_width
        if abs(scale_factor - 1.0) > 1e-6: # Check for floating point inequality
            self.get_logger().info(f"Scaling camera intrinsics by a factor of {scale_factor}")
            self.intrinsics_matrix[0, 0] *= scale_factor  # fx
            self.intrinsics_matrix[1, 1] *= scale_factor  # fy
            self.intrinsics_matrix[0, 2] *= scale_factor  # cx
            self.intrinsics_matrix[1, 2] *= scale_factor  # cy
        
        self.get_logger().info(f"Using image resolution: {self.image_width}x{self.image_height}")
        self.get_logger().info(f"Adjusted Camera intrinsics matrix:\n{self.intrinsics_matrix}")
        
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        try:
            task = threading.Thread(target=self.run)
            task.start()
        except Exception as e:
            self.get_logger().error(f"Error starting thread: {e}")
            traceback.print_exc()
        
    def run(self):
        camere = cv2.VideoCapture(self.camera_port)
        if not camere.isOpened():
            self.get_logger().error(f"Could not open camera at port: {self.camera_port}")
            return
            
        camere.set(cv2.CAP_PROP_FRAME_WIDTH, self.image_width)
        camere.set(cv2.CAP_PROP_FRAME_HEIGHT, self.image_height)
        
        prev_time = 0
        
        while rclpy.ok():
            current_time = self.get_clock().now().nanoseconds / 1e9
            if prev_time > 0:
                fps = 1 / (current_time - prev_time)
                # 使用 debug 级别避免刷屏
                self.get_logger().debug(f"FPS: {fps:.2f}")
            prev_time = current_time

            ret, frame = camere.read()
            if not ret:
                self.get_logger().warn("Failed to grab frame from camera. Retrying...")
                continue
            
            frame = cv2.rotate(frame, cv2.ROTATE_180)
            frame_copy = frame.copy()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            contour_image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

            # ... (你的核心处理逻辑) ...
            binary_mask = black_region_detection(gray)
            binary_mask = min_area_filter(binary_mask, min_area=5000) # 降低分辨率后，面积阈值也应相应减小
            binary_mask = cv2.morphologyEx(binary_mask, cv2.MORPH_OPEN, np.ones((5,5),np.uint8))
            contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            rectangle_contours, _ = get_most_rectangular_contour(contours, gray.shape)

            if rectangle_contours is not None:
                rectangle_corners = approximate_contour_to_rectangle(rectangle_contours)
                if rectangle_corners is not None:
                    # ... (你的位姿估计和控制逻辑) ...
                    try:
                        pose, translation = epnp_calculate_pose(rectangle_corners)
                        if pose is not None and translation is not None:
                            # --- 优化点 1.1: 更新期望点 ---
                            desired_pixel = np.array([self.image_width / 2, self.image_height / 2])
                            
                            # ... (后续的计算和发布逻辑) ...
                            
                            # --- 优化点 2: 只显示必要的窗口 ---
                            # ... (绘制代码) ...
                            cv2.imshow('Pose Visualization', pose_visualization)
                            
                    except Exception as e:
                        self.get_logger().error(f"Pose calculation error: {e}\n{traceback.format_exc()}")
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        
        self.get_logger().info("Shutting down...")
        camere.release()
        cv2.destroyAllWindows()