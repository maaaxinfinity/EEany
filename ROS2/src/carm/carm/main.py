import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import numpy as np
import traceback
import threading
from loguru import logger # Import loguru

# Import custom utility functions
from utils.Black_dected import black_region_detection, zoom_and_smooth_region
from utils.Polygon import approximate_contour_to_rectangle, draw_corners, get_most_rectangular_contour
from utils.lbvs import calculate_interaction_matrix, draw_simple_coordinate_axes, epnp_calculate_pose, ibvs_control_law


class VisualServoingNode(Node):
    def __init__(self):
        super().__init__('visual_servoing_node')

        # Declare parameters for camera intrinsics, distortion, and port
        self.declare_parameter('intrinsics_matrix', [1.02270237e+03, 0.00000000e+00, 9.98744363e+02,
                                                     0.00000000e+00, 1.02660068e+03, 5.39934150e+02,
                                                     0.00000000e+00, 0.00000000e+00, 1.00000000e+00])
        self.declare_parameter('distortion_coeffs', [0.15463824, -0.39018244, 0.00528446, 0.00863767, 0.38494542])
        self.declare_parameter('camera_port', "/dev/video0")
        self.declare_parameter('image_width', 1920)
        self.declare_parameter('image_height', 1080)
        self.declare_parameter('frame_rate', 30)

        # Get parameters and convert to numpy arrays
        self.intrinsics_matrix = np.array(self.get_parameter('intrinsics_matrix').value).reshape((3, 3))
        self.distortion_coeffs = np.array(self.get_parameter('distortion_coeffs').value)
        self.camera_port = self.get_parameter('camera_port').value
        self.image_width = self.get_parameter('image_width').value
        self.image_height = self.get_parameter('image_height').value
        self.frame_rate = self.get_parameter('frame_rate').value

        # Log parameters
        logger.info(f"Camera intrinsics matrix:\n{self.intrinsics_matrix}")
        logger.info(f"Camera distortion coefficients: {self.distortion_coeffs}")
        logger.info(f"Image width: {self.image_width}")
        logger.info(f"Image height: {self.image_height}")
        logger.info(f"Camera port: {self.camera_port}")

        # Create ROS 2 publisher
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # Initialize tracking variables
        self.refined_corners = None
        self.tracking_mode = False

        # Define the 3D world coordinates of the target (e.g., chessboard center)
        # This value should be adjusted based on the actual physical dimensions and origin.
        self.feature_3d_world = np.array([135, 85, 0], dtype=np.float32) # Assuming millimeters for now

        # Desired pixel location in the image (center of the image)
        self.desired_pixel = np.array([self.image_width / 2, self.image_height / 2])
        logger.info(f"Desired pixel location: {self.desired_pixel}")

        # Start the video processing in a separate thread
        try:
            task = threading.Thread(target=self.run)
            task.start()
        except Exception as e:
            logger.error(f"Error starting video processing thread: {e}")
            traceback.print_exc()

    def run(self):
        """
        Main loop for camera capture, image processing, and visual servoing control.
        """
        # Camera initialization
        camera = cv2.VideoCapture(self.camera_port)
        if not camera.isOpened():
            logger.error(f"Could not open camera at port: {self.camera_port}")
            return

        # Set camera resolution and frame rate
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.image_width)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.image_height)
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('M', 'J', 'P', 'G'))
        camera.set(cv2.CAP_PROP_FPS, self.frame_rate)

        while rclpy.ok(): # Loop until ROS is shut down
            ret, frame = camera.read()
            if not ret:
                logger.warning("Failed to grab frame from camera. Retrying...")
                continue

            frame = cv2.rotate(frame, cv2.ROTATE_180) # Rotate frame if needed
            frame_copy = frame.copy()

            # Convert to grayscale and apply Otsu's thresholding
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            _, gray = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

            # Create a color image for drawing contours and visualizations
            contour_image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

            # Apply black region detection
            binary_mask = black_region_detection(gray)

            # Visual Servoing Logic
            current_pixel = None # Initialize to None for the drawing logic later

            if self.tracking_mode and self.refined_corners is not None:
                # Tracking mode: First, perform a quick rough detection to update corner positions,
                # then perform precise zoomed detection.
                contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                rectangle_contours, rectangle_corners = get_most_rectangular_contour(contours, gray.shape)

                if rectangle_contours is not None:
                    cv2.drawContours(contour_image, [rectangle_contours], -1, (255, 0, 0), 2) # Draw rough rectangle in blue
                    rectangle_corners = approximate_contour_to_rectangle(rectangle_contours)
                    _, _, _, new_refined_corners, pixel_diff = zoom_and_smooth_region(binary_mask, rectangle_corners)

                    if new_refined_corners is not None:
                        # Tracking successful, update refined_corners
                        self.refined_corners = new_refined_corners
                        final_corners = self.refined_corners
                        logger.info(f"Tracking mode: Using refined corners, average pixel difference: {np.mean(pixel_diff):.2f}")
                    else:
                        # Zoomed detection failed, but rough detection was successful
                        if self.refined_corners is not None:
                            corner_diff = np.linalg.norm(rectangle_corners - self.refined_corners, axis=1)
                            avg_diff = np.mean(corner_diff)

                            if avg_diff > 50: # If average difference is too large, exit tracking mode
                                self.tracking_mode = False
                                self.refined_corners = None
                                final_corners = None
                                logger.info(f"Tracking mode: Corner difference too large ({avg_diff:.2f}px), exiting tracking mode.")
                            else:
                                # Use the last known refined corners
                                final_corners = self.refined_corners
                                logger.info(f"Tracking mode: Zoomed detection failed, using previous refined corners, corner diff: {avg_diff:.2f}px")
                        else:
                            # No previous refined corners, use rough corners
                            self.refined_corners = rectangle_corners
                            final_corners = rectangle_corners
                            logger.info("Tracking mode: Zoomed detection failed, using rough corners.")
                else:
                    # Both rough and zoomed detection failed, exit tracking mode
                    self.tracking_mode = False
                    self.refined_corners = None
                    final_corners = None
                    logger.info("Tracking failed, exiting tracking mode.")
            else:
                # Initial detection mode: Perform full contour detection
                contours, _ = cv2.findContours(binary_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                rectangle_contours, rectangle_corners = get_most_rectangular_contour(contours, gray.shape)

                if rectangle_contours is not None:
                    cv2.drawContours(contour_image, [rectangle_contours], -1, (0, 255, 0), 2) # Draw rectangle in green
                    rectangle_corners = approximate_contour_to_rectangle(rectangle_contours)
                    _, _, _, refined_corners_initial, pixel_diff = zoom_and_smooth_region(binary_mask, rectangle_corners)

                    if refined_corners_initial is not None:
                        # Initial detection successful, enter tracking mode
                        self.tracking_mode = True
                        self.refined_corners = refined_corners_initial
                        final_corners = refined_corners_initial
                        logger.info(f"Initial detection successful, entering tracking mode, average pixel difference: {np.mean(pixel_diff):.2f}")
                    else:
                        final_corners = rectangle_corners
                        logger.info("Initial detection failed, using raw detected corners.")
                else:
                    final_corners = None
                    logger.info("Target not detected.")

            # Display tracking status
            status_text = "MODE: TRACKING" if self.tracking_mode else "MODE: DETECTING"
            cv2.putText(contour_image, status_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            # Draw corners and perform visual servoing calculations if target is found
            if final_corners is not None:
                contour_image, final_corners, center_point = draw_corners(contour_image, final_corners)

                # Display corner type information
                if self.tracking_mode:
                    if np.array_equal(final_corners, self.refined_corners):
                        corner_type = "REFINED"
                    else:
                        corner_type = "PREVIOUS_REFINED"
                else:
                    corner_type = "DETECTED"

                cv2.putText(contour_image, f"CORNERS: {corner_type}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)

                try:
                    # Ensure corner order: top-left, top-right, bottom-right, bottom-left
                    # Calculate centroid
                    center = np.mean(final_corners, axis=0)

                    # Calculate angle of each corner relative to centroid
                    angles = []
                    for corner in final_corners:
                        angle = np.arctan2(corner[1] - center[1], corner[0] - center[0])
                        angles.append(angle)

                    # Sort corners based on angle
                    sorted_indices = np.argsort(angles)
                    ordered_corners = final_corners[sorted_indices]

                    # Pose estimation
                    pose, translation, rotation_matrix = epnp_calculate_pose(ordered_corners, self.intrinsics_matrix, self.distortion_coeffs)

                    if pose is not None and translation is not None:
                        # Visualize pose estimation
                        pose_visualization = draw_simple_coordinate_axes(
                            frame_copy, pose, translation, axis_length=100, intrinsics_matrix=self.intrinsics_matrix
                        )

                        # Calculate interaction matrix
                        L = calculate_interaction_matrix(self.feature_3d_world, pose, translation)

                        # Project 3D world feature to current pixel location
                        feature_3d_world_reshaped = self.feature_3d_world.reshape(1, 1, 3)
                        current_pixel, _ = cv2.projectPoints(feature_3d_world_reshaped, pose, translation, self.intrinsics_matrix, self.distortion_coeffs)
                        current_pixel = current_pixel.reshape(2)

                        # Calculate control law
                        v_c, error = ibvs_control_law(current_pixel, L, self.desired_pixel, self.intrinsics_matrix, gain=0.2)

                        # Velocity limiting
                        max_linear_velocity = 0.05  # Reduced for safety
                        max_angular_velocity = 0.05 # Reduced for safety

                        linear_velocity = v_c[:3]
                        linear_velocity_norm = np.linalg.norm(linear_velocity)
                        if linear_velocity_norm > max_linear_velocity:
                            linear_velocity = linear_velocity * max_linear_velocity / linear_velocity_norm

                        angular_velocity = v_c[3:]
                        angular_velocity_norm = np.linalg.norm(angular_velocity)
                        if angular_velocity_norm > max_angular_velocity:
                            angular_velocity = angular_velocity * max_angular_velocity / angular_velocity_norm

                        v_c_limited = np.concatenate([linear_velocity, angular_velocity])
                        logger.info(f"Original v_c: {v_c}")
                        logger.info(f"Limited v_c: {v_c_limited}")
                        logger.info(f"Pixel Error: {error}")

                        # Publish control commands
                        cmd_vel_msg = Twist()
                        cmd_vel_msg.linear.x = float(v_c_limited[0])
                        cmd_vel_msg.linear.y = float(v_c_limited[1])
                        cmd_vel_msg.linear.z = float(v_c_limited[2])
                        cmd_vel_msg.angular.x = 0.0 # Assuming no roll control
                        cmd_vel_msg.angular.y = float(v_c_limited[3]) # pitch
                        cmd_vel_msg.angular.z = float(v_c_limited[4]) # yaw
                        self.cmd_vel_pub.publish(cmd_vel_msg)

                        # Draw current and desired feature points
                        cv2.circle(pose_visualization, (int(current_pixel[0]), int(current_pixel[1])), 8, (0, 255, 255), -1) # Yellow: current
                        cv2.circle(pose_visualization, (int(self.desired_pixel[0]), int(self.desired_pixel[1])), 8, (0, 0, 255), -1) # Red: desired

                        cv2.imshow('Pose Visualization', pose_visualization)

                except Exception as e:
                    logger.error(f"Pose calculation or control error: {e}")
                    logger.error(f"Traceback: {traceback.format_exc()}")
            else:
                # No target detected, send zero velocity commands
                cmd_vel_msg = Twist()
                cmd_vel_msg.linear.x = 0.0
                cmd_vel_msg.linear.y = 0.0
                cmd_vel_msg.linear.z = 0.0
                cmd_vel_msg.angular.x = 0.0
                cmd_vel_msg.angular.y = 0.0
                cmd_vel_msg.angular.z = 0.0
                self.cmd_vel_pub.publish(cmd_vel_msg)

            # Display the processed image
            cv2.imshow('Detection and Tracking', contour_image)

            # Handle keyboard input for exiting
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        # Release resources when ROS node is shutting down or loop breaks
        logger.info("Shutting down, releasing camera and destroying windows...")
        camera.release()
        cv2.destroyAllWindows()

def main(args=None):
    rclpy.init(args=args)
    visual_servoing_node = VisualServoingNode()

    try:
        # Spin the node to keep it alive and process callbacks
        rclpy.spin(visual_servoing_node)
    except KeyboardInterrupt:
        logger.info("KeyboardInterrupt received, shutting down.")
    finally:
        # Clean up ROS 2 resources
        visual_servoing_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()