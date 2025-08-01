import cv2
import numpy as np
from loguru import logger
import math

# RealSense Color 内参矩阵 (1920x1080)
intrinsics_matrix = np.array([[1.26717269e+03, 0.00000000e+00, 9.56173679e+02],
                             [0.00000000e+00, 1.21763217e+03, 5.95422063e+02],
                             [0.00000000e+00, 0.00000000e+00, 1.00000000e+00]], dtype=np.float32)

# 畸变系数
distortion_coeffs = np.array([[0.27145625, -0.45892921, 0.02925994, -0.00150121, 0.57255435]], dtype=np.float32)

world_corners = np.array([[0,0,0],
                              [540,0,0],
                              [540,360,0],
                              [0,360,0]], dtype=np.float32)

def rotation_matrix_to_euler_angles(R):
    """将旋转矩阵转换为欧拉角 (ZYX顺序)"""
    sy = math.sqrt(R[0,0] * R[0,0] +  R[1,0] * R[1,0])
    singular = sy < 1e-6

    if not singular:
        x = math.atan2(R[2,1] , R[2,2])
        y = math.atan2(-R[2,0], sy)
        z = math.atan2(R[1,0], R[0,0])
    else:
        x = math.atan2(-R[1,2], R[1,1])
        y = math.atan2(-R[2,0], sy)
        z = 0

    return np.array([x, y, z]) * 180.0 / math.pi

def epnp_calculate_pose(corners):
    """EPNP 计算位姿和平移向量"""
    corners = np.array(corners, dtype=np.float32)
    success, rvec, tvec = cv2.solvePnP(world_corners, corners, intrinsics_matrix, distortion_coeffs)
    if success:
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        euler_angles = rotation_matrix_to_euler_angles(rotation_matrix)
        
        rvec_optimized, tvec_optimized, final_cost = reprojection_error_optimization(corners, rvec, tvec)
        
        rotation_matrix_opt, _ = cv2.Rodrigues(rvec_optimized)
        euler_angles_opt = rotation_matrix_to_euler_angles(rotation_matrix_opt)
        
        # logger.info(f"优化后旋转向量: {rvec_optimized}")
        # logger.info(f"优化后旋转矩阵: {rotation_matrix_opt}")
        # logger.info(f"优化后欧拉角 (ZYX, 度): {euler_angles_opt}")
        # logger.info(f"优化后平移向量: {tvec_optimized}")
        # logger.info(f"最终重投影误差: {final_cost:.6f}")
        
        return rvec_optimized, tvec_optimized
    else:
        logger.error("位姿计算失败")
        return None, None

def compute_reprojection_error(corners, rvec, tvec):
    """计算重投影误差向量"""
    if rvec.ndim == 1:
        rvec = rvec.reshape(3, 1)
    if tvec.ndim == 1:
        tvec = tvec.reshape(3, 1)
    
    reprojection_points, _ = cv2.projectPoints(world_corners, rvec, tvec, intrinsics_matrix, distortion_coeffs)
    reprojection_points = reprojection_points.reshape(-1, 2)
    
    error_vector = corners - reprojection_points
    error_flat = error_vector.flatten()
    
    return error_flat, reprojection_points

def compute_jacobian(rvec, tvec):
    """计算雅可比矩阵 J (2N x 6)"""
    if rvec.ndim == 1:
        rvec = rvec.reshape(3, 1)
    if tvec.ndim == 1:
        tvec = tvec.reshape(3, 1)
    
    R, _ = cv2.Rodrigues(rvec)
    N = len(world_corners)
    J = np.zeros((2*N, 6))
    
    fx = intrinsics_matrix[0,0]
    fy = intrinsics_matrix[1,1]
    cx = intrinsics_matrix[0,2]
    cy = intrinsics_matrix[1,2]
    
    for i in range(N):
        P_world = world_corners[i]
        P_cam = R @ P_world + tvec.flatten()
        X, Y, Z = P_cam[0], P_cam[1], P_cam[2]
        
        # 考虑畸变
        x_norm = X / Z
        y_norm = Y / Z
        
        # 应用径向畸变
        r2 = x_norm**2 + y_norm**2
        r4 = r2**2
        
        # 径向畸变系数
        k1, k2, p1, p2, k3 = distortion_coeffs[0]
        
        # 径向畸变
        radial_distortion = 1 + k1*r2 + k2*r4 + k3*r2*r4
        
        # 切向畸变
        tangential_distortion_x = 2*p1*x_norm*y_norm + p2*(r2 + 2*x_norm**2)
        tangential_distortion_y = p1*(r2 + 2*y_norm**2) + 2*p2*x_norm*y_norm
        
        # 应用畸变
        x_distorted = x_norm * radial_distortion + tangential_distortion_x
        y_distorted = y_norm * radial_distortion + tangential_distortion_y
        
        # 转换到像素坐标
        u = fx * x_distorted + cx
        v = fy * y_distorted + cy
        
        if Z > 1e-6:
            epsilon = 1e-6
            J_r = np.zeros((2, 3))
            
            for j in range(3):
                rvec_plus = rvec.copy()
                rvec_plus[j] += epsilon
                R_plus, _ = cv2.Rodrigues(rvec_plus)
                P_cam_plus = R_plus @ P_world + tvec.flatten()
                X_plus, Y_plus, Z_plus = P_cam_plus[0], P_cam_plus[1], P_cam_plus[2]
                
                if Z_plus > 1e-6:
                    # 考虑畸变
                    x_norm_plus = X_plus / Z_plus
                    y_norm_plus = Y_plus / Z_plus
                    
                    # 应用径向畸变
                    r2_plus = x_norm_plus**2 + y_norm_plus**2
                    r4_plus = r2_plus**2
                    
                    # 径向畸变
                    radial_distortion_plus = 1 + k1*r2_plus + k2*r4_plus + k3*r2_plus*r4_plus
                    
                    # 切向畸变
                    tangential_distortion_x_plus = 2*p1*x_norm_plus*y_norm_plus + p2*(r2_plus + 2*x_norm_plus**2)
                    tangential_distortion_y_plus = p1*(r2_plus + 2*y_norm_plus**2) + 2*p2*x_norm_plus*y_norm_plus
                    
                    # 应用畸变
                    x_distorted_plus = x_norm_plus * radial_distortion_plus + tangential_distortion_x_plus
                    y_distorted_plus = y_norm_plus * radial_distortion_plus + tangential_distortion_y_plus
                    
                    # 转换到像素坐标
                    u_plus = fx * x_distorted_plus + cx
                    v_plus = fy * y_distorted_plus + cy
                    
                    J_r[0, j] = (u_plus - u) / epsilon
                    J_r[1, j] = (v_plus - v) / epsilon
            
            J_t = np.array([
                [fx/Z, 0, -fx*X/(Z*Z)],
                [0, fy/Z, -fy*Y/(Z*Z)]
            ]) @ R
            
            J[2*i:2*i+2, 0:3] = J_r
            J[2*i:2*i+2, 3:6] = J_t
    
    return J

def levenberg_marquardt_optimization(corners, rvec, tvec, max_iterations=100):
    """Levenberg-Marquardt优化算法"""
    x = np.concatenate([rvec.flatten(), tvec.flatten()])
    u, v = 1.0, 2.0
    last_mse = 0.0
    step = 0
    conve = max_iterations
    
    while conve:
        mse, mse_tmp = 0.0, 0.0
        step += 1
        
        rvec_current = x[0:3].reshape(3, 1)
        tvec_current = x[3:6].reshape(3, 1)
        
        error_current, _ = compute_reprojection_error(corners, rvec_current, tvec_current)
        J = compute_jacobian(rvec_current, tvec_current)
        
        n = len(error_current)
        for i in range(n):
            mse += error_current[i] ** 2
        mse = mse / n
        
        JTJ = J.T @ J
        JTe = J.T @ error_current
        H = JTJ + u * np.eye(6)
        
        try:
            dx = -np.linalg.solve(H, JTe)
        except np.linalg.LinAlgError:
            u *= 10
            continue
        
        x_tmp = x + dx
        rvec_tmp = x_tmp[0:3].reshape(3, 1)
        tvec_tmp = x_tmp[3:6].reshape(3, 1)
        
        error_tmp, _ = compute_reprojection_error(corners, rvec_tmp, tvec_tmp)
        for i in range(n):
            mse_tmp += error_tmp[i] ** 2
        mse_tmp = mse_tmp / n
        
        predicted_reduction = 0.5 * dx.T @ (u * dx - JTe)
        actual_reduction = mse - mse_tmp
        if isinstance(predicted_reduction, np.ndarray):
            predicted_reduction = predicted_reduction.item()
        q = actual_reduction / predicted_reduction if predicted_reduction > 0 else 0
        
        if q > 0:
            s = 1.0 / 3.0
            v = 2
            mse = mse_tmp
            x = x_tmp
            
            temp = 1 - pow(2 * q - 1, 3)
            if s > temp:
                u = u * s
            else:
                u = u * temp
        else:
            u = u * v
            v = 2 * v
            mse = mse_tmp
            x = x_tmp
        
        if abs(mse - last_mse) < 1e-14:
            break
            
        last_mse = mse
        conve -= 1
    
    rvec_optimized = x[0:3].reshape(3, 1)
    tvec_optimized = x[3:6].reshape(3, 1)
    
    final_error, final_reprojection = compute_reprojection_error(corners, rvec_optimized, tvec_optimized)
    final_cost = np.sum(final_error**2) / len(final_error)
    
    logger.info(f"改进LM优化完成，最终MSE: {final_cost:.6f}")
    
    return rvec_optimized, tvec_optimized, final_cost

def reprojection_error_optimization(corners, rvec, tvec):
    """使用改进的LM方法优化重投影误差"""
    return levenberg_marquardt_optimization(corners, rvec, tvec)

def draw_simple_coordinate_axes(image, rvec, tvec, axis_length=270, intrinsics_matrix=None, logger=None):
    """绘制简单的坐标轴"""
    if logger is None:
        import logging
        logger = logging.getLogger(__name__)

    def ensure_vec_shape(vec):
        arr = np.asarray(vec, dtype=np.float32)
        if arr.ndim == 1:
            arr = arr.reshape(3, 1)
        elif arr.shape == (1, 3):
            arr = arr.reshape(3, 1)
        elif arr.shape == (3,):
            arr = arr.reshape(3, 1)
        return arr

    def get_int_point(pt):
        arr = np.array(pt).flatten()
        return (int(round(arr[0])), int(round(arr[1])))

    try:
        if intrinsics_matrix is None:
            raise ValueError("intrinsics_matrix must be provided")

        rvec = ensure_vec_shape(rvec)
        tvec = ensure_vec_shape(tvec)

        origin = np.array([[0, 0, 0]], dtype=np.float32)
        x_axis = np.array([[axis_length, 0, 0]], dtype=np.float32)
        y_axis = np.array([[0, axis_length, 0]], dtype=np.float32)
        z_axis = np.array([[0, 0, -axis_length]], dtype=np.float32)

        world_points = np.concatenate([origin, x_axis, y_axis, z_axis], axis=0)

        img_points, _ = cv2.projectPoints(world_points, rvec, tvec, intrinsics_matrix, distortion_coeffs)
        img_points = img_points.reshape(-1, 2)
        origin_pt, x_pt, y_pt, z_pt = map(get_int_point, img_points)

        h, w = image.shape[:2]
        def in_bounds(pt):
            return 0 <= pt[0] < w and 0 <= pt[1] < h

        if in_bounds(origin_pt):
            cv2.circle(image, origin_pt, 3, (255, 255, 255), -1)
            if in_bounds(x_pt):
                cv2.line(image, origin_pt, x_pt, (0, 0, 255), 3)
            if in_bounds(y_pt):
                cv2.line(image, origin_pt, y_pt, (0, 255, 0), 3)
            if in_bounds(z_pt):
                cv2.line(image, origin_pt, z_pt, (255, 0, 0), 4)
                cv2.circle(image, z_pt, 4, (255, 0, 0), -1)
                cv2.putText(image, 'Z', (z_pt[0] + 5, z_pt[1] - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)

       # logger.info(f"Axes2D - Origin: {origin_pt}, X: {x_pt}, Y: {y_pt}, Z: {z_pt}")

    except Exception as e:
        logger.error(f"draw_simple_coordinate_axes error: {e}")

    return image

def calculate_interaction_matrix(feature_3d_world, rvec, tvec):
    """计算给定3D点在当前相机位姿下的交互矩阵"""
    feature_3d_world = np.asarray(feature_3d_world, dtype=np.float32)
    rvec = np.asarray(rvec, dtype=np.float32)
    tvec = np.asarray(tvec, dtype=np.float32)
    
    if feature_3d_world.ndim == 1:
        feature_3d_world = feature_3d_world.reshape(3, 1)
    elif feature_3d_world.shape == (1, 3):
        feature_3d_world = feature_3d_world.reshape(3, 1)
    
    if rvec.ndim == 1:
        rvec = rvec.reshape(3, 1)
    if tvec.ndim == 1:
        tvec = tvec.reshape(3, 1)
    
    R_wc, _ = cv2.Rodrigues(rvec)
    
    rotated_point = R_wc @ feature_3d_world
    feature_3d_camera = rotated_point + tvec
    
    # logger.info(f"Feature 3D world coordinates: {feature_3d_world.flatten()}")
    # logger.info(f"Rotated feature (R_wc @ feature_3d_world): {rotated_point.flatten()}")
    # logger.info(f"Translation vector (tvec): {tvec.flatten()}")
    # logger.info(f"Final feature in camera coordinates: {feature_3d_camera.flatten()}")
    
    X_C, Y_C, Z_C = feature_3d_camera.flatten()

    if Z_C <= 0:
        logger.error(f"Warning: Z_C is non-positive ({Z_C}). Interaction matrix is ill-defined.")
        return np.zeros((2, 6))

    x = X_C / Z_C
    y = Y_C / Z_C

    Lp = np.array([
        [-1/Z_C, 0, x/Z_C, x*y, -(1+x**2), y],
        [0, -1/Z_C, y/Z_C, 1+y**2, -x*y, -x]
    ])
    return Lp

def ibvs_control_law(current_features, L, desired_features, intrinsics_matrix, gain=0.6):
    """IBVS控制律"""
    current_normalized = pixel_to_normalized_coordinates(current_features, intrinsics_matrix, distortion_coeffs)
    desired_normalized = pixel_to_normalized_coordinates(desired_features, intrinsics_matrix, distortion_coeffs)
    
    error = (current_normalized - desired_normalized).flatten()
    
    # logger.info(f"Pixel coordinates - Current: {current_features}, Desired: {desired_features}")
    # logger.info(f"Normalized coordinates - Current: {current_normalized}, Desired: {desired_normalized}")
    logger.info(f"Normalized error: {error}")
    
    v_c = -gain * np.linalg.pinv(L) @ error
    return v_c, error

def pixel_to_normalized_coordinates(pixel_points, intrinsics_matrix, distortion_coeffs=None):
    """将像素坐标转换为归一化坐标"""
    pixel_points = np.asarray(pixel_points, dtype=np.float32)
    intrinsics_matrix = np.asarray(intrinsics_matrix, dtype=np.float32)
    
    # 确保输入形状正确
    if pixel_points.ndim == 1:
        pixel_points = pixel_points.reshape(1, 2)
    
    # 如果有畸变系数，先进行畸变校正
    if distortion_coeffs is not None:
        distortion_coeffs = np.asarray(distortion_coeffs, dtype=np.float32)
        # 使用cv2.undistortPoints进行畸变校正
        undistorted_points = cv2.undistortPoints(pixel_points.reshape(-1, 1, 2), 
                                               intrinsics_matrix, 
                                               distortion_coeffs, 
                                               P=intrinsics_matrix)
        pixel_points = undistorted_points.reshape(-1, 2)
    
    # 手动计算归一化坐标
    fx = intrinsics_matrix[0, 0]
    fy = intrinsics_matrix[1, 1]
    cx = intrinsics_matrix[0, 2]
    cy = intrinsics_matrix[1, 2]
    
    normalized_points = np.zeros_like(pixel_points, dtype=np.float32)
    normalized_points[:, 0] = (pixel_points[:, 0] - cx) / fx  # x = (u - cx) / fx
    normalized_points[:, 1] = (pixel_points[:, 1] - cy) / fy  # y = (v - cy) / fy
    
    result = normalized_points.reshape(-1, 2)
    
    if len(result) == 1:
        logger.info(f"Pixel to normalized conversion: {pixel_points.reshape(-1, 2)[0]} -> {result[0]}")
    
    return result