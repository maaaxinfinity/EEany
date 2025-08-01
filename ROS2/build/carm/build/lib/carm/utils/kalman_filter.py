import numpy as np
import cv2
from typing import List, Tuple, Optional

class CornerKalmanFilter:
    """
    用于平滑四个角点坐标的卡尔曼滤波器
    每个角点使用独立的卡尔曼滤波器进行跟踪
    """
    
    def __init__(self, process_noise=0.01, measurement_noise=1.0, initial_velocity=0.0):
        """
        初始化角点卡尔曼滤波器
        
        Args:
            process_noise: 过程噪声协方差
            measurement_noise: 测量噪声协方差
            initial_velocity: 初始速度
        """
        self.process_noise = process_noise
        self.measurement_noise = measurement_noise
        
        # 为每个角点创建独立的卡尔曼滤波器
        self.kalman_filters = []
        for i in range(4):
            kf = cv2.KalmanFilter(4, 2)  # 状态: [x, y, vx, vy], 测量: [x, y]
            
            # 状态转移矩阵 (位置 + 速度)
            kf.transitionMatrix = np.array([
                [1, 0, 1, 0],  # x = x + vx
                [0, 1, 0, 1],  # y = y + vy
                [0, 0, 1, 0],  # vx = vx
                [0, 0, 0, 1]   # vy = vy
            ], np.float32)
            
            # 测量矩阵 (只测量位置)
            kf.measurementMatrix = np.array([
                [1, 0, 0, 0],  # 测量x
                [0, 1, 0, 0]   # 测量y
            ], np.float32)
            
            # 过程噪声协方差矩阵
            kf.processNoiseCov = np.array([
                [process_noise, 0, 0, 0],
                [0, process_noise, 0, 0],
                [0, 0, process_noise, 0],
                [0, 0, 0, process_noise]
            ], np.float32)
            
            # 测量噪声协方差矩阵
            kf.measurementNoiseCov = np.array([
                [measurement_noise, 0],
                [0, measurement_noise]
            ], np.float32)
            
            # 后验误差协方差矩阵
            kf.errorCovPost = np.array([
                [1, 0, 0, 0],
                [0, 1, 0, 0],
                [0, 0, 1, 0],
                [0, 0, 0, 1]
            ], np.float32) * 10  # 增加初始不确定性
            
            self.kalman_filters.append(kf)
        
        # 初始化状态
        self.initialized = False
        self.last_corners = None
    
    def predict(self) -> np.ndarray:
        """
        预测下一帧的角点位置
        
        Returns:
            predicted_corners: 预测的角点坐标 [4, 2]
        """
        predicted_corners = np.zeros((4, 2), dtype=np.float32)
        
        for i, kf in enumerate(self.kalman_filters):
            prediction = kf.predict()
            predicted_corners[i] = prediction[:2].flatten()  # 只取位置信息并展平
        
        return predicted_corners
    
    def update(self, corners: np.ndarray) -> np.ndarray:
        """
        使用新的测量值更新滤波器
        
        Args:
            corners: 当前帧检测到的角点坐标 [4, 2]
            
        Returns:
            filtered_corners: 滤波后的角点坐标 [4, 2]
        """
        if corners is None or len(corners) != 4:
            return corners
        
        corners = np.array(corners, dtype=np.float32)
        filtered_corners = np.zeros((4, 2), dtype=np.float32)
        
        # 如果是第一次更新，初始化所有滤波器
        if not self.initialized:
            for i, kf in enumerate(self.kalman_filters):
                kf.statePost = np.array([
                    [corners[i, 0]],  # x
                    [corners[i, 1]],  # y
                    [0],              # vx
                    [0]               # vy
                ], np.float32)
                # 重置误差协方差矩阵
                kf.errorCovPost = np.eye(4, dtype=np.float32) * 10
            self.initialized = True
            self.last_corners = corners.copy()
            return corners
        
        # 更新每个角点的滤波器
        for i, kf in enumerate(self.kalman_filters):
            measurement = np.array([[corners[i, 0]], [corners[i, 1]]], np.float32)
            kf.correct(measurement)
            filtered_corners[i] = kf.statePost[:2].flatten()
        
        self.last_corners = filtered_corners.copy()
        return filtered_corners
    
    def predict_and_update(self, corners: np.ndarray) -> np.ndarray:
        """
        预测并更新的组合操作（推荐使用）
        
        Args:
            corners: 当前帧检测到的角点坐标 [4, 2]
            
        Returns:
            filtered_corners: 滤波后的角点坐标 [4, 2]
        """
        try:
            # 先预测
            predicted = self.predict()
            
            # 再更新
            filtered = self.update(corners)
            
            return filtered
        except Exception as e:
            print(f"Kalman filter error: {e}")
            # 如果出错，返回原始角点
            return corners if corners is not None else None
    
    def reset(self):
        """重置所有滤波器状态"""
        self.initialized = False
        self.last_corners = None
        for kf in self.kalman_filters:
            kf.statePost = np.zeros((4, 1), np.float32)
            kf.errorCovPost = np.eye(4, dtype=np.float32)


class FastCornerSmoother:
    """
    快速角点平滑器 - 使用简单的指数移动平均
    适用于需要更低计算复杂度的场景
    """
    
    def __init__(self, alpha=0.7, min_distance=5.0):
        """
        初始化快速角点平滑器
        
        Args:
            alpha: 平滑因子 (0-1)，越大越平滑
            min_distance: 最小距离阈值，用于检测异常值
        """
        self.alpha = alpha
        self.min_distance = min_distance
        self.last_corners = None
        self.initialized = False
    
    def predict_and_update(self, corners: np.ndarray) -> np.ndarray:
        """
        预测并更新的组合操作（与卡尔曼滤波器接口一致）
        
        Args:
            corners: 当前帧检测到的角点坐标 [4, 2]
            
        Returns:
            smoothed_corners: 平滑后的角点坐标 [4, 2]
        """
        return self.smooth(corners)
    
    def smooth(self, corners: np.ndarray) -> np.ndarray:
        """
        平滑角点坐标
        
        Args:
            corners: 当前帧检测到的角点坐标 [4, 2]
            
        Returns:
            smoothed_corners: 平滑后的角点坐标 [4, 2]
        """
        if corners is None or len(corners) != 4:
            return corners
        
        corners = np.array(corners, dtype=np.float32)
        
        # 如果是第一次，直接返回
        if not self.initialized:
            self.last_corners = corners.copy()
            self.initialized = True
            return corners
        
        # 检查异常值
        distances = np.linalg.norm(corners - self.last_corners, axis=1)
        valid_mask = distances < self.min_distance
        
        # 对异常值使用较小的平滑因子
        alpha_adjusted = np.where(valid_mask, self.alpha, self.alpha * 0.3)
        
        # 指数移动平均
        smoothed_corners = (alpha_adjusted[:, np.newaxis] * corners + 
                          (1 - alpha_adjusted[:, np.newaxis]) * self.last_corners)
        
        self.last_corners = smoothed_corners.copy()
        return smoothed_corners
    
    def reset(self):
        """重置平滑器状态"""
        self.last_corners = None
        self.initialized = False


def create_corner_smoother(method='kalman', **kwargs):
    """
    创建角点平滑器的工厂函数
    
    Args:
        method: 平滑方法 ('kalman' 或 'fast')
        **kwargs: 传递给具体平滑器的参数
        
    Returns:
        smoother: 角点平滑器实例
    """
    if method.lower() == 'kalman':
        return CornerKalmanFilter(**kwargs)
    elif method.lower() == 'fast':
        return FastCornerSmoother(**kwargs)
    else:
        raise ValueError(f"Unknown smoothing method: {method}")


class VelocityKalmanFilter:
    """
    用于平滑6维相机速度向量V_c的卡尔曼滤波器
    状态: [vx, vy, vz, ωx, ωy, ωz]
    测量: [vx, vy, vz, ωx, ωy, ωz]
    """
    
    def __init__(self, process_noise=0.01, measurement_noise=0.1):
        """
        初始化速度卡尔曼滤波器
        
        Args:
            process_noise: 过程噪声协方差
            measurement_noise: 测量噪声协方差
        """
        self.process_noise = process_noise
        self.measurement_noise = measurement_noise
        
        # 创建6维卡尔曼滤波器
        self.kf = cv2.KalmanFilter(6, 6)  # 状态: [vx, vy, vz, ωx, ωy, ωz], 测量: [vx, vy, vz, ωx, ωy, ωz]
        
        # 状态转移矩阵 (假设速度在短时间内保持恒定)
        self.kf.transitionMatrix = np.eye(6, dtype=np.float32)
        
        # 测量矩阵 (直接测量所有6个速度分量)
        self.kf.measurementMatrix = np.eye(6, dtype=np.float32)
        
        # 过程噪声协方差矩阵
        self.kf.processNoiseCov = np.eye(6, dtype=np.float32) * process_noise
        
        # 测量噪声协方差矩阵
        self.kf.measurementNoiseCov = np.eye(6, dtype=np.float32) * measurement_noise
        
        # 后验误差协方差矩阵
        self.kf.errorCovPost = np.eye(6, dtype=np.float32) * 10  # 增加初始不确定性
        
        # 初始化状态
        self.initialized = False
        self.last_velocity = None
    
    def predict(self) -> np.ndarray:
        """
        预测下一帧的速度向量
        
        Returns:
            predicted_velocity: 预测的6维速度向量 [vx, vy, vz, ωx, ωy, ωz]
        """
        prediction = self.kf.predict()
        return prediction.flatten()
    
    def update(self, velocity: np.ndarray) -> np.ndarray:
        """
        使用新的测量值更新滤波器
        
        Args:
            velocity: 当前帧计算出的6维速度向量 [vx, vy, vz, ωx, ωy, ωz]
            
        Returns:
            filtered_velocity: 滤波后的6维速度向量 [vx, vy, vz, ωx, ωy, ωz]
        """
        if velocity is None or len(velocity) != 6:
            return velocity
        
        velocity = np.array(velocity, dtype=np.float32)
        
        # 如果是第一次更新，初始化滤波器
        if not self.initialized:
            self.kf.statePost = velocity.reshape(6, 1)
            self.kf.errorCovPost = np.eye(6, dtype=np.float32) * 10
            self.initialized = True
            self.last_velocity = velocity.copy()
            return velocity
        
        # 更新滤波器
        measurement = velocity.reshape(6, 1)
        self.kf.correct(measurement)
        filtered_velocity = self.kf.statePost.flatten()
        
        self.last_velocity = filtered_velocity.copy()
        return filtered_velocity
    
    def predict_and_update(self, velocity: np.ndarray) -> np.ndarray:
        """
        预测并更新的组合操作（推荐使用）
        
        Args:
            velocity: 当前帧计算出的6维速度向量 [vx, vy, vz, ωx, ωy, ωz]
            
        Returns:
            filtered_velocity: 滤波后的6维速度向量 [vx, vy, vz, ωx, ωy, ωz]
        """
        try:
            # 先预测
            predicted = self.predict()
            
            # 再更新
            filtered = self.update(velocity)
            
            return filtered
        except Exception as e:
            print(f"Velocity Kalman filter error: {e}")
            # 如果出错，返回原始速度
            return velocity if velocity is not None else None
    
    def reset(self):
        """重置滤波器状态"""
        self.initialized = False
        self.last_velocity = None
        self.kf.statePost = np.zeros((6, 1), np.float32)
        self.kf.errorCovPost = np.eye(6, dtype=np.float32)
    
    def get_velocity_components(self, velocity: np.ndarray) -> tuple:
        """
        分解速度向量为平移和旋转分量
        
        Args:
            velocity: 当前帧计算出的6维速度向量 [vx, vy, vz, ωx, ωy, ωz]
            
        Returns:
            linear_velocity: 平移速度 [vx, vy, vz]
            angular_velocity: 旋转速度 [ωx, ωy, ωz]
        """
        if velocity is None or len(velocity) != 6:
            return None, None
        
        linear_velocity = velocity[:3]   # [vx, vy, vz]
        angular_velocity = velocity[3:]  # [ωx, ωy, ωz]
        
        return linear_velocity, angular_velocity
