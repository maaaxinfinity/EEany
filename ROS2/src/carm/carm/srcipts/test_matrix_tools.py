import numpy as np
import sys
import os

# Add the parent directory to Python path
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from utils.matrixTools import matrix_to_quaternion, quaternion_to_matrix

def test_conversions():
    """测试矩阵和四元数转换函数"""
    
    # 测试1: 单位矩阵 (无旋转)
    print("测试1: 单位矩阵")
    identity_matrix = np.eye(3)
    quat = matrix_to_quaternion(identity_matrix)
    matrix_back = quaternion_to_matrix(quat)
    
    print(f"原始矩阵:\n{identity_matrix}")
    print(f"转换的四元数: {quat}")
    print(f"四元数转回的矩阵:\n{matrix_back}")
    print(f"误差: {np.linalg.norm(identity_matrix - matrix_back):.2e}")
    print()
    
    # 测试2: 绕Z轴旋转90度
    print("测试2: 绕Z轴旋转90度")
    angle = np.pi / 2  # 90度
    cos_a, sin_a = np.cos(angle), np.sin(angle)
    rotation_z = np.array([
        [cos_a, -sin_a, 0],
        [sin_a,  cos_a, 0],
        [0,      0,     1]
    ])
    
    quat = matrix_to_quaternion(rotation_z)
    matrix_back = quaternion_to_matrix(quat)
    
    print(f"原始旋转矩阵:\n{rotation_z}")
    print(f"转换的四元数: {quat}")
    print(f"四元数转回的矩阵:\n{matrix_back}")
    print(f"误差: {np.linalg.norm(rotation_z - matrix_back):.2e}")
    print()
    
    # 测试3: 随机旋转矩阵
    print("测试3: 随机旋转矩阵")
    # 生成随机旋转矩阵
    random_matrix = np.random.rand(3, 3)
    U, _, Vt = np.linalg.svd(random_matrix)
    random_rotation = U @ Vt
    
    quat = matrix_to_quaternion(random_rotation)
    matrix_back = quaternion_to_matrix(quat)
    
    print(f"随机旋转矩阵:\n{random_rotation}")
    print(f"转换的四元数: {quat}")
    print(f"四元数转回的矩阵:\n{matrix_back}")
    print(f"误差: {np.linalg.norm(random_rotation - matrix_back):.2e}")
    print()
    
    # 测试4: 验证四元数归一化
    print("测试4: 四元数归一化")
    test_quat = np.array([1.0, 2.0, 3.0, 4.0])
    normalized_quat = test_quat / np.linalg.norm(test_quat)
    matrix = quaternion_to_matrix(test_quat)
    quat_back = matrix_to_quaternion(matrix)
    
    print(f"原始四元数: {test_quat}")
    print(f"归一化四元数: {normalized_quat}")
    print(f"转换的矩阵:\n{matrix}")
    print(f"矩阵转回的四元数: {quat_back}")
    print(f"四元数误差: {np.linalg.norm(normalized_quat - quat_back):.2e}")

if __name__ == "__main__":
    test_conversions() 