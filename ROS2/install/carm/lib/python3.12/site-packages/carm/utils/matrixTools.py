import numpy as np

# 矩阵转换为四元数
def matrix_to_quaternion(matrix):
    """
    将3x3旋转矩阵转换为四元数 [w, x, y, z]
    
    Args:
        matrix: 3x3旋转矩阵
        
    Returns:
        quaternion: [w, x, y, z] 四元数
    """
    matrix = np.array(matrix)
    
    # 计算矩阵的迹
    trace = np.trace(matrix)
    
    if trace > 0:
        S = np.sqrt(trace + 1.0) * 2
        w = 0.25 * S
        x = (matrix[2, 1] - matrix[1, 2]) / S
        y = (matrix[0, 2] - matrix[2, 0]) / S
        z = (matrix[1, 0] - matrix[0, 1]) / S
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        S = np.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2
        w = (matrix[2, 1] - matrix[1, 2]) / S
        x = 0.25 * S
        y = (matrix[0, 1] + matrix[1, 0]) / S
        z = (matrix[0, 2] + matrix[2, 0]) / S
    elif matrix[1, 1] > matrix[2, 2]:
        S = np.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2
        w = (matrix[0, 2] - matrix[2, 0]) / S
        x = (matrix[0, 1] + matrix[1, 0]) / S
        y = 0.25 * S
        z = (matrix[1, 2] + matrix[2, 1]) / S
    else:
        S = np.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2
        w = (matrix[1, 0] - matrix[0, 1]) / S
        x = (matrix[0, 2] + matrix[2, 0]) / S
        y = (matrix[1, 2] + matrix[2, 1]) / S
        z = 0.25 * S
    
    return np.array([w, x, y, z])

# 四元数转换为矩阵
def quaternion_to_matrix(quaternion):
    """
    将四元数 [w, x, y, z] 转换为3x3旋转矩阵
    
    Args:
        quaternion: [w, x, y, z] 四元数
        
    Returns:
        matrix: 3x3旋转矩阵
    """
    quaternion = np.array(quaternion)
    
    # 归一化四元数
    quaternion = quaternion / np.linalg.norm(quaternion)
    
    w, x, y, z = quaternion
    
    # 计算旋转矩阵
    matrix = np.array([
        [1 - 2*y*y - 2*z*z,     2*x*y - 2*w*z,     2*x*z + 2*w*y],
        [    2*x*y + 2*w*z, 1 - 2*x*x - 2*z*z,     2*y*z - 2*w*x],
        [    2*x*z - 2*w*y,     2*y*z + 2*w*x, 1 - 2*x*x - 2*y*y]
    ])
    
    return matrix
