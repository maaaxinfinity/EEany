import cv2
import numpy as np

def perspective_transform(image, src_points, dst_points=None, output_size=None):
    """
    对图像进行透视变换
    
    Args:
        image: 输入图像 (numpy array)
        src_points: 源图像中的四个点坐标，格式为 [[x1,y1], [x2,y2], [x3,y3], [x4,y4]]
        dst_points: 目标图像中的四个点坐标，如果为None则使用标准矩形
        output_size: 输出图像大小 (width, height)，如果为None则自动计算
        
    Returns:
        warped_image: 透视变换后的图像
        transform_matrix: 变换矩阵
    """
    
    # 确保输入点是numpy数组
    src_points = np.array(src_points, dtype=np.float32)
    
    # 如果没有指定目标点，使用标准矩形
    if dst_points is None:
        # 计算源点的边界框
        x_coords = src_points[:, 0]
        y_coords = src_points[:, 1]
        
        min_x, max_x = np.min(x_coords), np.max(x_coords)
        min_y, max_y = np.min(y_coords), np.max(y_coords)
        
        # 创建标准矩形目标点
        dst_points = np.array([
            [min_x, min_y],  # 左上
            [max_x, min_y],  # 右上
            [max_x, max_y],  # 右下
            [min_x, max_y]   # 左下
        ], dtype=np.float32)
    else:
        dst_points = np.array(dst_points, dtype=np.float32)
    
    # 如果没有指定输出大小，使用目标点的边界框
    if output_size is None:
        x_coords = dst_points[:, 0]
        y_coords = dst_points[:, 1]
        width = int(np.max(x_coords) - np.min(x_coords))
        height = int(np.max(y_coords) - np.min(y_coords))
        output_size = (width, height)
    
    # 计算透视变换矩阵
    transform_matrix = cv2.getPerspectiveTransform(src_points, dst_points)
    
    # 执行透视变换
    warped_image = cv2.warpPerspective(image, transform_matrix, output_size)
    
    return warped_image, transform_matrix

def perspective_transform_to_rectangle(image, src_points, target_width=None, target_height=None):
    """
    将图像透视变换到标准矩形
    
    Args:
        image: 输入图像
        src_points: 源图像中的四个点坐标
        target_width: 目标宽度，如果为None则自动计算
        target_height: 目标高度，如果为None则自动计算
        
    Returns:
        warped_image: 透视变换后的矩形图像
    """
    
    src_points = np.array(src_points, dtype=np.float32)
    
    # 计算源点的边界框
    x_coords = src_points[:, 0]
    y_coords = src_points[:, 1]
    
    min_x, max_x = np.min(x_coords), np.max(x_coords)
    min_y, max_y = np.min(y_coords), np.max(y_coords)
    
    # 如果未指定目标尺寸，使用源点的边界框尺寸
    if target_width is None:
        target_width = int(max_x - min_x)
    if target_height is None:
        target_height = int(max_y - min_y)
    
    # 创建标准矩形目标点
    dst_points = np.array([
        [0, 0],                    # 左上
        [target_width, 0],         # 右上
        [target_width, target_height],  # 右下
        [0, target_height]         # 左下
    ], dtype=np.float32)
    
    # 执行透视变换
    warped_image, _ = perspective_transform(image, src_points, dst_points, (target_width, target_height))
    
    return warped_image

def order_points(pts):
    """
    对四个点进行排序，返回顺序为：左上、右上、右下、左下
    
    Args:
        pts: 四个点的坐标 [[x1,y1], [x2,y2], [x3,y3], [x4,y4]]
        
    Returns:
        ordered_pts: 排序后的点坐标
    """
    pts = np.array(pts)
    
    # 计算每个点的坐标和
    rect = np.zeros((4, 2), dtype=np.float32)
    
    # 左上点：坐标和最小
    s = pts.sum(axis=1)
    rect[0] = pts[np.argmin(s)]
    
    # 右下点：坐标和最大
    rect[2] = pts[np.argmax(s)]
    
    # 计算每个点的坐标差
    diff = np.diff(pts, axis=1)
    
    # 右上点：坐标差最小
    rect[1] = pts[np.argmin(diff)]
    
    # 左下点：坐标差最大
    rect[3] = pts[np.argmax(diff)]
    
    return rect

def perspective_transform_auto_order(image, src_points, dst_points=None, output_size=None):
    """
    自动排序点的透视变换
    
    Args:
        image: 输入图像
        src_points: 源图像中的四个点坐标（无需特定顺序）
        dst_points: 目标图像中的四个点坐标
        output_size: 输出图像大小
        
    Returns:
        warped_image: 透视变换后的图像
        transform_matrix: 变换矩阵
    """
    
    # 自动排序源点
    ordered_src_points = order_points(src_points)
    
    # 如果提供了目标点，也进行排序
    if dst_points is not None:
        ordered_dst_points = order_points(dst_points)
    else:
        ordered_dst_points = None
    
    # 执行透视变换
    return perspective_transform(image, ordered_src_points, ordered_dst_points, output_size)

def map_points_back_to_original(warped_points, transform_matrix):
    """
    将透视变换后图像上的点映射回原始图像坐标
    
    Args:
        warped_points: 透视变换后图像上的点坐标，格式为 [[x1,y1], [x2,y2], ...] 或单个点 [x,y]
        transform_matrix: 透视变换矩阵 (3x3)
        
    Returns:
        original_points: 原始图像上的对应点坐标
    """
    
    # 确保输入是numpy数组
    warped_points = np.array(warped_points, dtype=np.float32)
    
    # 处理单个点的情况
    if warped_points.ndim == 1:
        warped_points = warped_points.reshape(1, 2)
        single_point = True
    else:
        single_point = False
    
    # 计算逆变换矩阵
    inverse_matrix = np.linalg.inv(transform_matrix)
    
    # 将点转换为齐次坐标 (添加z=1)
    homogeneous_points = np.column_stack([warped_points, np.ones(len(warped_points))])
    
    # 应用逆变换
    original_homogeneous = (inverse_matrix @ homogeneous_points.T).T
    
    # 转换回笛卡尔坐标 (除以z坐标)
    original_points = original_homogeneous[:, :2] / original_homogeneous[:, 2:3]
    
    # 如果输入是单个点，返回单个点
    if single_point:
        return original_points[0]
    
    return original_points

def map_points_forward_to_warped(original_points, transform_matrix):
    """
    将原始图像上的点映射到透视变换后的图像坐标
    
    Args:
        original_points: 原始图像上的点坐标，格式为 [[x1,y1], [x2,y2], ...] 或单个点 [x,y]
        transform_matrix: 透视变换矩阵 (3x3)
        
    Returns:
        warped_points: 透视变换后图像上的对应点坐标
    """
    
    # 确保输入是numpy数组
    original_points = np.array(original_points, dtype=np.float32)
    
    # 处理单个点的情况
    if original_points.ndim == 1:
        original_points = original_points.reshape(1, 2)
        single_point = True
    else:
        single_point = False
    
    # 将点转换为齐次坐标 (添加z=1)
    homogeneous_points = np.column_stack([original_points, np.ones(len(original_points))])
    
    # 应用变换
    warped_homogeneous = (transform_matrix @ homogeneous_points.T).T
    
    # 转换回笛卡尔坐标 (除以z坐标)
    warped_points = warped_homogeneous[:, :2] / warped_homogeneous[:, 2:3]
    
    # 如果输入是单个点，返回单个点
    if single_point:
        return warped_points[0]
    
    return warped_points

def perspective_transform_with_point_mapping(image, src_points, dst_points=None, output_size=None):
    """
    透视变换并返回变换矩阵，便于后续点映射
    
    Args:
        image: 输入图像
        src_points: 源图像中的四个点坐标
        dst_points: 目标图像中的四个点坐标
        output_size: 输出图像大小
        
    Returns:
        warped_image: 透视变换后的图像
        transform_matrix: 变换矩阵
        inverse_matrix: 逆变换矩阵
    """
    
    # 执行透视变换
    warped_image, transform_matrix = perspective_transform(image, src_points, dst_points, output_size)
    
    # 计算逆变换矩阵
    inverse_matrix = np.linalg.inv(transform_matrix)
    
    return warped_image, transform_matrix, inverse_matrix
