import cv2
import numpy as np
from typing import List, Tuple, Optional

def approximate_contour_to_rectangle(contour, epsilon_factor=0.02, min_vertices=4, max_vertices=4):
    """
    将轮廓近似为矩形，返回四个角点
    
    Args:
        contour: 输入轮廓
        epsilon_factor: 近似精度因子 (0.01-0.1)
        min_vertices: 最小顶点数
        max_vertices: 最大顶点数
        
    Returns:
        corners: 四个角点坐标，如果失败返回None
    """
    if contour is None or len(contour) < 3:
        return None
    
    # 计算轮廓周长
    perimeter = cv2.arcLength(contour, True)
    
    # 使用多边形近似
    epsilon = epsilon_factor * perimeter
    approx = cv2.approxPolyDP(contour, epsilon, True)
    
    # 如果顶点数不在合理范围内，调整epsilon
    while len(approx) < min_vertices and epsilon > 0.001:
        epsilon *= 0.5
        approx = cv2.approxPolyDP(contour, epsilon, True)
    
    while len(approx) > max_vertices and epsilon < 0.1:
        epsilon *= 2.0
        approx = cv2.approxPolyDP(contour, epsilon, True)
    
    # 如果顶点数不是4，尝试强制近似为4个点
    if len(approx) != 4:
        # 使用凸包
        hull = cv2.convexHull(contour)
        epsilon = 0.02 * cv2.arcLength(hull, True)
        approx = cv2.approxPolyDP(hull, epsilon, True)
        
        # 如果还是不是4个点，使用最小外接矩形的角点
        if len(approx) != 4:
            rect = cv2.minAreaRect(contour)
            box = cv2.boxPoints(rect)
            return box.astype(np.int32)
    
    return approx.reshape(-1, 2)

def order_corners_clockwise(corners):
    """
    将四个角点按顺时针顺序排列：左上、右上、右下、左下
    
    Args:
        corners: 四个角点坐标
        
    Returns:
        ordered_corners: 排序后的角点
    """
    if corners is None or len(corners) != 4:
        return corners
    
    # 计算质心
    center = np.mean(corners, axis=0)
    
    # 计算每个角点相对于质心的角度
    angles = []
    for corner in corners:
        angle = np.arctan2(corner[1] - center[1], corner[0] - center[0])
        angles.append(angle)
    
    # 根据角度排序
    sorted_indices = np.argsort(angles)
    ordered_corners = corners[sorted_indices]
    
    return ordered_corners

def get_rectangle_corners_simple(contour, method='approx'):
    """
    获取轮廓的矩形角点（简化版本）
    
    Args:
        contour: 输入轮廓
        method: 方法选择 ('approx', 'min_area', 'bounding')
        
    Returns:
        corners: 四个角点坐标
        method_used: 使用的方法
    """
    if contour is None or len(contour) < 3:
        return None, None
    
    if method == 'approx':
        # 使用多边形近似
        corners = approximate_contour_to_rectangle(contour)
        if corners is not None and len(corners) == 4:
            corners = order_corners_clockwise(corners)
            return corners, 'approx'
    
    if method == 'min_area' or method == 'approx':
        # 使用最小外接矩形
        try:
            rect = cv2.minAreaRect(contour)
            box = cv2.boxPoints(rect)
            corners = order_corners_clockwise(box.astype(np.int32))
            return corners, 'min_area'
        except:
            pass
    
    if method == 'bounding' or method == 'min_area' or method == 'approx':
        # 使用边界矩形
        try:
            x, y, w, h = cv2.boundingRect(contour)
            corners = np.array([
                [x, y],           # 左上
                [x + w, y],       # 右上
                [x + w, y + h],   # 右下
                [x, y + h]        # 左下
            ], dtype=np.int32)
            return corners, 'bounding'
        except:
            pass
    
    return None, None

def calculate_rectangle_properties(corners):
    """
    计算矩形的属性
    
    Args:
        corners: 四个角点坐标
        
    Returns:
        properties: 包含矩形属性的字典
    """
    if corners is None or len(corners) != 4:
        return None
    
    # 计算边长
    sides = []
    for i in range(4):
        pt1 = corners[i]
        pt2 = corners[(i + 1) % 4]
        side_length = np.sqrt((pt2[0] - pt1[0])**2 + (pt2[1] - pt1[1])**2)
        sides.append(side_length)
    
    # 计算面积
    area = sides[0] * sides[1]  # 假设是矩形
    
    # 计算中心点
    center = np.mean(corners, axis=0)
    
    # 计算长宽比
    width = max(sides[0], sides[1])
    height = min(sides[0], sides[1])
    aspect_ratio = width / height if height > 0 else 0
    
    properties = {
        'corners': corners,
        'center': center,
        'sides': sides,
        'area': area,
        'width': width,
        'height': height,
        'aspect_ratio': aspect_ratio
    }
    
    return properties

def visualize_rectangle_approximation(image, contour, corners, method_used):
    """
    可视化矩形近似结果
    
    Args:
        image: 输入图像
        contour: 原始轮廓
        corners: 近似后的角点
        method_used: 使用的方法
        
    Returns:
        result_image: 可视化结果图像
    """
    if image is None:
        return None
    
    # 创建彩色图像
    if len(image.shape) == 2:
        result_image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    else:
        result_image = image.copy()
    
    # 绘制原始轮廓
    cv2.drawContours(result_image, [contour], -1, (0, 255, 0), 2)
    
    if corners is not None and len(corners) == 4:
        # 绘制近似矩形的边线
        for i in range(4):
            pt1 = tuple(corners[i])
            pt2 = tuple(corners[(i + 1) % 4])
            cv2.line(result_image, pt1, pt2, (0, 0, 255), 2)
        
        # 绘制角点
        for i, corner in enumerate(corners):
            cv2.circle(result_image, tuple(corner), 5, (255, 0, 0), -1)
            cv2.putText(result_image, str(i), 
                       (corner[0] + 10, corner[1] - 10),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        
        # 计算并绘制中心点
        center = np.mean(corners, axis=0).astype(int)
        cv2.circle(result_image, tuple(center), 8, (0, 255, 255), -1)
        cv2.putText(result_image, 'C', 
                   (center[0] + 10, center[1] + 10),
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        
        # 显示使用的方法
        cv2.putText(result_image, f"Method: {method_used}", 
                   (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    
    return result_image

def test_polygon_approximation(contour):
    """
    测试多边形近似方法
    
    Args:
        contour: 输入轮廓
        
    Returns:
        results: 不同方法的结果
    """
    results = {}
    
    # 测试不同方法
    methods = ['approx', 'min_area', 'bounding']
    
    for method in methods:
        corners, method_used = get_rectangle_corners_simple(contour, method)
        if corners is not None:
            properties = calculate_rectangle_properties(corners)
            results[method] = {
                'corners': corners,
                'method_used': method_used,
                'properties': properties
            }
    
    return results

def draw_corners(contour_image, corners):
    if corners is not None and len(corners) == 4:
        # 可视化近似矩形 绘制角点,先对角点进行排序
        corners = order_corners_clockwise(corners)
        for i in range(4):
            # 确保坐标是整数
            corner_point = (int(corners[i][0]), int(corners[i][1]))
            cv2.circle(contour_image, corner_point, 5, (0, 0, 255), -1)
            cv2.putText(contour_image, str(i), corner_point, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        
        # 绘制中心点
        center = np.mean(corners, axis=0).astype(int)
        center_point = (int(center[0]), int(center[1]))
        cv2.circle(contour_image, center_point, 8, (0, 255, 255), -1)
    
    return contour_image, corners,center_point

def get_most_rectangular_contour(contours, image_shape=None,
                                 min_area_ratio=0.005, # 最小面积占图像总面积的比例，可以设小一点以捕获所有潜在目标
                                 max_area_ratio=0.9,   # 最大面积占图像总面积的比例
                                 aspect_ratio_range=(0.3, 3.0), # 允许更宽泛的长宽比，以适应各种矩形和透视
                                 min_rectangularity=0.5, # 矩形度，可以相对放宽，因为我们是“找最接近”
                                 min_convexity=0.95    # 凸度，保持较高要求
                                ):
    """
    从多个轮廓中找出最接近矩形的那个轮廓。

    Args:
        contours (list): 包含多个OpenCV轮廓的列表。
        image_shape (tuple): 原始图像的形状 (height, width)，用于计算面积比例。
        min_area_ratio (float): 最小允许轮廓面积占图像总面积的比例。
        max_area_ratio (float): 最大允许轮廓面积占图像总面积的比例。
        aspect_ratio_range (tuple): (min_ratio, max_ratio) 允许的长宽比范围。
        min_rectangularity (float): 最小矩形度阈值。
        min_convexity (float): 最小凸度阈值。

    Returns:
        tuple: (best_contour, best_corners) 最近似矩形的原始轮廓及其四个角点坐标。
               如果未找到，则返回 (None, None)。
    """
    
    best_contour = None
    best_corners = None
    max_rectangularity_score = -1.0 # 初始化一个负值，以便任何有效矩形度都能更新它

    if not contours:
        return None, None

    total_image_area = image_shape[0] * image_shape[1] if image_shape else 1 # 避免除以零

    for contour in contours:
        # 1. 面积筛选
        area = cv2.contourArea(contour)
        if image_shape:
            if not (min_area_ratio * total_image_area <= area <= max_area_ratio * total_image_area):
                continue
        else: # 如果没有提供图像形状，则使用固定像素面积 (需要根据你的实际图像大小调整)
            # 这里为演示提供一个默认值，实际应用中强烈建议传入 image_shape
            if not (area >= 100 and area <= 500000): 
                continue

        # 2. 凸性筛选 (矩形一定是凸的)
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)
        if hull_area == 0:
            continue
        convexity = float(area) / hull_area
        if convexity < min_convexity:
            continue

        # 3. 获取最小外接矩形参数并计算矩形度及长宽比
        # 这一步是获取矩形信息的鲁棒方法
        rect_params = cv2.minAreaRect(contour)
        width, height = rect_params[1] # (width, height) from minAreaRect

        if width == 0 or height == 0:
            continue
        
        # 计算矩形度
        rectangularity = area / (width * height) # 轮廓面积 / 最小外接矩形面积
        if rectangularity < min_rectangularity: # 初步过滤掉矩形度太低的
            continue

        # 计算长宽比
        # 确保 width 是较长边，height 是较短边，便于计算长宽比
        if width < height:
            width, height = height, width
        aspect_ratio = width / height
        
        if not (aspect_ratio_range[0] <= aspect_ratio <= aspect_ratio_range[1]):
            continue
        
        # 4. 如果轮廓通过了以上基本筛选，计算其“矩形度得分”
        # 这里可以使用 rectangularity 作为主要得分，也可以考虑加入其他因素
        # 例如：得分 = rectangularity * convexity * (1 - abs(aspect_ratio_deviation))
        # 简单起见，我们优先使用 rectangularity 作为核心评分
        current_rectangularity_score = rectangularity # 越接近1越好

        # 5. 更新最佳矩形
        if current_rectangularity_score > max_rectangularity_score:
            max_rectangularity_score = current_rectangularity_score
            best_contour = contour # 保留原始轮廓
            
            # 同时计算并保存最佳轮廓的角点
            box_points = cv2.boxPoints(rect_params)
            best_corners = np.intp(box_points) # 转换为整数像素坐标

    return best_contour, best_corners
