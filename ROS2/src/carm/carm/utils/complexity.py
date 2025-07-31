import cv2
import numpy as np

def rectangle_filter_by_perimeter(binary_image, min_perimeter=50, max_perimeter=1000, aspect_ratio_range=(0.5, 2.0)):
    """
    基于等周长特性筛选矩形轮廓
    
    参数:
    binary_image: 输入的二值图像
    min_perimeter: 最小周长阈值
    max_perimeter: 最大周长阈值
    aspect_ratio_range: 长宽比范围 (min_ratio, max_ratio)
    
    返回:
    filtered_mask: 过滤后的二值掩膜，只包含符合矩形特征的轮廓
    """
    # 确保输入是二值图像
    if len(binary_image.shape) > 2:
        # 如果是彩色图像，转换为灰度
        gray = cv2.cvtColor(binary_image, cv2.COLOR_BGR2GRAY)
        # 二值化
        _, binary = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY)
    else:
        binary = binary_image.copy()
    
    # 查找轮廓
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    # 创建空白掩膜
    filtered_mask = np.zeros_like(binary)
    
    # 遍历所有轮廓
    for contour in contours:
        # 计算轮廓周长
        perimeter = cv2.arcLength(contour, True)
        
        # 检查周长是否在指定范围内
        if min_perimeter <= perimeter <= max_perimeter:
            # 计算轮廓的边界矩形
            x, y, w, h = cv2.boundingRect(contour)
            
            # 计算长宽比
            aspect_ratio = w / h if h > 0 else 0
            
            # 检查长宽比是否在合理范围内（避免过于细长的形状）
            if aspect_ratio_range[0] <= aspect_ratio <= aspect_ratio_range[1]:
                # 计算轮廓面积
                area = cv2.contourArea(contour)
                
                # 计算边界矩形面积
                rect_area = w * h
                
                # 计算轮廓面积与边界矩形面积的比值（矩形度）
                # 越接近1，越像矩形
                if rect_area > 0:
                    rectangularity = area / rect_area
                    
                    # 如果矩形度大于0.7，认为是矩形
                    if rectangularity > 0.7:
                        # 将符合条件的轮廓填充为白色
                        cv2.fillPoly(filtered_mask, [contour], 255)
    
    return filtered_mask

def rectangle_filter_by_edge_complexity(binary_image, min_area=100, max_complexity=0.3, min_rectangularity=0.6):
    """
    基于边缘复杂度筛选矩形轮廓，只返回最大的符合条件矩形
    
    参数:
    binary_image: 输入的二值图像
    min_area: 最小面积阈值
    max_complexity: 最大边缘复杂度阈值（越小越简单，越像矩形）
    min_rectangularity: 最小矩形度阈值
    
    返回:
    filtered_mask: 过滤后的二值掩膜，只包含最大的符合矩形特征的轮廓
    """
    # 确保输入是二值图像
    if len(binary_image.shape) > 2:
        # 如果是彩色图像，转换为灰度
        gray = cv2.cvtColor(binary_image, cv2.COLOR_BGR2GRAY)
        # 二值化
        _, binary = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY)
    else:
        binary = binary_image.copy()
    
    # 查找轮廓
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    # 创建空白掩膜
    filtered_mask = np.zeros_like(binary)
    
    # 存储符合条件的轮廓信息
    valid_contours = []
    
    # 遍历所有轮廓
    for contour in contours:
        # 计算轮廓面积
        area = cv2.contourArea(contour)
        
        # 检查面积是否大于最小阈值
        if area >= min_area:
            # 计算轮廓周长
            perimeter = cv2.arcLength(contour, True)
            
            # 计算边界矩形
            x, y, w, h = cv2.boundingRect(contour)
            rect_area = w * h
            
            # 计算矩形度
            if rect_area > 0:
                rectangularity = area / rect_area
                
                # 计算边缘复杂度：轮廓周长与边界矩形周长的比值
                # 矩形周长 = 2*(w+h)
                rect_perimeter = 2 * (w + h)
                edge_complexity = perimeter / rect_perimeter if rect_perimeter > 0 else 1.0
                
                # 检查边缘复杂度和矩形度
                if edge_complexity <= max_complexity and rectangularity >= min_rectangularity:
                    valid_contours.append((contour, area))
    
    # 如果找到符合条件的轮廓，只保留面积最大的
    if valid_contours:
        # 按面积排序，取最大的
        valid_contours.sort(key=lambda x: x[1], reverse=True)
        largest_contour = valid_contours[0][0]
        
        # 将最大的符合条件轮廓填充为白色
        cv2.fillPoly(filtered_mask, [largest_contour], 255)
    
    return filtered_mask

def rectangle_filter_multi_criteria(binary_image, min_area=100, max_complexity=0.9, min_rectangularity=0.5,
                                  min_aspect_ratio=0.5, max_aspect_ratio=2.0, max_circularity=0.8,
                                  min_convexity=0.9, max_defect_count=20, max_ellipse_fit=0.9):
    """
    多准则矩形筛选器，结合多个形状特征
    
    参数:
    binary_image: 输入的二值图像
    min_area: 最小面积阈值
    max_complexity: 最大边缘复杂度阈值
    min_rectangularity: 最小矩形度阈值
    min_aspect_ratio: 最小长宽比
    max_aspect_ratio: 最大长宽比
    max_circularity: 最大圆形度阈值
    min_convexity: 最小凸度阈值
    max_defect_count: 最大凸缺陷数量
    max_ellipse_fit: 最大椭圆拟合度
    
    返回:
    filtered_mask: 过滤后的二值掩膜，只包含最大的符合矩形特征的轮廓
    """
    # 确保输入是二值图像
    if len(binary_image.shape) > 2:
        gray = cv2.cvtColor(binary_image, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY)
    else:
        binary = binary_image.copy()
    
    # 查找轮廓
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    # 创建空白掩膜
    filtered_mask = np.zeros_like(binary)
    
    # 存储符合条件的轮廓信息
    valid_contours = []
    
    # 遍历所有轮廓
    for contour in contours:
        # 计算轮廓面积
        area = cv2.contourArea(contour)
        
        # 检查面积是否大于最小阈值
        if area >= min_area:
            # 计算轮廓周长
            perimeter = cv2.arcLength(contour, True)
            
            # 计算边界矩形
            x, y, w, h = cv2.boundingRect(contour)
            rect_area = w * h
            
            # 计算长宽比
            aspect_ratio = w / h if h > 0 else 0
            
            # 计算矩形度
            rectangularity = area / rect_area if rect_area > 0 else 0
            
            # 计算边缘复杂度
            rect_perimeter = 2 * (w + h)
            edge_complexity = perimeter / rect_perimeter if rect_perimeter > 0 else 1.0
            
            # 计算圆形度
            circularity = 4 * np.pi * area / (perimeter * perimeter) if perimeter > 0 else 0
            
            # 计算凸度
            hull = cv2.convexHull(contour)
            hull_area = cv2.contourArea(hull)
            convexity = area / hull_area if hull_area > 0 else 0
            
            # 计算凸缺陷数量
            hull_indices = cv2.convexHull(contour, returnPoints=False)
            if len(hull_indices) > 3:
                try:
                    defects = cv2.convexityDefects(contour, hull_indices)
                    defect_count = len(defects) if defects is not None else 0
                except cv2.error:
                    # 如果轮廓有自相交，无法计算凸缺陷
                    defect_count = 0
            else:
                defect_count = 0
            
            # 计算椭圆拟合度
            if len(contour) >= 5:
                try:
                    ellipse = cv2.fitEllipse(contour)
                    ellipse_area = np.pi * ellipse[1][0] * ellipse[1][1] / 4
                    ellipse_fit_ratio = area / ellipse_area if ellipse_area > 0 else 0
                except:
                    ellipse_fit_ratio = 0
            else:
                ellipse_fit_ratio = 0
            
            # 多准则筛选
            if (edge_complexity <= max_complexity and 
                rectangularity >= min_rectangularity and
                min_aspect_ratio <= aspect_ratio <= max_aspect_ratio and
                circularity <= max_circularity and
                convexity >= min_convexity and
                defect_count <= max_defect_count and
                ellipse_fit_ratio <= max_ellipse_fit):
                
                valid_contours.append((contour, area))
    
    # 如果找到符合条件的轮廓，只保留面积最大的
    if valid_contours:
        # 按面积排序，取最大的
        valid_contours.sort(key=lambda x: x[1], reverse=True)
        largest_contour = valid_contours[0][0]
        
        # 将最大的符合条件轮廓填充为白色
        cv2.fillPoly(filtered_mask, [largest_contour], 255)
    
    return filtered_mask

def rectangle_filter_by_edge_complexity_advanced(binary_image, min_area=100, max_complexity=0.3, 
                                               min_rectangularity=0.6, min_aspect_ratio=0.3, max_aspect_ratio=3.0):
    """
    高级边缘复杂度矩形筛选器，结合多种特征
    
    参数:
    binary_image: 输入的二值图像
    min_area: 最小面积阈值
    max_complexity: 最大边缘复杂度阈值
    min_rectangularity: 最小矩形度阈值
    min_aspect_ratio: 最小长宽比
    max_aspect_ratio: 最大长宽比
    
    返回:
    filtered_mask: 过滤后的二值掩膜
    rectangle_info: 矩形信息列表
    """
    # 确保输入是二值图像
    if len(binary_image.shape) > 2:
        gray = cv2.cvtColor(binary_image, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY)
    else:
        binary = binary_image.copy()
    
    # 查找轮廓
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    # 创建空白掩膜
    filtered_mask = np.zeros_like(binary)
    rectangle_info = []
    
    # 遍历所有轮廓
    for contour in contours:
        # 计算轮廓面积
        area = cv2.contourArea(contour)
        
        # 检查面积是否大于最小阈值
        if area >= min_area:
            # 计算轮廓周长
            perimeter = cv2.arcLength(contour, True)
            
            # 计算边界矩形
            x, y, w, h = cv2.boundingRect(contour)
            rect_area = w * h
            
            # 计算长宽比
            aspect_ratio = w / h if h > 0 else 0
            
            # 检查长宽比是否在合理范围内
            if min_aspect_ratio <= aspect_ratio <= max_aspect_ratio:
                # 计算矩形度
                if rect_area > 0:
                    rectangularity = area / rect_area
                    
                    # 计算边缘复杂度
                    rect_perimeter = 2 * (w + h)
                    edge_complexity = perimeter / rect_perimeter if rect_perimeter > 0 else 1.0
                    
                    # 检查所有条件
                    if (edge_complexity <= max_complexity and 
                        rectangularity >= min_rectangularity):
                        
                        # 将符合条件的轮廓填充为白色
                        cv2.fillPoly(filtered_mask, [contour], 255)
                        
                        # 记录矩形信息
                        rectangle_info.append({
                            'contour': contour,
                            'area': area,
                            'perimeter': perimeter,
                            'rectangularity': rectangularity,
                            'edge_complexity': edge_complexity,
                            'aspect_ratio': aspect_ratio,
                            'bounding_rect': (x, y, w, h)
                        })
    
    return filtered_mask, rectangle_info

def rectangle_filter_advanced(binary_image, min_perimeter=50, max_perimeter=1000, 
                            min_rectangularity=0.7, min_aspect_ratio=0.5, max_aspect_ratio=2.0):
    """
    高级矩形筛选器，结合周长、矩形度和长宽比
    
    参数:
    binary_image: 输入的二值图像
    min_perimeter: 最小周长阈值
    max_perimeter: 最大周长阈值
    min_rectangularity: 最小矩形度阈值
    min_aspect_ratio: 最小长宽比
    max_aspect_ratio: 最大长宽比
    
    返回:
    filtered_mask: 过滤后的二值掩膜
    rectangle_info: 矩形信息列表 [(contour, perimeter, rectangularity, aspect_ratio), ...]
    """
    # 确保输入是二值图像
    if len(binary_image.shape) > 2:
        gray = cv2.cvtColor(binary_image, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY)
    else:
        binary = binary_image.copy()
    
    # 查找轮廓
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    # 创建空白掩膜
    filtered_mask = np.zeros_like(binary)
    rectangle_info = []
    
    # 遍历所有轮廓
    for contour in contours:
        # 计算轮廓周长
        perimeter = cv2.arcLength(contour, True)
        
        # 检查周长是否在指定范围内
        if min_perimeter <= perimeter <= max_perimeter:
            # 计算轮廓的边界矩形
            x, y, w, h = cv2.boundingRect(contour)
            
            # 计算长宽比
            aspect_ratio = w / h if h > 0 else 0
            
            # 检查长宽比是否在合理范围内
            if min_aspect_ratio <= aspect_ratio <= max_aspect_ratio:
                # 计算轮廓面积
                area = cv2.contourArea(contour)
                
                # 计算边界矩形面积
                rect_area = w * h
                
                # 计算矩形度
                if rect_area > 0:
                    rectangularity = area / rect_area
                    
                    # 如果矩形度大于阈值，认为是矩形
                    if rectangularity >= min_rectangularity:
                        # 将符合条件的轮廓填充为白色
                        cv2.fillPoly(filtered_mask, [contour], 255)
                        
                        # 记录矩形信息
                        rectangle_info.append({
                            'contour': contour,
                            'perimeter': perimeter,
                            'rectangularity': rectangularity,
                            'aspect_ratio': aspect_ratio,
                            'area': area,
                            'bounding_rect': (x, y, w, h)
                        })
    
    return filtered_mask, rectangle_info

def get_rectangle_contours(binary_image, min_perimeter=50, max_perimeter=1000):
    """
    获取符合周长条件的矩形轮廓
    
    参数:
    binary_image: 输入的二值图像
    min_perimeter: 最小周长阈值
    max_perimeter: 最大周长阈值
    
    返回:
    rectangle_contours: 符合条件的矩形轮廓列表
    """
    # 确保输入是二值图像
    if len(binary_image.shape) > 2:
        gray = cv2.cvtColor(binary_image, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, 127, 255, cv2.THRESH_BINARY)
    else:
        binary = binary_image.copy()
    
    # 查找轮廓
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    rectangle_contours = []
    
    # 遍历所有轮廓
    for contour in contours:
        # 计算轮廓周长
        perimeter = cv2.arcLength(contour, True)
        
        # 检查周长是否在指定范围内
        if min_perimeter <= perimeter <= max_perimeter:
            # 计算轮廓的边界矩形
            x, y, w, h = cv2.boundingRect(contour)
            
            # 计算轮廓面积
            area = cv2.contourArea(contour)
            
            # 计算边界矩形面积
            rect_area = w * h
            
            # 计算矩形度
            if rect_area > 0:
                rectangularity = area / rect_area
                
                # 如果矩形度大于0.6，认为是矩形
                if rectangularity > 0.6:
                    rectangle_contours.append(contour)
    
    return rectangle_contours

def calculate_contour_complexity(contour):
    """
    计算轮廓的边缘复杂度等数据
    
    参数:
    contour: 输入的轮廓
    
    返回:
    complexity_data: 包含轮廓复杂度信息的字典
    """
    # 计算轮廓面积
    area = cv2.contourArea(contour)
    
    # 计算轮廓周长
    perimeter = cv2.arcLength(contour, True)
    
    # 计算边界矩形
    x, y, w, h = cv2.boundingRect(contour)
    rect_area = w * h
    rect_perimeter = 2 * (w + h)
    
    # 计算长宽比
    aspect_ratio = w / h if h > 0 else 0
    
    # 计算矩形度（轮廓面积与边界矩形面积的比值）
    rectangularity = area / rect_area if rect_area > 0 else 0
    
    # 计算边缘复杂度（轮廓周长与边界矩形周长的比值）
    edge_complexity = perimeter / rect_perimeter if rect_perimeter > 0 else 1.0
    
    # 计算圆形度（4π*面积/周长²）
    circularity = 4 * np.pi * area / (perimeter * perimeter) if perimeter > 0 else 0
    
    # 计算紧凑度（周长²/面积）
    compactness = (perimeter * perimeter) / area if area > 0 else float('inf')
    
    # 计算等效直径
    equivalent_diameter = np.sqrt(4 * area / np.pi) if area > 0 else 0
    
    # 计算轮廓中心
    M = cv2.moments(contour)
    if M["m00"] != 0:
        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
    else:
        cx, cy = 0, 0
    
    # 计算轮廓的凸包
    hull = cv2.convexHull(contour)
    hull_area = cv2.contourArea(hull)
    
    # 计算凸度（轮廓面积与凸包面积的比值）
    convexity = area / hull_area if hull_area > 0 else 0
    
    # 计算凸缺陷
    hull_indices = cv2.convexHull(contour, returnPoints=False)
    if len(hull_indices) > 3:
        defects = cv2.convexityDefects(contour, hull_indices)
        if defects is not None:
            defect_count = len(defects)
            max_defect_depth = np.max(defects[:, 0, 3]) if len(defects) > 0 else 0
        else:
            defect_count = 0
            max_defect_depth = 0
    else:
        defect_count = 0
        max_defect_depth = 0
    
    # 计算轮廓的边界椭圆
    if len(contour) >= 5:
        ellipse = cv2.fitEllipse(contour)
        ellipse_area = np.pi * ellipse[1][0] * ellipse[1][1] / 4
        ellipse_fit_ratio = area / ellipse_area if ellipse_area > 0 else 0
    else:
        ellipse = None
        ellipse_fit_ratio = 0
    
    # 计算轮廓的最小外接圆
    (cx_circle, cy_circle), radius = cv2.minEnclosingCircle(contour)
    circle_area = np.pi * radius * radius
    circle_fit_ratio = area / circle_area if circle_area > 0 else 0
    
    # 返回复杂度数据字典
    complexity_data = {
        'area': area,                           # 轮廓面积
        'perimeter': perimeter,                 # 轮廓周长
        'aspect_ratio': aspect_ratio,           # 长宽比
        'rectangularity': rectangularity,       # 矩形度
        'edge_complexity': edge_complexity,     # 边缘复杂度
        'circularity': circularity,             # 圆形度
        'compactness': compactness,             # 紧凑度
        'equivalent_diameter': equivalent_diameter,  # 等效直径
        'center': (cx, cy),                     # 轮廓中心
        'bounding_rect': (x, y, w, h),          # 边界矩形
        'convexity': convexity,                 # 凸度
        'defect_count': defect_count,           # 凸缺陷数量
        'max_defect_depth': max_defect_depth,   # 最大凸缺陷深度
        'ellipse_fit_ratio': ellipse_fit_ratio, # 椭圆拟合度
        'circle_fit_ratio': circle_fit_ratio,   # 圆形拟合度
        'ellipse': ellipse,                     # 拟合椭圆参数
        'min_circle': ((cx_circle, cy_circle), radius)  # 最小外接圆
    }
    
    return complexity_data

def analyze_contour_shape(contour):
    """
    分析轮廓形状特征
    
    参数:
    contour: 输入的轮廓
    
    返回:
    shape_analysis: 形状分析结果
    """
    # 获取复杂度数据
    complexity_data = calculate_contour_complexity(contour)
    
    # 形状判断
    shape_type = "未知"
    confidence = 0.0
    
    # 判断是否为矩形
    if (complexity_data['rectangularity'] > 0.8 and 
        complexity_data['edge_complexity'] < 1.2 and
        0.3 < complexity_data['aspect_ratio'] < 3.0):
        shape_type = "矩形"
        confidence = min(complexity_data['rectangularity'], 1.0)
    
    # 判断是否为圆形
    elif (complexity_data['circularity'] > 0.8 and 
          complexity_data['edge_complexity'] < 1.1):
        shape_type = "圆形"
        confidence = min(complexity_data['circularity'], 1.0)
    
    # 判断是否为三角形
    elif (complexity_data['defect_count'] == 3 and 
          complexity_data['convexity'] > 0.9):
        shape_type = "三角形"
        confidence = complexity_data['convexity']
    
    # 判断是否为椭圆
    elif (complexity_data['ellipse_fit_ratio'] > 0.8 and 
          complexity_data['aspect_ratio'] != 1.0):
        shape_type = "椭圆"
        confidence = complexity_data['ellipse_fit_ratio']
    
    # 判断是否为复杂形状
    elif complexity_data['edge_complexity'] > 1.5:
        shape_type = "复杂形状"
        confidence = 1.0 - (1.0 / complexity_data['edge_complexity'])
    
    shape_analysis = {
        'shape_type': shape_type,
        'confidence': confidence,
        'complexity_data': complexity_data
    }
    
    return shape_analysis