import cv2
import numpy as np

def min_area_filter(binary_image, min_area=100):
    """
    最小面积过滤器，去除二值图中的小面积轮廓
    
    参数:
    binary_image: 输入的二值图像
    min_area: 最小面积阈值，小于此面积的轮廓将被去除
    
    返回:
    filtered_mask: 过滤后的二值掩膜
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
        # 计算轮廓面积
        area = cv2.contourArea(contour)
        
        # 如果面积大于等于最小面积阈值，则保留该轮廓
        if area >= min_area:
            # 将符合条件的轮廓填充为白色
            cv2.fillPoly(filtered_mask, [contour], 255)
    
    return filtered_mask

def min_area_filter_with_info(binary_image, min_area=100):
    """
    最小面积过滤器（带信息输出），去除二值图中的小面积轮廓
    
    参数:
    binary_image: 输入的二值图像
    min_area: 最小面积阈值，小于此面积的轮廓将被去除
    
    返回:
    filtered_mask: 过滤后的二值掩膜
    contour_count: 原始轮廓数量
    filtered_count: 过滤后保留的轮廓数量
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
    
    # 记录原始轮廓数量
    contour_count = len(contours)
    
    # 创建空白掩膜
    filtered_mask = np.zeros_like(binary)
    
    # 记录保留的轮廓数量
    filtered_count = 0
    
    # 遍历所有轮廓
    for contour in contours:
        # 计算轮廓面积
        area = cv2.contourArea(contour)
        
        # 如果面积大于等于最小面积阈值，则保留该轮廓
        if area >= min_area:
            # 将符合条件的轮廓填充为白色
            cv2.fillPoly(filtered_mask, [contour], 255)
            filtered_count += 1
    
    return filtered_mask, contour_count, filtered_count

def hough_rectangle_filter(binary_image, min_area=1000, min_line_length=50, max_line_gap=10,
                          rho=1, theta=np.pi/180, threshold=50, min_rectangularity=0.6,
                          min_aspect_ratio=0.8, max_aspect_ratio=2.0):
    """
    基于霍夫直线检测的矩形筛选器
    
    参数:
    binary_image: 输入的二值图像
    min_area: 最小面积阈值
    min_line_length: 最小直线长度
    max_line_gap: 最大直线间隙
    rho: 霍夫变换的距离分辨率
    theta: 霍夫变换的角度分辨率
    threshold: 霍夫变换的阈值
    min_rectangularity: 最小矩形度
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
            # 创建轮廓掩膜
            contour_mask = np.zeros_like(binary)
            cv2.fillPoly(contour_mask, [contour], 255)
            
            # 在轮廓区域内进行霍夫直线检测
            lines = cv2.HoughLinesP(contour_mask, rho, theta, threshold, 
                                   minLineLength=min_line_length, maxLineGap=max_line_gap)
            
            if lines is not None and len(lines) >= 4:
                # 分析直线特征
                line_analysis = analyze_lines_for_rectangle(lines, contour)
                
                if line_analysis['is_rectangle']:
                    # 计算矩形度
                    x, y, w, h = cv2.boundingRect(contour)
                    rect_area = w * h
                    rectangularity = area / rect_area if rect_area > 0 else 0
                    
                    # 计算长宽比
                    aspect_ratio = w / h if h > 0 else 0
                    
                    # 检查矩形度和长宽比
                    if (rectangularity >= min_rectangularity and 
                        min_aspect_ratio <= aspect_ratio <= max_aspect_ratio):
                        
                        # 将符合条件的轮廓填充为白色
                        cv2.fillPoly(filtered_mask, [contour], 255)
                        
                        # 记录矩形信息
                        rectangle_info.append({
                            'contour': contour,
                            'area': area,
                            'rectangularity': rectangularity,
                            'aspect_ratio': aspect_ratio,
                            'line_count': len(lines),
                            'line_analysis': line_analysis,
                            'bounding_rect': (x, y, w, h)
                        })
    
    return filtered_mask, rectangle_info

def analyze_lines_for_rectangle(lines, contour):
    """
    分析直线特征，判断是否构成矩形
    
    参数:
    lines: 霍夫检测到的直线
    contour: 轮廓
    
    返回:
    analysis: 分析结果字典
    """
    if lines is None or len(lines) < 4:
        return {'is_rectangle': False, 'confidence': 0.0}
    
    # 提取直线角度
    angles = []
    lengths = []
    
    for line in lines:
        x1, y1, x2, y2 = line[0]
        # 计算直线角度
        angle = np.arctan2(y2 - y1, x2 - x1) * 180 / np.pi
        # 标准化角度到0-180度
        angle = abs(angle) if abs(angle) <= 90 else abs(180 - abs(angle))
        angles.append(angle)
        
        # 计算直线长度
        length = np.sqrt((x2 - x1)**2 + (y2 - y1)**2)
        lengths.append(length)
    
    # 统计角度分布
    angle_bins = np.histogram(angles, bins=18, range=(0, 90))[0]  # 每5度一个bin
    
    # 检查是否有两个主要方向（水平和垂直）- 基于你的数据优化
    horizontal_lines = sum(1 for angle in angles if angle < 15 or angle > 75)  # 放宽水平线角度范围
    vertical_lines = sum(1 for angle in angles if 30 < angle < 60)  # 放宽垂直线角度范围
    
    # 计算矩形置信度
    total_lines = len(lines)
    confidence = 0.0
    
    if total_lines >= 3:  # 降低直线数量要求
        # 基于直线数量 - 针对你的大矩形优化
        line_score = min(total_lines / 6.0, 1.0)  # 最多6条线满分，适合你的矩形
        
        # 基于角度分布
        angle_score = 0.0
        if horizontal_lines > 0 and vertical_lines > 0:
            angle_score = min((horizontal_lines + vertical_lines) / total_lines, 1.0)
        
        # 基于角度分布的均匀性
        uniformity_score = 0.0
        if len(angle_bins) > 0:
            max_bin = np.max(angle_bins)
            if max_bin > 0:
                uniformity_score = 1.0 - (max_bin / total_lines)
        
        # 基于直线长度 - 新增评分项
        length_score = 0.0
        if lengths:
            avg_length = np.mean(lengths)
            # 对于你的大矩形，期望较长的直线
            length_score = min(avg_length / 100.0, 1.0)  # 平均长度100像素满分
        
        # 综合评分 - 调整权重
        confidence = (line_score * 0.3 + angle_score * 0.4 + uniformity_score * 0.2 + length_score * 0.1)
    
    # 判断是否为矩形 - 基于你的数据优化
    is_rectangle = (confidence > 0.4 and total_lines >= 3 and 
                   horizontal_lines > 0 and vertical_lines > 0)
    
    return {
        'is_rectangle': is_rectangle,
        'confidence': confidence,
        'total_lines': total_lines,
        'horizontal_lines': horizontal_lines,
        'vertical_lines': vertical_lines,
        'angles': angles,
        'lengths': lengths,
        'angle_bins': angle_bins.tolist()
    }

def hough_rectangle_filter_advanced(binary_image, min_area=50000, min_line_length=40, max_line_gap=20,
                                   rho=1, theta=np.pi/180, threshold=35, min_rectangularity=0.6,
                                   min_aspect_ratio=1.0, max_aspect_ratio=2.0, min_confidence=0.4):
    """
    高级霍夫直线矩形筛选器（更宽松的参数）
    
    参数:
    binary_image: 输入的二值图像
    min_area: 最小面积阈值
    min_line_length: 最小直线长度
    max_line_gap: 最大直线间隙
    rho: 霍夫变换的距离分辨率
    theta: 霍夫变换的角度分辨率
    threshold: 霍夫变换的阈值
    min_rectangularity: 最小矩形度
    min_aspect_ratio: 最小长宽比
    max_aspect_ratio: 最大长宽比
    min_confidence: 最小置信度
    
    返回:
    filtered_mask: 过滤后的二值掩膜，只包含最大的符合条件矩形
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
            # 创建轮廓掩膜
            contour_mask = np.zeros_like(binary)
            cv2.fillPoly(contour_mask, [contour], 255)
            
            # 在轮廓区域内进行霍夫直线检测
            lines = cv2.HoughLinesP(contour_mask, rho, theta, threshold, 
                                   minLineLength=min_line_length, maxLineGap=max_line_gap)
            
            if lines is not None and len(lines) >= 3:  # 降低直线数量要求
                # 分析直线特征
                line_analysis = analyze_lines_for_rectangle(lines, contour)
                
                if line_analysis['confidence'] >= min_confidence:
                    # 计算矩形度
                    x, y, w, h = cv2.boundingRect(contour)
                    rect_area = w * h
                    rectangularity = area / rect_area if rect_area > 0 else 0
                    
                    # 计算长宽比
                    aspect_ratio = w / h if h > 0 else 0
                    
                    # 检查矩形度和长宽比
                    if (rectangularity >= min_rectangularity and 
                        min_aspect_ratio <= aspect_ratio <= max_aspect_ratio):
                        
                        valid_contours.append((contour, area, line_analysis['confidence']))
    
    # 如果找到符合条件的轮廓，只保留面积最大的
    if valid_contours:
        # 按面积排序，取最大的
        valid_contours.sort(key=lambda x: x[1], reverse=True)
        largest_contour = valid_contours[0][0]
        
        # 将最大的符合条件轮廓填充为白色
        cv2.fillPoly(filtered_mask, [largest_contour], 255)
    
    return filtered_mask

def visualize_hough_lines(image, lines, contour=None):
    """
    可视化霍夫直线检测结果
    
    参数:
    image: 输入图像
    lines: 霍夫检测到的直线
    contour: 轮廓（可选）
    
    返回:
    result_image: 可视化结果图像
    """
    if image is None:
        return None
    
    # 创建彩色图像
    if len(image.shape) == 2:
        result_image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    else:
        result_image = image.copy()
    
    # 绘制轮廓
    if contour is not None:
        cv2.drawContours(result_image, [contour], -1, (0, 255, 0), 2)
    
    # 绘制直线
    if lines is not None:
        for line in lines:
            x1, y1, x2, y2 = line[0]
            cv2.line(result_image, (x1, y1), (x2, y2), (0, 0, 255), 2)
    
    return result_image
