import cv2
import numpy as np

def select_max_area_contour(binary_image):
    """
    选择轮廓面积最大的区域
    
    参数:
    binary_image: 输入的二值图像
    
    返回:
    max_area_mask: 最大面积轮廓的掩膜
    max_contour: 最大面积轮廓
    max_area: 最大面积值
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
    
    # 如果没有找到轮廓，返回空白掩膜
    if not contours:
        return np.zeros_like(binary), None, 0
    
    # 找到面积最大的轮廓
    max_area = 0
    max_contour = None
    
    for contour in contours:
        area = cv2.contourArea(contour)
        if area > max_area:
            max_area = area
            max_contour = contour
    
    # 创建空白掩膜
    max_area_mask = np.zeros_like(binary)
    
    # 如果找到了最大面积轮廓，将其填充为白色
    if max_contour is not None:
        cv2.fillPoly(max_area_mask, [max_contour], 255)
    
    return max_area_mask, max_contour, max_area