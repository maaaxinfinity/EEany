import numpy as np
import cv2

def black_region_detection(src):
    """
    黑色区域检测函数，使用Otsu方法进行二值化
    
    参数:
    src: 输入灰度图像
    
    返回:
    mask: 二值图像，检测到的黑色区域为白色(255)，背景为黑色(0)
    """
    # 确保输入是灰度图像
    if len(src.shape) > 2:
        gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
    else:
        gray = src.copy()
    
    # 使用Otsu方法进行二值化
    # Otsu方法会自动找到最优阈值，将图像分为前景和背景
    _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    
    # 由于Otsu方法会将较暗的区域（黑色区域）设为前景（白色），
    # 而较亮的区域设为背景（黑色），这正好符合我们的需求
    # 所以直接返回二值化结果即可
    
    return binary

def black_region_detection_with_inversion(src):
    """
    黑色区域检测函数（带反转），使用Otsu方法进行二值化
    如果Otsu方法的结果与预期相反，可以使用这个函数
    
    参数:
    src: 输入灰度图像
    
    返回:
    mask: 二值图像，检测到的黑色区域为白色(255)，背景为黑色(0)
    """
    # 确保输入是灰度图像
    if len(src.shape) > 2:
        gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
    else:
        gray = src.copy()
    
    # 使用Otsu方法进行二值化
    _, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    
    # 如果Otsu方法将黑色区域设为黑色（0），则进行反转
    # 反转后，黑色区域变为白色（255）
    mask = cv2.bitwise_not(binary)
    
    return mask

def get_rectangle_contours_from_mask(mask):
    """
    从二值掩膜中提取轮廓
    
    参数:
    mask: 二值掩膜图像
    
    返回:
    contours: 轮廓列表
    """
    # 查找轮廓
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return contours