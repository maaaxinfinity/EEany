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


def preprocess(src):
    gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5,5), 1)
    _, bin_img = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    edges = cv2.Canny(bin_img, 30, 100, L2gradient=False)
    return edges, bin_img


def find_paper(edges, canvas):
    """
    检测纸张轮廓并返回中心点和角点信息
    
    参数:
    edges: 边缘图像或二值图像
    canvas: 用于绘制的画布
    
    返回:
    tuple: (center_x, center_y, rectangle_corners, rectangle_contour) 或 None
    """
    cnts, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts: return None
    areas = np.fromiter((cv2.contourArea(c) for c in cnts), float)
    idx   = areas > 5000
    if not idx.any(): return None
    cnts  = np.array(cnts, dtype=object)[idx]
    rects = [c for c in cnts
             if len(cv2.approxPolyDP(c, 0.02*cv2.arcLength(c,True), True))==4]
    if not rects: return None
    c = max(rects, key=cv2.contourArea)
    x,y,w,h = cv2.boundingRect(c)
    cv2.drawContours(canvas,[c],-1,(0,0,255),2)
    cv2.circle(canvas,(x+w//2,y+h//2),4,(0,255,0),-1)
    
    # 获取矩形的四个角点
    rectangle_corners = cv2.approxPolyDP(c, 0.02*cv2.arcLength(c,True), True)
    rectangle_corners = rectangle_corners.reshape(-1, 2)
    
    return x+w//2, y+h//2, rectangle_corners, c


def zoom_and_smooth_region(binary_image, corners, zoom_factor=3, kernel_size=9, show_result=True):
    """
    裁切缩放功能：裁切ROI的倍数大小区域，然后对该区域进行缩放，并进行轮廓检测和角点映射
    
    参数:
    binary_image: 输入的二值图像 (1920x1080)
    corners: 四个角点坐标，形状为(4, 2)的numpy数组，定义ROI区域
    zoom_factor: 缩放倍数，默认2.0（同时也是裁切倍数）
    kernel_size: 腐蚀操作的kernel大小，默认7
    show_result: 是否显示结果，默认True
    
    返回:
    tuple: (zoomed_image, smoothed_image, original_corners, refined_corners, pixel_diff) 
    缩放后的图像、平滑后的图像、原始角点、细化角点、像素差
    """
    if corners is None or len(corners) != 4:
        print("Error: 需要提供4个角点")
        return None, None, None, None, None
    
    try:
        # 确保corners是numpy数组
        corners = np.array(corners, dtype=np.float32)
        original_corners = corners.copy()  # 保存原始角点
        
        # 计算ROI的边界框
        x_coords = corners[:, 0]
        y_coords = corners[:, 1]
        x_min, x_max = int(np.min(x_coords)), int(np.max(x_coords))
        y_min, y_max = int(np.min(y_coords)), int(np.max(y_coords))
        
        # 计算ROI的中心点
        roi_center_x = (x_min + x_max) // 2
        roi_center_y = (y_min + y_max) // 2
        
        # 计算ROI的尺寸
        roi_width = x_max - x_min
        roi_height = y_max - y_min
        
        # 计算裁切区域（ROI的zoom_factor倍大小）
        crop_width = int(roi_width * zoom_factor)
        crop_height = int(roi_height * zoom_factor)
        
        # 计算裁切区域的边界
        crop_x_min = max(0, roi_center_x - crop_width // 2)
        crop_y_min = max(0, roi_center_y - crop_height // 2)
        crop_x_max = min(binary_image.shape[1], crop_x_min + crop_width)
        crop_y_max = min(binary_image.shape[0], crop_y_min + crop_height)
        
        # 确保边界在图像范围内
        height, width = binary_image.shape  # 二值图像只有2个维度
        crop_x_min = max(0, crop_x_min)
        crop_y_min = max(0, crop_y_min)
        crop_x_max = min(width, crop_x_max)
        crop_y_max = min(height, crop_y_max)
        
        # 裁切区域
        cropped_image = binary_image[crop_y_min:crop_y_max, crop_x_min:crop_x_max]
        
        if cropped_image.size == 0:
            print("Error: 裁切区域为空")
            return None, None, None, None, None
        
        # 对裁切区域进行缩放
        new_width = int(cropped_image.shape[1] * zoom_factor)
        new_height = int(cropped_image.shape[0] * zoom_factor)
        zoomed_image = cv2.resize(cropped_image, (new_width, new_height), interpolation=cv2.INTER_NEAREST)
        
        # 使用大kernel进行腐蚀平滑
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
        smoothed_image = cv2.erode(zoomed_image, kernel, iterations=1)
        
        # 在平滑后的图像上寻找轮廓
        contours, _ = cv2.findContours(smoothed_image, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        refined_corners = None
        pixel_diff = None
        
        if contours:
            # 使用get_most_rectangular_contour获取最接近矩形的轮廓
            from utils.Polygon import get_most_rectangular_contour, approximate_contour_to_rectangle
            
            rectangle_contours, _ = get_most_rectangular_contour(contours, smoothed_image.shape)
            
            if rectangle_contours is not None:
                # 使用approximate_contour_to_rectangle获取角点
                refined_corners = approximate_contour_to_rectangle(rectangle_contours)
                
                if refined_corners is not None:
                    # 将细化角点映射回原图像坐标
                    # 首先从缩放图像映射到裁切图像
                    refined_corners_crop = refined_corners / zoom_factor
                    
                    # 然后从裁切图像映射到原图像
                    refined_corners_original = refined_corners_crop.copy()
                    refined_corners_original[:, 0] += crop_x_min
                    refined_corners_original[:, 1] += crop_y_min
                    
                    # 计算像素差
                    pixel_diff = np.linalg.norm(original_corners - refined_corners_original, axis=1)
                    
                    # 角点检测完成
        
        # 显示结果
        if show_result:
        #     # 显示裁切缩放后的图像
        #     cv2.namedWindow('Cropped and Zoomed', cv2.WINDOW_NORMAL)
        #     #cv2.imshow('Cropped and Zoomed', zoomed_image)
        #     cv2.resizeWindow('Cropped and Zoomed', 960, 540)
            
        #     # 显示平滑后的图像
        #     cv2.namedWindow('Smoothed Image', cv2.WINDOW_NORMAL)
        #    # cv2.imshow('Smoothed Image', smoothed_image)
        #     cv2.resizeWindow('Smoothed Image', 960, 540)
            
            # 显示参数信息
            info_image = np.zeros((300, 500, 3), dtype=np.uint8)
            cv2.putText(info_image, f"Zoom Factor: {zoom_factor}x", (10, 30), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(info_image, f"Kernel Size: {kernel_size}x{kernel_size}", (10, 70), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(info_image, f"ROI Size: {roi_width}x{roi_height}", (10, 110), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(info_image, f"Crop Size: {crop_width}x{crop_height}", (10, 150), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            
            if pixel_diff is not None:
                cv2.putText(info_image, f"Avg Pixel Diff: {np.mean(pixel_diff):.2f}", (10, 190), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.putText(info_image, f"Max Pixel Diff: {np.max(pixel_diff):.2f}", (10, 230), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.putText(info_image, f"Min Pixel Diff: {np.min(pixel_diff):.2f}", (10, 270), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
        #     cv2.namedWindow('Parameters Info', cv2.WINDOW_NORMAL)
        #    # cv2.imshow('Parameters Info', info_image)
        #     cv2.resizeWindow('Parameters Info', 500, 300)
            
            # 等待按键
            cv2.waitKey(1)
        
        return zoomed_image, smoothed_image, original_corners, refined_corners_original, pixel_diff
        
    except Exception as e:
        print(f"Error in zoom_and_smooth_region: {e}")
        import traceback
        print(f"Traceback: {traceback.format_exc()}")
        return None, None, None, None, None

