import cv2
import numpy as np

def create_chessboard_pattern(rows=7, cols=5, square_size_cm=2.0, dpi=300):
    """
    创建棋盘格标定板
    
    Args:
        rows: 内角点行数 (7)
        cols: 内角点列数 (5) 
        square_size_cm: 每个方格的大小(厘米)
        dpi: 图像分辨率(每英寸像素数)
    
    Returns:
        chessboard_image: 棋盘格图像
    """
    # 将厘米转换为像素
    # 1英寸 = 2.54厘米
    # 1英寸 = dpi像素
    # 所以 1厘米 = dpi/2.54 像素
    pixels_per_cm = dpi / 2.54
    square_size_pixels = int(square_size_cm * pixels_per_cm)
    
    # 计算图像尺寸 (需要比内角点多1行1列)
    # 内角点: rows x cols = 7 x 5
    # 实际方格: (rows+1) x (cols+1) = 8 x 6
    image_height = (rows + 1) * square_size_pixels
    image_width = (cols + 1) * square_size_pixels
    
    # 创建白色背景
    chessboard = np.ones((image_height, image_width), dtype=np.uint8) * 255
    
    # 绘制棋盘格
    for i in range(rows + 1):
        for j in range(cols + 1):
            # 计算当前方格的位置
            y_start = i * square_size_pixels
            y_end = (i + 1) * square_size_pixels
            x_start = j * square_size_pixels
            x_end = (j + 1) * square_size_pixels
            
            # 交替绘制黑白方格
            if (i + j) % 2 == 0:
                chessboard[y_start:y_end, x_start:x_end] = 0  # 黑色
    
    return chessboard

def add_border_and_info(chessboard, square_size_cm=2.0, dpi=300):
    """
    添加边框和信息文字
    """
    # 计算边框大小 (1cm)
    pixels_per_cm = dpi / 2.54
    border_size = int(1.0 * pixels_per_cm)
    
    # 添加边框
    bordered_image = np.ones((
        chessboard.shape[0] + 2 * border_size,
        chessboard.shape[1] + 2 * border_size
    ), dtype=np.uint8) * 255
    
    bordered_image[border_size:border_size + chessboard.shape[0], 
                   border_size:border_size + chessboard.shape[1]] = chessboard
    
    # 转换为彩色图像以便添加文字
    colored_image = cv2.cvtColor(bordered_image, cv2.COLOR_GRAY2BGR)
    
    # 添加信息文字
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.8
    thickness = 2
    color = (0, 0, 0)  # 黑色文字
    
    # 计算文字位置
    text_y = border_size // 2
    text_x = border_size
    
    # 添加标定板信息
    info_text = f"Chessboard: {5}x{7} corners, {square_size_cm}cm squares, {dpi} DPI"
    cv2.putText(colored_image, info_text, (text_x, text_y), 
                font, font_scale, color, thickness)
    
    return colored_image

def main():
    """
    主函数：创建棋盘格标定板并保存
    """
    # 创建棋盘格 (5x7内角点，即6x8方格)
    print("Creating 5x7 chessboard calibration pattern...")
    chessboard = create_chessboard_pattern(rows=7, cols=5, square_size_cm=2.0, dpi=300)
    
    # 添加边框和信息
    final_image = add_border_and_info(chessboard, square_size_cm=2.0, dpi=300)
    
    # 保存图像
    output_filename = "chessboard_5x7_2cm_300dpi.png"
    cv2.imwrite(output_filename, final_image)
    
    # 打印图像信息
    height, width = final_image.shape[:2]
    print(f"Chessboard created successfully!")
    print(f"Image size: {width} x {height} pixels")
    print(f"Physical size: {width/300*2.54:.1f} x {height/300*2.54:.1f} cm")
    print(f"Saved as: {output_filename}")
    
    # 显示图像 (可选)
    # cv2.imshow('Chessboard Calibration Pattern', final_image)
    # cv2.waitKey(0)
    # cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
