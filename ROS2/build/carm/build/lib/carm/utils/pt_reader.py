import cv2
from ultralytics import YOLO
import pyrealsense2 as rs
import time
import numpy as np
import os
from pathlib import Path

# 获取当前文件的上一级目录
current_dir = Path(__file__).parent.parent
model_path = current_dir / 'best.pt'

class RealSensePredictor:
    def __init__(self, model_path=model_path, conf_threshold=0.8):
        """
        初始化RealSense预测器
        Args:
            model_path: YOLO模型路径
            conf_threshold: 置信度阈值
        """
        self.conf_threshold = conf_threshold
        
        # 检查模型文件是否存在
        if not os.path.exists(model_path):
            raise FileNotFoundError(f"模型文件 {model_path} 不存在")
        
        # 加载YOLO模型
        print(f"正在加载模型: {model_path}")
        self.model = YOLO(model_path)
        print("模型加载完成")
        
        # 初始化RealSense相机
        # self.init_realsense()
   
    
    def draw_predictions(self, frame, results):
        """
        在图像上绘制预测结果
        Args:
            frame: 输入图像
            results: YOLO预测结果
        Returns:
            绘制了预测框的图像
        """
        annotated_frame = frame.copy()
        
        if results and len(results) > 0:
            result = results[0]  # 取第一个结果
            
            if result.boxes is not None:
                boxes = result.boxes
                
                for box in boxes:
                    # 获取边界框坐标
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                    # 确保坐标是整数
                    x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
                    
                    # 确保坐标在有效范围内
                    h, w = frame.shape[:2]
                    x1 = max(0, min(int(x1), w - 1))
                    y1 = max(0, min(int(y1), h - 1))
                    x2 = max(x1 + 1, min(int(x2), w))
                    y2 = max(y1 + 1, min(int(y2), h))
                    
                    # 获取置信度
                    conf = float(box.conf[0].cpu().numpy())
                    
                    # 获取类别
                    cls = int(box.cls[0].cpu().numpy())
                    class_name = self.model.names[cls]
                    
                    # 只显示置信度高于阈值的预测
                    if conf >= self.conf_threshold:
                        # 绘制边界框
                        cv2.rectangle(annotated_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        
                        # 准备标签文本
                        label = f"{class_name}: {conf:.2f}"
                        
                        # 计算文本大小
                        (text_width, text_height), baseline = cv2.getTextSize(
                            label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2
                        )
                        
                        # 绘制标签背景
                        cv2.rectangle(
                            annotated_frame,
                            (x1, y1 - text_height - baseline - 10),
                            (x1 + text_width, y1),
                            (0, 255, 0),
                            -1
                        )
                        
                        # 绘制标签文本
                        cv2.putText(
                            annotated_frame,
                            label,
                            (x1, y1 - baseline - 5),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6,
                            (0, 0, 0),
                            2
                        )
        
        return annotated_frame
    
    def run_prediction(self,frame):
        """运行实时预测"""
        print("开始实时预测，按 'q' 键退出")
        print("性能统计: 按 'p' 键打印详细性能信息")
        
        # 性能统计变量
        frame_count = 0
        total_inference_time = 0
        total_postprocess_time = 0
        total_draw_time = 0
        
        try:
        
            # 记录总开始时间
            total_start_time = time.time()
            
            # 预处理时间（PyTorch YOLO内部处理）
            preprocess_start = time.time()
            # 使用YOLO模型进行预测
            results = self.model(frame, verbose=False)
            preprocess_end = time.time()
            preprocess_time = preprocess_end - preprocess_start
            
            # 后处理时间（绘制）
            postprocess_start = time.time()
            annotated_image = self.draw_predictions(frame, results)
            postprocess_end = time.time()
            postprocess_time = postprocess_end - postprocess_start
            
            # 总耗时
            total_time = time.time() - total_start_time
            
            # 更新统计
            frame_count += 1
            total_inference_time += preprocess_time
            total_postprocess_time += postprocess_time
            total_draw_time += postprocess_time
            
            # 计算FPS
            fps = 1.0 / total_time
            
            # 在图像上显示性能信息
            cv2.putText(
                annotated_image,
                f"FPS: {fps:.1f} | Total: {total_time*1000:.1f}ms",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )
            
            cv2.putText(
                annotated_image,
                f"Inference: {preprocess_time*1000:.1f}ms | Draw: {postprocess_time*1000:.1f}ms",
                (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )
            
            # 显示图像
          #  cv2.imshow('RealSense YOLO Prediction (PyTorch)', annotated_image)

            # 返回conf最大结果的box坐标
            if results and len(results) > 0 and results[0].boxes is not None and len(results[0].boxes) > 0:
                # 找到置信度最高的检测框
                boxes = results[0].boxes
                confidences = boxes.conf.cpu().numpy()
                max_conf_idx = np.argmax(confidences)
                
                if confidences[max_conf_idx] >= self.conf_threshold:
                    best_box = boxes.xyxy[max_conf_idx].cpu().numpy()
                    return annotated_image, best_box
                else:
                    print(f"最高置信度 {confidences[max_conf_idx]:.3f} 低于阈值 {self.conf_threshold}")
                    return annotated_image, None
            else:
                print("未检测到任何目标")
                return annotated_image, None
        
        except Exception as e:
            print(f"预测失败: {e}")
            return frame, None
    