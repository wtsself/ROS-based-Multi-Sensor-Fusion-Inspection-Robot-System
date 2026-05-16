#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Point
from cv_bridge import CvBridge, CvBridgeError

class VisionDetector:
    def __init__(self):
        rospy.init_node('vision_detector', anonymous=True)
        
        self.bridge = CvBridge()
        
        # 订阅相机图像
        self.image_sub = rospy.Subscriber("/camera/image_raw", Image, self.image_callback)
        
        # 发布检测结果
        self.detection_pub = rospy.Publisher("/detection_results", String, queue_size=10)
        self.smoke_pub = rospy.Publisher("/smoke_detection", Float32, queue_size=10)
        self.person_pub = rospy.Publisher("/person_detection", Float32, queue_size=10)
        self.visualization_pub = rospy.Publisher("/detection_visualization", Image, queue_size=10)
        
        # 检测参数
        self.smoke_threshold = 0.7
        self.person_threshold = 0.6
        
        # 可配置检测类别（实际系统中应加载训练好的模型）
        self.class_names = ['person', 'obstacle', 'anomaly']
        
        rospy.loginfo("视觉检测节点已启动 - 目标检测算法初始化")
        rospy.loginfo("检测目标: 行人、障碍物、环境异常等")
        
    def image_callback(self, data):
        try:
            # 转换ROS图像消息为OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError as e:
            rospy.logerr("CV桥转换错误: %s", e)
            return
        
        # 执行目标检测
        detection_results = self.detect_objects(cv_image)
        
        # 发布检测结果
        self.publish_detections(detection_results)
        
        # 可视化检测结果
        visualized_image = self.visualize_detections(cv_image, detection_results)
        self.publish_visualization(visualized_image)
        
    def detect_objects(self, image):
        """
        模拟目标检测
        在实际系统中应加载训练好的深度学习模型进行推理
        """
        detection_results = []
        
        # 图像预处理
        processed_image = self.preprocess_image(image)
        
        # 模拟检测逻辑
        height, width = image.shape[:2]
        
        # 模拟行人检测
        person_confidence = self.simulate_person_detection(image)
        if person_confidence > self.person_threshold:
            detection_results.append({
                'class': 'person',
                'confidence': person_confidence,
                'bbox': [width//4, height//4, width//2, height//2]
            })
        
        # 模拟烟雾检测
        smoke_confidence = self.simulate_smoke_detection(image)
        if smoke_confidence > self.smoke_threshold:
            detection_results.append({
                'class': 'smoke',
                'confidence': smoke_confidence,
                'bbox': [width//3, height//3, width//3, height//3]
            })
        
        # 模拟异常检测
        anomaly_confidence = self.simulate_anomaly_detection(image)
        if anomaly_confidence > 0.5:
            detection_results.append({
                'class': 'anomaly',
                'confidence': anomaly_confidence,
                'bbox': [width//6, height//6, width*2//3, height*2//3]
            })
        
        return detection_results
    
    def preprocess_image(self, image):
        """图像预处理 - 模拟检测模型的预处理步骤"""
        # 调整尺寸
        resized = cv2.resize(image, (640, 640))
        
        # 归一化
        normalized = resized.astype(np.float32) / 255.0
        
        # 在实际系统中应实现多尺度特征提取
        
        return normalized
    
    def simulate_person_detection(self, image):
        """模拟行人检测 - 基于颜色和形状特征"""
        # 转换为HSV颜色空间
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # 检测肤色范围
        lower_skin = np.array([0, 20, 70], dtype=np.uint8)
        upper_skin = np.array([20, 255, 255], dtype=np.uint8)
        skin_mask = cv2.inRange(hsv, lower_skin, upper_skin)
        
        # 计算肤色区域比例
        skin_ratio = np.sum(skin_mask > 0) / (image.shape[0] * image.shape[1])
        
        # 基于肤色比例计算置信度
        confidence = min(skin_ratio * 10, 1.0)
        
        return confidence
    
    def simulate_smoke_detection(self, image):
        """模拟烟雾检测 - 基于纹理和颜色特征"""
        # 转换为灰度图
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # 计算图像熵（纹理复杂度）
        hist = cv2.calcHist([gray], [0], None, [256], [0, 256])
        hist = hist.ravel() / hist.sum()
        hist = hist + 1e-7  # 避免log(0)
        entropy = -np.sum(hist * np.log2(hist))
        
        # 归一化熵值到0-1范围
        normalized_entropy = min(entropy / 8.0, 1.0)
        
        # 检测白色/灰色区域（烟雾特征）
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        lower_smoke = np.array([0, 0, 100], dtype=np.uint8)
        upper_smoke = np.array([180, 50, 255], dtype=np.uint8)
        smoke_mask = cv2.inRange(hsv, lower_smoke, upper_smoke)
        
        smoke_ratio = np.sum(smoke_mask > 0) / (image.shape[0] * image.shape[1])
        
        # 综合熵值和颜色特征
        confidence = (normalized_entropy * 0.6 + smoke_ratio * 0.4)
        
        return confidence
    
    def simulate_anomaly_detection(self, image):
        """模拟异常检测 - 基于边缘和形状特征"""
        # 边缘检测
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 50, 150)
        
        # 检测直线特征
        lines = cv2.HoughLinesP(edges, 1, np.pi/180, threshold=50, 
                               minLineLength=30, maxLineGap=10)
        
        line_count = 0
        if lines is not None:
            line_count = len(lines)
        
        # 基于直线数量计算置信度
        confidence = min(line_count / 20.0, 1.0)
        
        return confidence
    
    def publish_detections(self, detections):
        """发布检测结果"""
        detection_info = ""
        smoke_detected = False
        person_detected = False
        
        for detection in detections:
            class_name = detection['class']
            confidence = detection['confidence']
            
            detection_info += f"{class_name}: {confidence:.2f}; "
            
            if class_name == 'obstacle' and confidence > self.smoke_threshold:
                smoke_detected = True
                self.smoke_pub.publish(Float32(confidence))
                rospy.logwarn("检测到障碍物! 置信度: %.2f", confidence)
            
            if class_name == 'person' and confidence > self.person_threshold:
                person_detected = True
                self.person_pub.publish(Float32(confidence))
                rospy.loginfo("检测到行人，置信度: %.2f", confidence)
        
        if detection_info:
            self.detection_pub.publish(String(detection_info))
            
        # 安全检测：行人异常行为
        if person_detected and any(d['class'] == 'anomaly' for d in detections):
            rospy.logwarn("安全警报: 检测到行人异常行为!")
    
    def visualize_detections(self, image, detections):
        """可视化检测结果"""
        visualized = image.copy()
        
        for detection in detections:
            class_name = detection['class']
            confidence = detection['confidence']
            bbox = detection['bbox']
            
            # 设置颜色
            if class_name == 'person':
                color = (0, 255, 0)  # 绿色
            elif class_name == 'obstacle':
                color = (0, 0, 255)  # 红色
            elif class_name == 'anomaly':
                color = (255, 255, 0)  # 青色
            else:
                color = (255, 0, 0)  # 蓝色
            
            # 绘制边界框
            x, y, w, h = bbox
            cv2.rectangle(visualized, (x, y), (x + w, y + h), color, 2)
            
            # 绘制标签
            label = f"{class_name}: {confidence:.2f}"
            label_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)[0]
            cv2.rectangle(visualized, (x, y - label_size[1] - 10), 
                         (x + label_size[0], y), color, -1)
            cv2.putText(visualized, label, (x, y - 5), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        
        return visualized
    
    def publish_visualization(self, image):
        """发布可视化图像"""
        try:
            ros_image = self.bridge.cv2_to_imgmsg(image, "bgr8")
            self.visualization_pub.publish(ros_image)
        except CvBridgeError as e:
            rospy.logerr("可视化图像发布错误: %s", e)
    
    def run(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        detector = VisionDetector()
        detector.run()
    except rospy.ROSInterruptException:
        pass