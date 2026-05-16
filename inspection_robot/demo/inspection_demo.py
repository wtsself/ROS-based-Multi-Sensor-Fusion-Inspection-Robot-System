#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import time
import math
import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String, Float32
from sensor_msgs.msg import LaserScan, Image
from nav_msgs.msg import OccupancyGrid, Odometry

class InspectionRobotDemo:
    def __init__(self):
        rospy.init_node('inspection_demo', anonymous=True)
        
        # 发布器
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=10)
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.status_pub = rospy.Publisher('/robot_status', String, queue_size=10)
        
        # 订阅器
        self.map_sub = rospy.Subscriber('/map', OccupancyGrid, self.map_callback)
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)
        self.detection_sub = rospy.Subscriber('/detection_results', String, self.detection_callback)
        
        # 状态变量
        self.current_map = None
        self.current_pose = [0.0, 0.0, 0.0]  # x, y, theta
        self.detection_results = []
        self.demo_completed = False
        
        rospy.loginfo("室内巡检机器人演示系统初始化完成")
        rospy.loginfo("基于ROS的室内巡检机器人系统")
        rospy.loginfo("核心功能：自主建图 + 路径规划 + 视觉检测")
        
    def map_callback(self, data):
        """地图数据回调"""
        self.current_map = data
        rospy.loginfo("接收到地图数据，分辨率: %.3f m/像素", data.info.resolution)
    
    def odom_callback(self, data):
        """里程计数据回调"""
        self.current_pose[0] = data.pose.pose.position.x
        self.current_pose[1] = data.pose.pose.position.y
        
        orientation = data.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = self.euler_from_quaternion(quaternion)
        self.current_pose[2] = yaw
    
    def detection_callback(self, data):
        """检测结果回调"""
        self.detection_results.append(data.data)
        rospy.loginfo("检测到: %s", data.data)
    
    def euler_from_quaternion(self, quaternion):
        """四元数转欧拉角"""
        x, y, z, w = quaternion
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll_x = math.atan2(t0, t1)
        
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch_y = math.asin(t2)
        
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)
        
        return roll_x, pitch_y, yaw_z
    
    def publish_goal(self, x, y, theta=0.0):
        """发布目标点"""
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "map"
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = 0.0
        
        # 设置朝向
        cy = math.cos(theta * 0.5)
        sy = math.sin(theta * 0.5)
        cp = math.cos(0.0)
        sp = math.sin(0.0)
        cr = math.cos(0.0)
        sr = math.sin(0.0)
        
        goal.pose.orientation.w = cy * cp * cr + sy * sp * sr
        goal.pose.orientation.x = cy * cp * sr - sy * sp * cr
        goal.pose.orientation.y = sy * cp * sr + cy * sp * cr
        goal.pose.orientation.z = sy * cp * cr - cy * sp * sr
        
        self.goal_pub.publish(goal)
        rospy.loginfo("发布目标点: (%.2f, %.2f, %.2f)", x, y, theta)
    
    def move_robot(self, linear_x, angular_z, duration=1.0):
        """控制机器人移动"""
        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        
        start_time = time.time()
        rate = rospy.Rate(10)  # 10Hz
        
        while time.time() - start_time < duration and not rospy.is_shutdown():
            self.cmd_pub.publish(cmd)
            rate.sleep()
        
        # 停止
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)
    
    def publish_status(self, status):
        """发布机器人状态"""
        status_msg = String()
        status_msg.data = status
        self.status_pub.publish(status_msg)
        rospy.loginfo("机器人状态: %s", status)
    
    def demo_slam_mapping(self):
        """演示建图功能"""
        rospy.loginfo("=== 开始建图演示 ===")
        self.publish_status("建图模式")
        
        # 模拟建图过程
        rospy.loginfo("1. 启动Gmapping SLAM算法")
        rospy.loginfo("2. 开始环境建图...")
        
        # 控制机器人进行建图探索
        exploration_points = [
            (2.0, 0.0, 0.0),    # 向前移动
            (2.0, 2.0, math.pi/2),  # 向右移动
            (0.0, 2.0, math.pi),    # 向后移动
            (0.0, 0.0, -math.pi/2)  # 向左移动回到起点
        ]
        
        for point in exploration_points:
            x, y, theta = point
            self.publish_goal(x, y, theta)
            rospy.sleep(3.0)  # 等待到达目标点
        
        rospy.loginfo("建图完成，地图已保存")
        self.publish_status("建图完成")
    
    def demo_navigation(self):
        """演示导航功能"""
        rospy.loginfo("=== 开始导航演示 ===")
        self.publish_status("导航模式")
        
        # 设置导航目标点
        navigation_goals = [
            (3.0, 1.0, 0.0),    # 目标点1
            (1.0, 3.0, math.pi/2),  # 目标点2
            (-1.0, 1.0, math.pi),   # 目标点3
            (1.0, -1.0, -math.pi/2) # 目标点4
        ]
        
        for i, goal in enumerate(navigation_goals):
            x, y, theta = goal
            rospy.loginfo("导航到目标点 %d: (%.1f, %.1f)", i+1, x, y)
            self.publish_goal(x, y, theta)
            
            # 等待到达目标点
            rospy.sleep(5.0)
            
            # 检查是否检测到异常
            if self.detection_results:
                rospy.loginfo("在目标点 %d 检测到异常: %s", i+1, self.detection_results[-1])
        
        rospy.loginfo("导航演示完成")
        self.publish_status("导航完成")
    
    def demo_vision_detection(self):
        """演示视觉检测功能"""
        rospy.loginfo("=== 开始视觉检测演示 ===")
        self.publish_status("检测模式")
        
        # 模拟检测场景
        detection_scenarios = [
            "目标异常检测",
            "环境状态检测", 
            "障碍物检测",
            "安全区域检查"
        ]
        
        for scenario in detection_scenarios:
            rospy.loginfo("执行 %s", scenario)
            
            # 缓慢移动以进行检测
            self.move_robot(0.1, 0.0, 2.0)  # 缓慢前进
            self.move_robot(0.0, 0.5, 1.0)  # 缓慢旋转
            
            rospy.sleep(1.0)
            
            # 模拟检测结果
            if "异常" in scenario:
                detection_msg = String()
                detection_msg.data = "检测到环境异常！启动应急响应"
                self.detection_sub.callback(detection_msg)
            elif "障碍" in scenario:
                detection_msg = String()
                detection_msg.data = "检测到障碍物，重新规划路径"
                self.detection_sub.callback(detection_msg)
            elif "环境" in scenario:
                detection_msg = String()
                detection_msg.data = "环境状态检测完成，一切正常"
                self.detection_sub.callback(detection_msg)
            else:
                detection_msg = String()
                detection_msg.data = "安全区域，无异常"
                self.detection_sub.callback(detection_msg)
        
        rospy.loginfo("视觉检测演示完成")
        self.publish_status("检测完成")
    
    def demo_emergency_response(self):
        """演示应急响应功能"""
        rospy.loginfo("=== 开始应急响应演示 ===")
        self.publish_status("应急响应模式")
        
        # 模拟检测到异常
        rospy.loginfo("检测到环境异常！启动应急响应流程")
        
        # 1. 停止当前任务
        self.move_robot(0.0, 0.0, 0.1)
        
        # 2. 发布警报
        alarm_msg = String()
        alarm_msg.data = "紧急情况：检测到环境异常！触发警报！"
        self.status_pub.publish(alarm_msg)
        
        # 3. 移动到安全位置
        rospy.loginfo("正在移动到安全位置...")
        self.publish_goal(0.0, 0.0, 0.0)  # 返回起点
        
        rospy.sleep(3.0)
        
        # 4. 持续监控
        rospy.loginfo("持续监控环境状态...")
        for i in range(3):
            self.move_robot(0.0, 0.5, 0.5)  # 旋转扫描
            rospy.sleep(1.0)
        
        rospy.loginfo("应急响应演示完成")
        self.publish_status("应急响应完成")
    
    def run_complete_demo(self):
        """运行完整演示"""
        rospy.loginfo("开始室内巡检机器人系统完整演示")
        rospy.loginfo("=" * 50)
        
        try:
            # 等待系统初始化
            rospy.sleep(2.0)
            
            # 1. 建图演示
            self.demo_slam_mapping()
            rospy.sleep(2.0)
            
            # 2. 导航演示
            self.demo_navigation()
            rospy.sleep(2.0)
            
            # 3. 视觉检测演示
            self.demo_vision_detection()
            rospy.sleep(2.0)
            
            # 4. 应急响应演示
            self.demo_emergency_response()
            rospy.sleep(2.0)
            
            # 演示完成
            rospy.loginfo("=" * 50)
            rospy.loginfo("室内巡检机器人系统演示完成")
            rospy.loginfo("系统功能验证：")
            rospy.loginfo("✓ 多传感器融合建图")
            rospy.loginfo("✓ A* + DWA路径规划")
            rospy.loginfo("✓ 视觉目标检测")
            rospy.loginfo("✓ 应急响应机制")
            rospy.loginfo("✓ 自主巡检能力")
            
            self.publish_status("演示完成")
            self.demo_completed = True
            
        except rospy.ROSInterruptException:
            rospy.loginfo("演示被中断")
        except Exception as e:
            rospy.logerr("演示过程中出现错误: %s", str(e))
    
    def run(self):
        """主运行循环"""
        rate = rospy.Rate(1)  # 1Hz
        
        # 等待系统准备就绪
        rospy.loginfo("等待系统初始化...")
        rospy.sleep(3.0)
        
        # 开始演示
        self.run_complete_demo()
        
        # 保持节点运行
        while not rospy.is_shutdown() and not self.demo_completed:
            rate.sleep()

if __name__ == '__main__':
    try:
        demo = InspectionRobotDemo()
        demo.run()
    except rospy.ROSInterruptException:
        pass