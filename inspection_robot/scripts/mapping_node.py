#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import numpy as np
import math
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseArray, Pose
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import tf

class GmappingSLAM:
    def __init__(self):
        rospy.init_node('gmapping_slam', anonymous=True)
        
        # 订阅激光雷达和里程计数据
        self.laser_sub = rospy.Subscriber("/scan", LaserScan, self.laser_callback)
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_callback)
        self.initial_pose_sub = rospy.Subscriber("/initialpose", PoseWithCovarianceStamped, self.initial_pose_callback)
        
        # 发布地图和粒子
        self.map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=10, latch=True)
        self.particles_pub = rospy.Publisher("/particlecloud", PoseArray, queue_size=10)
        self.amcl_pose_pub = rospy.Publisher("/amcl_pose", PoseWithCovarianceStamped, queue_size=10)
        
        # 地图参数
        self.map_width = 400  # 地图宽度（像素）
        self.map_height = 400  # 地图高度（像素）
        self.map_resolution = 0.05  # 地图分辨率（米/像素）
        self.map_origin_x = -10.0  # 地图原点x坐标
        self.map_origin_y = -10.0  # 地图原点y坐标
        
        # 粒子滤波参数
        self.num_particles = 100
        self.particles = []
        self.weights = np.ones(self.num_particles) / self.num_particles
        
        # 机器人状态
        self.current_pose = [0.0, 0.0, 0.0]  # x, y, theta
        self.last_odom_pose = [0.0, 0.0, 0.0]
        self.odom_pose = [0.0, 0.0, 0.0]
        
        # 地图数据
        self.occupancy_grid = np.ones((self.map_height, self.map_width), dtype=np.int8) * -1  # 初始化为未知
        
        # AMCL参数
        self.amcl_pose = [0.0, 0.0, 0.0]
        self.amcl_covariance = np.eye(6) * 0.1
        
        # 初始化粒子
        self.initialize_particles()
        
        rospy.loginfo("Gmapping SLAM节点已启动")
        rospy.loginfo("粒子数量: %d, 地图尺寸: %dx%d", self.num_particles, self.map_width, self.map_height)
        
    def initialize_particles(self):
        """初始化粒子群"""
        self.particles = []
        for i in range(self.num_particles):
            # 在初始位置周围随机分布粒子
            x = self.current_pose[0] + np.random.normal(0, 0.1)
            y = self.current_pose[1] + np.random.normal(0, 0.1)
            theta = self.current_pose[2] + np.random.normal(0, 0.05)
            self.particles.append([x, y, theta])
        
    def laser_callback(self, data):
        """激光雷达数据回调"""
        if len(data.ranges) == 0:
            return
            
        # 处理激光数据并更新地图
        self.update_map_with_scan(data)
        
        # 执行粒子滤波
        self.particle_filter_update(data)
        
        # 发布地图
        self.publish_map()
        
        # 发布粒子云
        self.publish_particles()
        
        # 发布AMCL定位结果
        self.publish_amcl_pose()
    
    def odom_callback(self, data):
        """里程计数据回调"""
        # 更新机器人位姿
        self.odom_pose[0] = data.pose.pose.position.x
        self.odom_pose[1] = data.pose.pose.position.y
        
        # 提取朝向角
        orientation = data.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = euler_from_quaternion(quaternion)
        self.odom_pose[2] = yaw
        
        # 计算运动增量
        dx = self.odom_pose[0] - self.last_odom_pose[0]
        dy = self.odom_pose[1] - self.last_odom_pose[1]
        dtheta = self.odom_pose[2] - self.last_odom_pose[2]
        
        # 更新粒子位置（运动模型）
        self.motion_model_update(dx, dy, dtheta)
        
        self.last_odom_pose = self.odom_pose.copy()
    
    def initial_pose_callback(self, data):
        """初始位姿设置回调（用于重定位）"""
        pose = data.pose.pose
        self.current_pose[0] = pose.position.x
        self.current_pose[1] = pose.position.y
        
        orientation = pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = euler_from_quaternion(quaternion)
        self.current_pose[2] = yaw
        
        # 重置粒子到新位置
        self.initialize_particles()
        rospy.loginfo("AMCL重定位: 设置初始位姿 (%.2f, %.2f, %.2f)", 
                     self.current_pose[0], self.current_pose[1], self.current_pose[2])
    
    def update_map_with_scan(self, scan_data):
        """使用激光扫描数据更新地图"""
        ranges = scan_data.ranges
        angle_min = scan_data.angle_min
        angle_increment = scan_data.angle_increment
        
        for i, particle in enumerate(self.particles):
            x, y, theta = particle
            weight = self.weights[i]
            
            # 对于每个粒子，更新其对应的地图
            for j, range_val in enumerate(ranges):
                if range_val < scan_data.range_min or range_val > scan_data.range_max:
                    continue
                    
                # 计算激光束的角度
                angle = angle_min + j * angle_increment + theta
                
                # 计算激光束终点坐标
                end_x = x + range_val * math.cos(angle)
                end_y = y + range_val * math.sin(angle)
                
                # 将坐标转换为地图坐标
                map_x, map_y = self.world_to_map(end_x, end_y)
                
                if 0 <= map_x < self.map_width and 0 <= map_y < self.map_height:
                    # 更新占据概率（简化实现）
                    if range_val < scan_data.range_max - 0.1:
                        # 占据单元格
                        self.update_cell_occupancy(map_x, map_y, True, weight)
                    else:
                        # 自由空间
                        self.update_cell_occupancy(map_x, map_y, False, weight)
    
    def update_cell_occupancy(self, map_x, map_y, occupied, weight):
        """更新单元格占据概率"""
        current_value = self.occupancy_grid[map_y, map_x]
        
        if current_value == -1:  # 未知区域
            if occupied:
                new_value = min(100, int(weight * 80))
            else:
                new_value = max(0, int(weight * 20))
        else:
            if occupied:
                new_value = min(100, current_value + int(weight * 10))
            else:
                new_value = max(0, current_value - int(weight * 10))
        
        self.occupancy_grid[map_y, map_x] = new_value
    
    def particle_filter_update(self, scan_data):
        """粒子滤波更新步骤"""
        # 重要性采样
        new_particles = []
        new_weights = []
        
        # 计算每个粒子的权重
        total_weight = 0.0
        for i, particle in enumerate(self.particles):
            weight = self.calculate_particle_weight(particle, scan_data)
            self.weights[i] = weight
            total_weight += weight
        
        # 归一化权重
        if total_weight > 0:
            self.weights /= total_weight
        else:
            self.weights = np.ones(self.num_particles) / self.num_particles
        
        # 重采样
        indices = np.random.choice(range(self.num_particles), size=self.num_particles, p=self.weights)
        for idx in indices:
            particle = self.particles[idx].copy()
            # 添加少量噪声
            particle[0] += np.random.normal(0, 0.01)
            particle[1] += np.random.normal(0, 0.01)
            particle[2] += np.random.normal(0, 0.005)
            new_particles.append(particle)
        
        self.particles = new_particles
        self.weights = np.ones(self.num_particles) / self.num_particles
        
        # 更新估计位姿（加权平均）
        self.update_estimated_pose()
    
    def calculate_particle_weight(self, particle, scan_data):
        """计算粒子权重（基于激光扫描匹配）"""
        x, y, theta = particle
        ranges = scan_data.ranges
        angle_min = scan_data.angle_min
        angle_increment = scan_data.angle_increment
        
        weight = 1.0
        valid_rays = 0
        
        for i, range_val in enumerate(ranges):
            if range_val < scan_data.range_min or range_val > scan_data.range_max:
                continue
                
            angle = angle_min + i * angle_increment + theta
            end_x = x + range_val * math.cos(angle)
            end_y = y + range_val * math.sin(angle)
            
            # 检查预测的终点是否与地图匹配
            map_x, map_y = self.world_to_map(end_x, end_y)
            if 0 <= map_x < self.map_width and 0 <= map_y < self.map_height:
                cell_value = self.occupancy_grid[map_y, map_x]
                if cell_value > 50:  # 占据单元格
                    weight *= 1.1
                elif cell_value < 50:  # 自由单元格
                    weight *= 0.9
                valid_rays += 1
        
        if valid_rays > 0:
            return weight
        else:
            return 0.001  # 最小权重
    
    def motion_model_update(self, dx, dy, dtheta):
        """运动模型更新粒子位置"""
        for i, particle in enumerate(self.particles):
            # 添加运动噪声
            noise_x = np.random.normal(0, 0.01)
            noise_y = np.random.normal(0, 0.01)
            noise_theta = np.random.normal(0, 0.005)
            
            particle[0] += dx + noise_x
            particle[1] += dy + noise_y
            particle[2] += dtheta + noise_theta
    
    def update_estimated_pose(self):
        """更新估计位姿（加权平均）"""
        x_sum = 0.0
        y_sum = 0.0
        theta_sum = 0.0
        
        for i, particle in enumerate(self.particles):
            weight = self.weights[i]
            x_sum += particle[0] * weight
            y_sum += particle[1] * weight
            theta_sum += particle[2] * weight
        
        self.amcl_pose[0] = x_sum
        self.amcl_pose[1] = y_sum
        self.amcl_pose[2] = theta_sum
        
        # 更新协方差
        cov_xx = 0.0
        cov_yy = 0.0
        for i, particle in enumerate(self.particles):
            weight = self.weights[i]
            cov_xx += weight * (particle[0] - self.amcl_pose[0]) ** 2
            cov_yy += weight * (particle[1] - self.amcl_pose[1]) ** 2
        
        self.amcl_covariance[0, 0] = cov_xx
        self.amcl_covariance[1, 1] = cov_yy
    
    def world_to_map(self, world_x, world_y):
        """世界坐标转换为地图坐标"""
        map_x = int((world_x - self.map_origin_x) / self.map_resolution)
        map_y = int((world_y - self.map_origin_y) / self.map_resolution)
        return map_x, map_y
    
    def map_to_world(self, map_x, map_y):
        """地图坐标转换为世界坐标"""
        world_x = map_x * self.map_resolution + self.map_origin_x
        world_y = map_y * self.map_resolution + self.map_origin_y
        return world_x, world_y
    
    def publish_map(self):
        """发布占据栅格地图"""
        map_msg = OccupancyGrid()
        map_msg.header.stamp = rospy.Time.now()
        map_msg.header.frame_id = "map"
        
        map_msg.info.resolution = self.map_resolution
        map_msg.info.width = self.map_width
        map_msg.info.height = self.map_height
        map_msg.info.origin.position.x = self.map_origin_x
        map_msg.info.origin.position.y = self.map_origin_y
        map_msg.info.origin.position.z = 0.0
        map_msg.info.origin.orientation.w = 1.0
        
        # 转换numpy数组为列表
        map_data = self.occupancy_grid.flatten().tolist()
        map_msg.data = map_data
        
        self.map_pub.publish(map_msg)
    
    def publish_particles(self):
        """发布粒子云"""
        pose_array = PoseArray()
        pose_array.header.stamp = rospy.Time.now()
        pose_array.header.frame_id = "map"
        
        for particle in self.particles:
            pose = Pose()
            pose.position.x = particle[0]
            pose.position.y = particle[1]
            pose.position.z = 0.0
            
            # 设置朝向
            quaternion = quaternion_from_euler(0, 0, particle[2])
            pose.orientation.x = quaternion[0]
            pose.orientation.y = quaternion[1]
            pose.orientation.z = quaternion[2]
            pose.orientation.w = quaternion[3]
            
            pose_array.poses.append(pose)
        
        self.particles_pub.publish(pose_array)
    
    def publish_amcl_pose(self):
        """发布AMCL定位结果"""
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "map"
        
        pose_msg.pose.pose.position.x = self.amcl_pose[0]
        pose_msg.pose.pose.position.y = self.amcl_pose[1]
        pose_msg.pose.pose.position.z = 0.0
        
        quaternion = quaternion_from_euler(0, 0, self.amcl_pose[2])
        pose_msg.pose.pose.orientation.x = quaternion[0]
        pose_msg.pose.pose.orientation.y = quaternion[1]
        pose_msg.pose.pose.orientation.z = quaternion[2]
        pose_msg.pose.pose.orientation.w = quaternion[3]
        
        # 设置协方差矩阵
        covariance_list = self.amcl_covariance.flatten().tolist()
        pose_msg.pose.covariance = covariance_list
        
        self.amcl_pose_pub.publish(pose_msg)
    
    def run(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        slam = GmappingSLAM()
        slam.run()
    except rospy.ROSInterruptException:
        pass