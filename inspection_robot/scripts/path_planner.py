#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import numpy as np
import math
import heapq
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from geometry_msgs.msg import PoseStamped, Twist, Point, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from tf.transformations import euler_from_quaternion, quaternion_from_euler

class PathPlanner:
    def __init__(self):
        rospy.init_node('path_planner', anonymous=True)
        
        # 订阅地图、目标点、当前位置和激光数据
        self.map_sub = rospy.Subscriber("/map", OccupancyGrid, self.map_callback)
        self.goal_sub = rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.goal_callback)
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_callback)
        self.amcl_pose_sub = rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_pose_callback)
        self.laser_sub = rospy.Subscriber("/scan", LaserScan, self.laser_callback)
        
        # 发布路径和控制指令
        self.global_path_pub = rospy.Publisher("/global_plan", Path, queue_size=10)
        self.local_path_pub = rospy.Publisher("/local_plan", Path, queue_size=10)
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        
        # 规划参数
        self.current_map = None
        self.map_info = None
        self.current_pose = [0.0, 0.0, 0.0]  # x, y, theta
        self.current_goal = None
        self.laser_data = None
        
        # A*算法参数
        self.astar_resolution = 0.1  # A*搜索分辨率
        
        # DWA算法参数
        self.max_vel_x = 0.5  # 最大线速度
        self.min_vel_x = -0.1  # 最小线速度（后退）
        self.max_vel_theta = 1.0  # 最大角速度
        self.acc_lim_x = 0.5  # 线加速度限制
        self.acc_lim_theta = 1.0  # 角加速度限制
        
        self.vx_samples = 20  # 线速度采样数
        self.vtheta_samples = 20  # 角速度采样数
        
        self.dwa_prediction_time = 1.0  # 预测时间
        self.dwa_dt = 0.1  # 时间步长
        
        # 代价函数权重
        self.heading_weight = 0.2
        self.obstacle_weight = 0.4
        self.velocity_weight = 0.2
        self.goal_weight = 0.2
        
        rospy.loginfo("路径规划节点已启动")
        rospy.loginfo("A*全局路径规划 + DWA局部路径规划算法初始化完成")
        
    def map_callback(self, data):
        """地图数据回调"""
        self.current_map = np.array(data.data).reshape((data.info.height, data.info.width))
        self.map_info = data.info
        rospy.loginfo("接收到地图数据: %dx%d", data.info.width, data.info.height)
    
    def goal_callback(self, data):
        """目标点回调"""
        self.current_goal = [data.pose.position.x, data.pose.position.y]
        rospy.loginfo("接收到新目标: (%.2f, %.2f)", self.current_goal[0], self.current_goal[1])
        
        # 执行全局路径规划
        if self.current_map is not None:
            global_path = self.astar_plan()
            if global_path:
                self.publish_global_path(global_path)
                # 开始局部路径规划
                self.dwa_control(global_path)
    
    def odom_callback(self, data):
        """里程计数据回调"""
        self.current_pose[0] = data.pose.pose.position.x
        self.current_pose[1] = data.pose.pose.position.y
        
        orientation = data.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = euler_from_quaternion(quaternion)
        self.current_pose[2] = yaw
    
    def amcl_pose_callback(self, data):
        """AMCL定位数据回调"""
        # 优先使用AMCL定位结果（更准确）
        self.current_pose[0] = data.pose.pose.position.x
        self.current_pose[1] = data.pose.pose.position.y
        
        orientation = data.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = euler_from_quaternion(quaternion)
        self.current_pose[2] = yaw
    
    def laser_callback(self, data):
        """激光雷达数据回调"""
        self.laser_data = data
    
    def astar_plan(self):
        """A*全局路径规划"""
        if self.current_goal is None or self.current_map is None:
            return None
        
        start_pos = self.world_to_map(self.current_pose[0], self.current_pose[1])
        goal_pos = self.world_to_map(self.current_goal[0], self.current_goal[1])
        
        # 检查起点和终点是否有效
        if not self.is_valid_cell(start_pos[0], start_pos[1]) or not self.is_valid_cell(goal_pos[0], goal_pos[1]):
            rospy.logwarn("起点或终点无效")
            return None
        
        # 执行A*搜索
        path = self.astar_search(start_pos, goal_pos)
        
        if path:
            rospy.loginfo("A*路径规划成功，路径长度: %d", len(path))
            # 将地图坐标转换为世界坐标
            world_path = [self.map_to_world(x, y) for (x, y) in path]
            return world_path
        else:
            rospy.logwarn("A*路径规划失败")
            return None
    
    def astar_search(self, start, goal):
        """A*搜索算法实现"""
        open_set = []
        heapq.heappush(open_set, (0, start))
        
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}
        
        while open_set:
            current_f, current = heapq.heappop(open_set)
            
            if current == goal:
                return self.reconstruct_path(came_from, current)
            
            for neighbor in self.get_neighbors(current):
                if not self.is_valid_cell(neighbor[0], neighbor[1]):
                    continue
                
                tentative_g = g_score[current] + self.distance(current, neighbor)
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))
        
        return None
    
    def get_neighbors(self, cell):
        """获取相邻单元格（8方向）"""
        x, y = cell
        neighbors = []
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                if dx == 0 and dy == 0:
                    continue
                neighbors.append((x + dx, y + dy))
        return neighbors
    
    def is_valid_cell(self, x, y):
        """检查单元格是否有效（非障碍物且在边界内）"""
        if x < 0 or x >= self.map_info.width or y < 0 or y >= self.map_info.height:
            return False
        
        # 检查占据状态（0-100，值越大表示越可能被占据）
        cell_value = self.current_map[y, x]
        return cell_value < 50  # 阈值可调整
    
    def heuristic(self, a, b):
        """启发式函数（欧几里得距离）"""
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def distance(self, a, b):
        """计算两点间距离"""
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def reconstruct_path(self, came_from, current):
        """重构路径"""
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path
    
    def dwa_control(self, global_path):
        """DWA局部路径规划和控制"""
        if not global_path or self.laser_data is None:
            return
        
        # 找到最近的路径点作为局部目标
        local_goal = self.find_local_goal(global_path)
        
        # 生成速度样本
        best_vel = self.generate_velocity_samples(local_goal)
        
        # 发布控制指令
        if best_vel:
            self.publish_velocity_command(best_vel)
            
            # 发布局部路径用于可视化
            self.publish_local_path(best_vel, local_goal)
    
    def find_local_goal(self, global_path):
        """在全局路径上找到局部目标点"""
        if len(global_path) < 2:
            return global_path[0] if global_path else None
        
        # 找到距离机器人最近的路径点
        min_dist = float('inf')
        nearest_idx = 0
        
        for i, point in enumerate(global_path):
            dist = self.distance_to_point(point)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        
        # 选择前方一定距离的点作为局部目标
        lookahead_dist = 1.0  # 前瞻距离
        target_idx = nearest_idx
        
        for i in range(nearest_idx, len(global_path)):
            dist = self.distance_to_point(global_path[i])
            if dist > lookahead_dist:
                target_idx = i
                break
        
        return global_path[min(target_idx, len(global_path)-1)]
    
    def generate_velocity_samples(self, local_goal):
        """生成速度样本并评估"""
        best_score = -float('inf')
        best_vel = (0, 0)  # (vx, vtheta)
        
        # 线速度采样
        vx_range = np.linspace(self.min_vel_x, self.max_vel_x, self.vx_samples)
        vtheta_range = np.linspace(-self.max_vel_theta, self.max_vel_theta, self.vtheta_samples)
        
        for vx in vx_range:
            for vtheta in vtheta_range:
                # 检查速度是否可达
                if not self.is_velocity_admissible(vx, vtheta):
                    continue
                
                # 模拟轨迹
                trajectory = self.simulate_trajectory(vx, vtheta)
                
                # 计算代价
                score = self.calculate_trajectory_score(trajectory, local_goal, vx, vtheta)
                
                if score > best_score:
                    best_score = score
                    best_vel = (vx, vtheta)
        
        return best_vel if best_score > -float('inf') else None
    
    def is_velocity_admissible(self, vx, vtheta):
        """检查速度是否可达（考虑加速度限制）"""
        # 简化实现，实际应该考虑当前速度和加速度限制
        return abs(vx) <= self.max_vel_x and abs(vtheta) <= self.max_vel_theta
    
    def simulate_trajectory(self, vx, vtheta):
        """模拟轨迹预测"""
        trajectory = []
        x, y, theta = self.current_pose
        
        for t in np.arange(0, self.dwa_prediction_time, self.dwa_dt):
            # 更新位姿
            theta += vtheta * self.dwa_dt
            x += vx * math.cos(theta) * self.dwa_dt
            y += vx * math.sin(theta) * self.dwa_dt
            
            trajectory.append((x, y, theta))
            
            # 检查碰撞
            if self.check_collision(x, y):
                break
        
        return trajectory
    
    def check_collision(self, x, y):
        """检查给定位置是否会发生碰撞"""
        if self.laser_data is None:
            return False
        
        # 将世界坐标转换为地图坐标
        map_x, map_y = self.world_to_map(x, y)
        
        if not self.is_valid_cell(map_x, map_y):
            return True
        
        # 检查激光数据
        ranges = self.laser_data.ranges
        angle_min = self.laser_data.angle_min
        angle_increment = self.laser_data.angle_increment
        
        robot_theta = self.current_pose[2]
        
        for i, range_val in enumerate(ranges):
            if range_val < self.laser_data.range_min or range_val > self.laser_data.range_max:
                continue
            
            # 计算障碍物在世界坐标系中的位置
            angle = angle_min + i * angle_increment + robot_theta
            obstacle_x = self.current_pose[0] + range_val * math.cos(angle)
            obstacle_y = self.current_pose[1] + range_val * math.sin(angle)
            
            # 计算与预测位置的欧几里得距离
            dist = math.sqrt((x - obstacle_x)**2 + (y - obstacle_y)**2)
            
            if dist < 0.3:  # 安全距离
                return True
        
        return False
    
    def calculate_trajectory_score(self, trajectory, local_goal, vx, vtheta):
        """计算轨迹代价"""
        if not trajectory:
            return -float('inf')
        
        # 终点位置
        end_x, end_y, end_theta = trajectory[-1]
        
        # 朝向代价（朝向目标的角度）
        goal_angle = math.atan2(local_goal[1] - end_y, local_goal[0] - end_x)
        heading_cost = abs(goal_angle - end_theta)
        heading_cost = min(heading_cost, 2 * math.pi - heading_cost)
        
        # 障碍物代价
        obstacle_cost = 0.0
        min_obstacle_dist = float('inf')
        
        for point in trajectory:
            x, y, _ = point
            dist_to_obstacle = self.get_min_obstacle_distance(x, y)
            min_obstacle_dist = min(min_obstacle_dist, dist_to_obstacle)
        
        if min_obstacle_dist < 0.5:
            obstacle_cost = 1.0 / (min_obstacle_dist + 0.1)
        else:
            obstacle_cost = 0.0
        
        # 速度代价（鼓励高速运动）
        velocity_cost = -abs(vx) / self.max_vel_x
        
        # 目标距离代价
        goal_dist = math.sqrt((end_x - local_goal[0])**2 + (end_y - local_goal[1])**2)
        goal_cost = goal_dist
        
        # 综合代价
        total_cost = (self.heading_weight * heading_cost +
                     self.obstacle_weight * obstacle_cost +
                     self.velocity_weight * velocity_cost +
                     self.goal_weight * goal_cost)
        
        return -total_cost  # 返回负值因为我们要最大化得分
    
    def get_min_obstacle_distance(self, x, y):
        """获取到最近障碍物的距离"""
        if self.laser_data is None:
            return float('inf')
        
        min_dist = float('inf')
        ranges = self.laser_data.ranges
        angle_min = self.laser_data.angle_min
        angle_increment = self.laser_data.angle_increment
        
        robot_theta = self.current_pose[2]
        
        for i, range_val in enumerate(ranges):
            if range_val < self.laser_data.range_min or range_val > self.laser_data.range_max:
                continue
            
            angle = angle_min + i * angle_increment + robot_theta
            obstacle_x = self.current_pose[0] + range_val * math.cos(angle)
            obstacle_y = self.current_pose[1] + range_val * math.sin(angle)
            
            dist = math.sqrt((x - obstacle_x)**2 + (y - obstacle_y)**2)
            min_dist = min(min_dist, dist)
        
        return min_dist
    
    def distance_to_point(self, point):
        """计算到点的距离"""
        return math.sqrt((self.current_pose[0] - point[0])**2 + 
                        (self.current_pose[1] - point[1])**2)
    
    def world_to_map(self, world_x, world_y):
        """世界坐标转换为地图坐标"""
        if self.map_info is None:
            return (0, 0)
        
        map_x = int((world_x - self.map_info.origin.position.x) / self.map_info.resolution)
        map_y = int((world_y - self.map_info.origin.position.y) / self.map_info.resolution)
        return (map_x, map_y)
    
    def map_to_world(self, map_x, map_y):
        """地图坐标转换为世界坐标"""
        if self.map_info is None:
            return (0.0, 0.0)
        
        world_x = map_x * self.map_info.resolution + self.map_info.origin.position.x
        world_y = map_y * self.map_info.resolution + self.map_info.origin.position.y
        return (world_x, world_y)
    
    def publish_global_path(self, path):
        """发布全局路径"""
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = rospy.Time.now()
        path_msg.header.frame_id = "map"
        
        for point in path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        
        self.global_path_pub.publish(path_msg)
    
    def publish_local_path(self, velocity, local_goal):
        """发布局部路径（用于可视化）"""
        trajectory = self.simulate_trajectory(velocity[0], velocity[1])
        
        path_msg = Path()
        path_msg.header = Header()
        path_msg.header.stamp = rospy.Time.now()
        path_msg.header.frame_id = "map"
        
        for point in trajectory:
            x, y, theta = point
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            
            quaternion = quaternion_from_euler(0, 0, theta)
            pose.pose.orientation.x = quaternion[0]
            pose.pose.orientation.y = quaternion[1]
            pose.pose.orientation.z = quaternion[2]
            pose.pose.orientation.w = quaternion[3]
            
            path_msg.poses.append(pose)
        
        self.local_path_pub.publish(path_msg)
    
    def publish_velocity_command(self, velocity):
        """发布速度控制指令"""
        cmd_vel = Twist()
        cmd_vel.linear.x = velocity[0]
        cmd_vel.angular.z = velocity[1]
        self.cmd_vel_pub.publish(cmd_vel)
    
    def run(self):
        rate = rospy.Rate(10)  # 10Hz
        while not rospy.is_shutdown():
            # 持续执行局部路径规划（如果存在目标）
            if self.current_goal and self.current_map and self.laser_data:
                global_path = self.astar_plan()
                if global_path:
                    self.dwa_control(global_path)
            
            rate.sleep()

if __name__ == '__main__':
    try:
        planner = PathPlanner()
        planner.run()
    except rospy.ROSInterruptException:
        pass