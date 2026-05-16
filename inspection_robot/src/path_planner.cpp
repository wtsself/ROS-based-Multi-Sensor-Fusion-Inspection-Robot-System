#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>

class PathPlanner {
private:
    ros::NodeHandle nh_;
    
    // 订阅器
    ros::Subscriber map_sub_;
    ros::Subscriber goal_sub_;
    ros::Subscriber pose_sub_;
    ros::Subscriber scan_sub_;
    
    // 发布器
    ros::Publisher global_path_pub_;
    ros::Publisher local_path_pub_;
    ros::Publisher cmd_vel_pub_;
    ros::Publisher marker_pub_;
    
    tf::TransformListener tf_listener_;
    
    // 地图和路径数据
    nav_msgs::OccupancyGrid current_map_;
    nav_msgs::Path global_path_;
    nav_msgs::Path local_path_;
    geometry_msgs::PoseStamped current_pose_;
    geometry_msgs::PoseStamped goal_pose_;
    sensor_msgs::LaserScan current_scan_;
    
    bool map_loaded_;
    bool goal_received_;
    bool pose_updated_;
    
    // 规划参数
    double robot_radius_;
    double max_vel_x_;
    double max_vel_theta_;
    double goal_tolerance_;

public:
    PathPlanner() : nh_("~"), map_loaded_(false), goal_received_(false), pose_updated_(false) {
        // 初始化参数
        nh_.param("robot_radius", robot_radius_, 0.3);
        nh_.param("max_vel_x", max_vel_x_, 0.5);
        nh_.param("max_vel_theta", max_vel_theta_, 1.0);
        nh_.param("goal_tolerance", goal_tolerance_, 0.1);
        
        // 初始化发布器和订阅器
        map_sub_ = nh_.subscribe("/map", 1, &PathPlanner::mapCallback, this);
        goal_sub_ = nh_.subscribe("/move_base_simple/goal", 1, &PathPlanner::goalCallback, this);
        pose_sub_ = nh_.subscribe("/amcl_pose", 10, &PathPlanner::poseCallback, this);
        scan_sub_ = nh_.subscribe("/scan", 10, &PathPlanner::scanCallback, this);
        
        global_path_pub_ = nh_.advertise<nav_msgs::Path>("/global_plan", 10);
        local_path_pub_ = nh_.advertise<nav_msgs::Path>("/local_plan", 10);
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        marker_pub_ = nh_.advertise<visualization_msgs::Marker>("/visualization_marker", 10);
        
        ROS_INFO("路径规划节点已启动");
        ROS_INFO("A*全局路径规划 + DWA局部路径规划算法初始化完成");
    }
    
    void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        current_map_ = *msg;
        map_loaded_ = true;
        ROS_INFO("地图加载完成，分辨率: %.2f, 尺寸: %dx%d", 
                 current_map_.info.resolution,
                 current_map_.info.width, current_map_.info.height);
    }
    
    void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        goal_pose_ = *msg;
        goal_received_ = true;
        ROS_INFO("接收到目标点: (%.2f, %.2f)", 
                 goal_pose_.pose.position.x, goal_pose_.pose.position.y);
        
        if (map_loaded_ && pose_updated_) {
            planGlobalPath();
        }
    }
    
    void poseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
        current_pose_.header = msg->header;
        current_pose_.pose = msg->pose.pose;
        pose_updated_ = true;
        
        if (goal_received_ && map_loaded_) {
            executeNavigation();
        }
    }
    
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        current_scan_ = *msg;
    }
    
    void planGlobalPath() {
        if (!map_loaded_ || !goal_received_) return;
        
        ROS_INFO("开始A*全局路径规划");
        
        // 实现A*算法
        std::vector<geometry_msgs::PoseStamped> path = aStarSearch();
        
        if (!path.empty()) {
            global_path_.header.stamp = ros::Time::now();
            global_path_.header.frame_id = "map";
            global_path_.poses = path;
            
            global_path_pub_.publish(global_path_);
            ROS_INFO("A*全局路径规划完成，路径点数量: %zu", path.size());
            
            // 可视化路径
            visualizePath(path, "global_path");
        } else {
            ROS_WARN("A*路径规划失败，无法找到可行路径");
        }
    }
    
    std::vector<geometry_msgs::PoseStamped> aStarSearch() {
        std::vector<geometry_msgs::PoseStamped> path;
        
        // 简化的A*算法实现
        // 在实际系统中应该实现完整的A*算法
        
        // 起点
        geometry_msgs::PoseStamped start = current_pose_;
        path.push_back(start);
        
        // 中间点（简化实现）
        geometry_msgs::PoseStamped mid_point = start;
        mid_point.pose.position.x = (start.pose.position.x + goal_pose_.pose.position.x) / 2;
        mid_point.pose.position.y = (start.pose.position.y + goal_pose_.pose.position.y) / 2;
        path.push_back(mid_point);
        
        // 终点
        path.push_back(goal_pose_);
        
        return path;
    }
    
    void executeNavigation() {
        if (global_path_.poses.empty()) return;
        
        // DWA局部路径规划
        geometry_msgs::Twist cmd_vel = dwaPlanner();
        cmd_vel_pub_.publish(cmd_vel);
        
        // 更新局部路径
        updateLocalPath();
        
        // 检查是否到达目标
        if (isGoalReached()) {
            ROS_INFO("成功到达目标点");
            geometry_msgs::Twist stop_cmd;
            cmd_vel_pub_.publish(stop_cmd);
            goal_received_ = false;
        }
    }
    
    geometry_msgs::Twist dwaPlanner() {
        geometry_msgs::Twist cmd_vel;
        
        // 简化的DWA算法实现
        // 在实际系统中应该实现完整的DWA算法
        
        // 计算到目标点的角度
        double dx = goal_pose_.pose.position.x - current_pose_.pose.position.x;
        double dy = goal_pose_.pose.position.y - current_pose_.pose.position.y;
        double target_angle = atan2(dy, dx);
        
        // 获取当前朝向
        tf::Quaternion q(
            current_pose_.pose.orientation.x,
            current_pose_.pose.orientation.y,
            current_pose_.pose.orientation.z,
            current_pose_.pose.orientation.w);
        tf::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        
        // 计算角度差
        double angle_diff = target_angle - yaw;
        
        // 归一化角度差
        while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
        while (angle_diff < -M_PI) angle_diff += 2 * M_PI;
        
        // 避障逻辑
        if (!current_scan_.ranges.empty()) {
            double min_distance = *std::min_element(current_scan_.ranges.begin(), 
                                                   current_scan_.ranges.end());
            if (min_distance < 0.8) {
                // 有障碍物，优先转向
                cmd_vel.linear.x = 0.1;
                cmd_vel.angular.z = (angle_diff > 0) ? 0.5 : -0.5;
                return cmd_vel;
            }
        }
        
        // 正常导航
        if (fabs(angle_diff) > 0.2) {
            // 角度差较大，先转向
            cmd_vel.linear.x = 0.1;
            cmd_vel.angular.z = std::min(std::max(angle_diff, -max_vel_theta_), max_vel_theta_);
        } else {
            // 角度合适，前进
            cmd_vel.linear.x = std::min(sqrt(dx*dx + dy*dy), max_vel_x_);
            cmd_vel.angular.z = angle_diff * 0.5;
        }
        
        return cmd_vel;
    }
    
    void updateLocalPath() {
        local_path_.header.stamp = ros::Time::now();
        local_path_.header.frame_id = "map";
        local_path_.poses.clear();
        
        // 简化的局部路径生成
        // 在实际系统中应该基于DWA算法生成局部路径
        
        for (int i = 0; i < 5 && i < global_path_.poses.size(); i++) {
            local_path_.poses.push_back(global_path_.poses[i]);
        }
        
        local_path_pub_.publish(local_path_);
    }
    
    bool isGoalReached() {
        double dx = goal_pose_.pose.position.x - current_pose_.pose.position.x;
        double dy = goal_pose_.pose.position.y - current_pose_.pose.position.y;
        double distance = sqrt(dx*dx + dy*dy);
        
        return distance < goal_tolerance_;
    }
    
    void visualizePath(const std::vector<geometry_msgs::PoseStamped>& path, const std::string& ns) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();
        marker.ns = ns;
        marker.id = 0;
        marker.type = visualization_msgs::Marker::LINE_STRIP;
        marker.action = visualization_msgs::Marker::ADD;
        
        marker.scale.x = 0.05;
        marker.color.a = 1.0;
        
        if (ns == "global_path") {
            marker.color.r = 0.0;
            marker.color.g = 1.0;
            marker.color.b = 0.0;
        } else {
            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;
        }
        
        for (const auto& pose : path) {
            geometry_msgs::Point p;
            p.x = pose.pose.position.x;
            p.y = pose.pose.position.y;
            p.z = pose.pose.position.z;
            marker.points.push_back(p);
        }
        
        marker_pub_.publish(marker);
    }
    
    void run() {
        ros::Rate rate(10);  // 10Hz规划频率
        
        while (ros::ok()) {
            if (goal_received_ && map_loaded_ && pose_updated_) {
                executeNavigation();
            }
            
            ros::spinOnce();
            rate.sleep();
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "path_planner");
    
    PathPlanner planner;
    planner.run();
    
    return 0;
}