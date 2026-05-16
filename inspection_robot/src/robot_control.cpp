#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/String.h>
#include <tf/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>

class RobotControl {
private:
    ros::NodeHandle nh_;
    ros::Publisher cmd_vel_pub_;
    ros::Publisher status_pub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber laser_sub_;
    ros::Subscriber camera_sub_;
    
    geometry_msgs::Twist current_cmd_;
    nav_msgs::Odometry current_odom_;
    sensor_msgs::LaserScan current_scan_;
    
    tf::TransformBroadcaster tf_broadcaster_;
    
    bool mapping_mode_;
    bool navigation_mode_;
    bool inspection_mode_;

public:
    RobotControl() : nh_("~") {
        // 初始化发布器和订阅器
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        status_pub_ = nh_.advertise<std_msgs::String>("/robot_status", 10);
        
        odom_sub_ = nh_.subscribe("/odom", 10, &RobotControl::odomCallback, this);
        laser_sub_ = nh_.subscribe("/scan", 10, &RobotControl::laserCallback, this);
        camera_sub_ = nh_.subscribe("/camera/image", 10, &RobotControl::cameraCallback, this);
        
        // 初始化模式
        mapping_mode_ = true;
        navigation_mode_ = false;
        inspection_mode_ = false;
        
        ROS_INFO("巡检机器人控制系统已启动");
    }
    
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_odom_ = *msg;
        
        // 发布TF变换
        geometry_msgs::TransformStamped odom_tf;
        odom_tf.header.stamp = ros::Time::now();
        odom_tf.header.frame_id = "odom";
        odom_tf.child_frame_id = "base_link";
        
        odom_tf.transform.translation.x = msg->pose.pose.position.x;
        odom_tf.transform.translation.y = msg->pose.pose.position.y;
        odom_tf.transform.translation.z = msg->pose.pose.position.z;
        
        odom_tf.transform.rotation = msg->pose.pose.orientation;
        
        tf_broadcaster_.sendTransform(odom_tf);
    }
    
    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        current_scan_ = *msg;
        
        // 简单的避障逻辑
        if (navigation_mode_) {
            performObstacleAvoidance();
        }
    }
    
    void cameraCallback(const sensor_msgs::Image::ConstPtr& msg) {
        // 图像数据接收
        ROS_DEBUG("接收到相机图像数据");
    }
    
    void performObstacleAvoidance() {
        // 基于激光雷达数据的简单避障
        if (current_scan_.ranges.empty()) return;
        
        double min_distance = *std::min_element(current_scan_.ranges.begin(), 
                                               current_scan_.ranges.end());
        
        if (min_distance < 0.5) {  // 0.5米内检测到障碍物
            geometry_msgs::Twist stop_cmd;
            stop_cmd.linear.x = 0.0;
            stop_cmd.angular.z = 0.5;  // 转向避开
            
            cmd_vel_pub_.publish(stop_cmd);
            ROS_WARN("检测到障碍物，执行避障动作");
        }
    }
    
    void setMappingMode() {
        mapping_mode_ = true;
        navigation_mode_ = false;
        inspection_mode_ = false;
        publishStatus("建图模式");
    }
    
    void setNavigationMode() {
        mapping_mode_ = false;
        navigation_mode_ = true;
        inspection_mode_ = false;
        publishStatus("导航模式");
    }
    
    void setInspectionMode() {
        mapping_mode_ = false;
        navigation_mode_ = false;
        inspection_mode_ = true;
        publishStatus("巡检模式");
    }
    
    void moveRobot(double linear_x, double angular_z) {
        geometry_msgs::Twist cmd;
        cmd.linear.x = linear_x;
        cmd.angular.z = angular_z;
        cmd_vel_pub_.publish(cmd);
    }
    
    void publishStatus(const std::string& status) {
        std_msgs::String status_msg;
        status_msg.data = status;
        status_pub_.publish(status_msg);
    }
    
    void run() {
        ros::Rate rate(10);  // 10Hz
        
        while (ros::ok()) {
            // 发布机器人状态
            std_msgs::String status_msg;
            if (mapping_mode_) {
                status_msg.data = "建图模式 - 正在构建环境地图";
            } else if (navigation_mode_) {
                status_msg.data = "导航模式 - 执行路径规划与避障";
            } else if (inspection_mode_) {
                status_msg.data = "巡检模式 - 检测安全隐患";
            }
            status_pub_.publish(status_msg);
            
            ros::spinOnce();
            rate.sleep();
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "robot_control");
    
    RobotControl robot;
    
    // 模拟模式切换
    ros::Duration(2.0).sleep();
    robot.setMappingMode();
    ros::Duration(5.0).sleep();
    robot.setNavigationMode();
    ros::Duration(5.0).sleep();
    robot.setInspectionMode();
    
    robot.run();
    
    return 0;
}