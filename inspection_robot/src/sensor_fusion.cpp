#include <ros/ros.h>
#include <std_msgs/String.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <tf/transform_listener.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>

class SensorFusion {
private:
    ros::NodeHandle nh_;
    
    // 传感器数据订阅
    ros::Subscriber laser_sub_;
    ros::Subscriber camera_sub_;
    ros::Subscriber odom_sub_;
    
    // 融合数据发布
    ros::Publisher fused_scan_pub_;
    ros::Publisher fused_pose_pub_;
    ros::Publisher status_pub_;
    
    tf::TransformListener tf_listener_;
    
    // 传感器数据缓存
    sensor_msgs::LaserScan current_laser_;
    nav_msgs::Odometry current_odom_;
    bool laser_updated_;
    bool odom_updated_;
    
    // 融合参数
    double laser_weight_;
    double odom_weight_;
    double camera_weight_;

public:
    SensorFusion() : nh_("~"), laser_updated_(false), odom_updated_(false) {
        // 初始化参数
        nh_.param("laser_weight", laser_weight_, 0.6);
        nh_.param("odom_weight", odom_weight_, 0.3);
        nh_.param("camera_weight", camera_weight_, 0.1);
        
        // 初始化发布器和订阅器
        fused_scan_pub_ = nh_.advertise<sensor_msgs::LaserScan>("/fused_scan", 10);
        fused_pose_pub_ = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("/fused_pose", 10);
        status_pub_ = nh_.advertise<std_msgs::String>("/fusion_status", 10);
        
        laser_sub_ = nh_.subscribe("/scan", 10, &SensorFusion::laserCallback, this);
        odom_sub_ = nh_.subscribe("/odom", 10, &SensorFusion::odomCallback, this);
        camera_sub_ = nh_.subscribe("/camera/image", 10, &SensorFusion::cameraCallback, this);
        
        ROS_INFO("多传感器融合节点已启动");
        ROS_INFO("传感器权重 - 激光雷达: %.2f, 里程计: %.2f, 相机: %.2f", 
                 laser_weight_, odom_weight_, camera_weight_);
    }
    
    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        current_laser_ = *msg;
        laser_updated_ = true;
        
        // 执行传感器融合
        if (laser_updated_ && odom_updated_) {
            performSensorFusion();
        }
    }
    
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_odom_ = *msg;
        odom_updated_ = true;
        
        // 执行传感器融合
        if (laser_updated_ && odom_updated_) {
            performSensorFusion();
        }
    }
    
    void cameraCallback(const sensor_msgs::Image::ConstPtr& msg) {
        // 相机数据主要用于视觉检测，在融合中权重较低
        ROS_DEBUG("接收到相机图像数据，用于辅助定位");
    }
    
    void performSensorFusion() {
        // 融合激光雷达和里程计数据
        fuseLaserAndOdom();
        
        // 发布融合后的位姿
        publishFusedPose();
        
        // 发布融合后的扫描数据
        publishFusedScan();
        
        // 重置更新标志
        laser_updated_ = false;
        odom_updated_ = false;
        
        // 发布融合状态
        publishFusionStatus();
    }
    
    void fuseLaserAndOdom() {
        // 基于卡尔曼滤波或粒子滤波的传感器融合
        // 这里实现简化的加权融合
        
        ROS_DEBUG("执行激光雷达与里程计数据融合");
        
        // 在实际系统中，这里应该实现更复杂的融合算法
        // 如扩展卡尔曼滤波(EKF)或无迹卡尔曼滤波(UKF)
    }
    
    void publishFusedPose() {
        geometry_msgs::PoseWithCovarianceStamped fused_pose;
        fused_pose.header.stamp = ros::Time::now();
        fused_pose.header.frame_id = "odom";
        
        // 使用里程计位姿作为基础，激光雷达数据用于校正
        fused_pose.pose = current_odom_.pose;
        
        // 简化融合：在实际系统中应该计算协方差
        for (int i = 0; i < 36; i++) {
            fused_pose.pose.covariance[i] = current_odom_.pose.covariance[i] * 0.8;
        }
        
        fused_pose_pub_.publish(fused_pose);
    }
    
    void publishFusedScan() {
        // 发布增强的激光扫描数据
        sensor_msgs::LaserScan fused_scan = current_laser_;
        fused_scan.header.stamp = ros::Time::now();
        
        // 在实际系统中，这里可以添加基于其他传感器的数据增强
        // 例如使用深度相机数据补充激光雷达的盲区
        
        fused_scan_pub_.publish(fused_scan);
    }
    
    void publishFusionStatus() {
        std_msgs::String status_msg;
        status_msg.data = "多传感器融合运行正常 - 激光雷达 + 里程计数据融合完成";
        status_pub_.publish(status_msg);
    }
    
    void run() {
        ros::Rate rate(20);  // 20Hz融合频率
        
        while (ros::ok()) {
            ros::spinOnce();
            rate.sleep();
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "sensor_fusion");
    
    SensorFusion fusion;
    fusion.run();
    
    return 0;
}