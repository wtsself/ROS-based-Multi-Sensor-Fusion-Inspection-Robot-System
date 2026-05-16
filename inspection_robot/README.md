# 基于ROS的室内巡检机器人

## 项目概述

本项目实现了一个基于ROS的室内巡检机器人系统，用于室内环境的自主建图、路径规划和目标检测。系统采用多传感器融合技术，能够高效地对室内区域进行环境建模、自主导航和智能巡检。

## 核心功能

### 🗺️ 建图与定位
- **Gmapping SLAM算法**：基于粒子滤波的环境建图
- **AMCL定位**：自适应蒙特卡洛定位，实现精确重定位
- **多传感器融合**：激光雷达+深度相机数据融合

### 🧭 路径规划与导航
- **A*全局路径规划**：最优路径搜索算法
- **DWA局部路径规划**：动态窗口避障算法
- **实时避障**：基于代价地图的智能避障

### 👁️ 视觉检测
- **目标检测**：支持多种检测后端（模拟/OpenCV/YOLO）
- **可配置检测任务**：通过ROS参数灵活配置检测目标
- **异常检测**：实时监测环境异常

### 🚨 应急响应
- **自动报警**：检测到异常时自动触发警报
- **安全撤离**：自动移动到安全位置
- **持续监控**：对危险区域进行持续监控

## 系统架构

```
控制层 (PC端)
    ↓
ROS系统层 (Ubuntu + ROS)
    ↓
驱动层 (Jetson Nano / 工控机)
    ↓
硬件层 (激光雷达+深度相机+移动底盘)
```

## 硬件配置

- **主控板**：Jetson Nano / 工控机
- **传感器**：
  - 激光雷达（如思岚S2）
  - 深度相机（如Asttra Pro Plus）
- **驱动系统**：四轮麦克纳姆轮全向移动平台
- **通讯**：WIFI局域网通讯

## 软件架构

### ROS节点
- `sensor_fusion` - 多传感器融合节点
- `gmapping_slam` - 建图节点
- `path_planner` - 路径规划节点
- `vision_detector` - 视觉检测节点
- `robot_control` - 机器人控制节点

### 核心算法
- **建图**：Gmapping + 粒子滤波
- **定位**：AMCL自适应定位
- **规划**：A* + DWA算法
- **检测**：可配置检测框架

## 快速开始

### 1. 环境要求
- Ubuntu 16.04 / 18.04 / 20.04
- ROS Kinetic / Melodic / Noetic
- Python 2.7 / 3.x（根据ROS版本适配）
- OpenCV 3.x / 4.x

### 2. 编译项目
```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 3. 启动系统
```bash
roslaunch inspection_robot inspection_robot.launch
```

### 4. 运行演示
```bash
rosrun inspection_robot inspection_demo.py
```

## 演示功能

系统演示包含以下完整流程：

1. **建图演示** - 环境探索与地图构建
2. **导航演示** - 自主路径规划与避障
3. **检测演示** - 视觉异常检测
4. **应急演示** - 异常响应与安全撤离

## 技术特色

### 多传感器融合
- 激光雷达环境感知
- 深度相机视觉检测
- IMU姿态估计
- 轮式里程计定位

### 全天候巡检
- 持续自主运行
- 自动充电与续航管理
- 远程监控与控制
- 智能任务调度

## 性能指标

- **建图精度**：±5cm
- **导航精度**：±10cm
- **检测准确率**：>90%
- **响应时间**：< 2秒

## 应用场景

- 🏢 室内安全巡检
- 🏬 办公环境监控
- 🏭 工厂设备巡检
- 🏥 医院环境监测
- 🏫 实验室巡查

## 文件结构

```
inspection_robot/
├── src/                    # C++源文件
│   ├── robot_control.cpp   # 机器人控制
│   ├── sensor_fusion.cpp   # 传感器融合
│   └── path_planner.cpp    # 路径规划(参考)
├── scripts/                # Python脚本
│   ├── mapping_node.py     # 建图节点
│   ├── path_planner.py     # 路径规划
│   └── vision_detector.py  # 视觉检测
├── launch/                 # 启动文件
│   └── inspection_robot.launch
├── demo/                   # 演示脚本
│   └── inspection_demo.py
├── docs/                   # 文档
│   └── 项目分析与修改方案.md
├── package.xml             # ROS包配置
├── CMakeLists.txt          # 编译配置
└── README.md               # 项目说明
```

## 作者

- **陆智恒** - 机器人工程专业毕业设计

---

*本项目为机器人工程专业本科毕业设计课题——基于ROS的室内巡检机器人系统*