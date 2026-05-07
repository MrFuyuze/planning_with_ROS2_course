基于 ROS2 的路径规划算法学习项目

## 📋 环境要求

Ubuntu 22.04 ROS2 Humble 

## 🔧 安装与编译

# 1. 克隆仓库
```bash
git clone https://github.com/MrFuyuze/planning_with_ROS2_course.git
cd planning_with_ROS2_course

# 安装 ROS2 依赖（根据你的发行版调整）
sudo apt update
rosdep install --from-paths src --ignore-src -r -y

# 2. 编译和运行

# 编译所有包
colcon build

# 启动规划算法节点
ros2 launch planning planning_node.py

# 启动运动节点
ros2 launch planning move_cmd_launch.py 
