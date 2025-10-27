# 方块尺寸检测器 - ROS版本

这个版本支持通过ROS launch文件使用预设参数启动方块检测器。

## 🚀 快速开始

### 1. 使用默认配置启动
```bash
roslaunch cube_detector cube_detector_default.launch
```

### 2. 使用高精度配置启动
```bash
roslaunch cube_detector cube_detector_high_precision.launch
```

### 3. 使用快速处理配置启动
```bash
roslaunch cube_detector cube_detector_fast.launch
```

### 4. 使用测试配置启动
```bash
roslaunch cube_detector cube_detector_test.launch
```

### 5. 使用等待触发配置启动
```bash
roslaunch cube_detector cube_detector_wait_for_trigger.launch
```

## 📋 Launch文件说明

### cube_detector_default.launch
- **用途**: 标准检测配置
- **特点**: 平衡精度和速度
- **适用场景**: 日常使用

### cube_detector_high_precision.launch
- **用途**: 高精度检测
- **特点**:
  - 更小的体素大小 (0.01m)
  - 更高的投影分辨率 (0.005m/像素)
  - 更严格的过滤半径
- **适用场景**: 需要精确测量的应用

### cube_detector_fast.launch
- **用途**: 快速处理
- **特点**:
  - 较大的体素大小 (0.05m)
  - 较低的投影分辨率 (0.02m/像素)
  - 不保存投影图像
  - 安静模式输出
- **适用场景**: 大批量数据处理或实时检测

### cube_detector_test.launch
- **用途**: 开发和测试
- **特点**:
  - 详细输出信息
  - 保存投影图像
  - 中等精度设置
- **适用场景**: 调试和参数调优

### cube_detector_wait_for_trigger.launch
- **用途**: 等待触发信号启动
- **特点**:
  - 启动后等待外部触发信号
  - 支持ROS话题触发
  - 可设置自动触发超时
  - 发布状态信息
- **适用场景**: 集成到自动化系统、远程控制触发

## ⚙️ 参数配置

每个launch文件都支持以下参数的覆盖：

### 文件路径参数
- `input_path`: 输入点云文件路径或目录
- `cube_locations`: 方块位置文件路径
- `output_file`: 输出结果文件路径

### 检测参数
- `cube_radius`: 初始点云过滤半径（米）
- `fine_radius`: 精确检测时点云过滤半径（米）
- `height_min`: 点云高度最小阈值（米）
- `height_max`: 点云高度最大阈值（米）

### 投影参数
- `projection_resolution`: 点云投影分辨率（米/像素）
- `projection_padding`: 投影图像边距（米）
- `median_filter_size`: 中值滤波核大小
- `size_bias`: 尺寸偏置值（米）

### 体素化参数
- `voxel_size`: 体素化网格大小（米）

### 输出控制参数
- `save_projection_images`: 是否保存投影图像
- `projection_output_dir`: 投影图像保存目录
- `verbose`: 显示详细处理信息
- `quiet`: 安静模式

### 触发控制参数
- `wait_for_trigger`: 是否等待触发信号再开始检测
- `trigger_topic`: 触发信号话题名称
- `auto_trigger_timeout`: 自动触发超时时间（秒），0表示无超时

## 🔧 自定义参数

### 方法1: 通过命令行覆盖参数
```bash
roslaunch cube_detector cube_detector_default.launch \
    voxel_size:=0.01 \
    verbose:=true \
    cube_radius:=2.5
```

### 方法2: 创建自定义launch文件
复制现有的launch文件并修改参数：

```xml
<launch>
  <!-- 自定义参数 -->
  <arg name="voxel_size" default="0.015" doc="自定义体素大小"/>
  <arg name="cube_radius" default="2.2" doc="自定义过滤半径"/>

  <!-- 其他参数... -->

  <node name="cube_detector_custom" pkg="cube_size_detector" type="cube_detector_ros.py" output="screen">
    <param name="voxel_size" value="$(arg voxel_size)"/>
    <param name="cube_radius" value="$(arg cube_radius)"/>
    <!-- 其他参数... -->
  </node>
</launch>
```

## 📁 文件结构

```
cube_size_detector/
├── launch/
│   ├── cube_detector_default.launch
│   ├── cube_detector_high_precision.launch
│   ├── cube_detector_fast.launch
│   └── cube_detector_test.launch
├── scripts/
│   ├── cube_detector_ros.py
│   ├── cube_detector_optimized.py
│   └── merge_scans.py
├── data/
├── results/
├── package.xml
├── CMakeLists.txt
└── README_ROS.md
```

## 🛠️ ROS环境设置

1. **确保ROS环境已安装**
```bash
# Ubuntu/Debian
sudo apt-get install ros-noetic-desktop-full

# 或者根据你的ROS版本
```

2. **设置ROS工作空间**
```bash
cd /path/to/your/catkin_ws
catkin_make
source devel/setup.bash
```

3. **运行检测器**
```bash
# 使用任意launch文件
roslaunch cube_detector cube_detector_default.launch
```

## 📊 输出结果

检测结果将保存在：
- 主要结果: `results/cube_detection_results.txt`
- 投影图像: `projection_images/`（如果启用）

## 🐛 故障排除

### 常见问题

1. **ImportError: No module named 'rospy'**
   - 确保已安装ROS
   - 确保已source ROS环境

2. **权限错误**
   ```bash
   chmod +x scripts/cube_detector_ros.py
   ```

3. **找不到launch文件**
   - 确保在正确的ROS工作空间中
   - 确保已运行 `catkin_make`

4. **参数不生效**
   - 检查launch文件中的参数名称
   - 确保使用了正确的参数覆盖语法 `param:=value`

## 📝 使用示例

### 批量处理不同精度的检测
```bash
# 高精度检测
roslaunch cube_detector cube_detector_high_precision.launch \
    output_file:=results/high_precision_results.txt

# 快速检测
roslaunch cube_detector cube_detector_fast.launch \
    output_file:=results/fast_results.txt

# 对比分析
diff results/high_precision_results.txt results/fast_results.txt
```

### 调试特定参数
```bash
# 测试不同体素大小的影响
roslaunch cube_detector cube_detector_test.launch \
    voxel_size:=0.01 verbose:=true

roslaunch cube_detector cube_detector_test.launch \
    voxel_size:=0.05 verbose:=true
```

## 🎯 触发功能使用

### 基本触发使用

1. **启动等待触发的检测器**
```bash
roslaunch cube_detector cube_detector_wait_for_trigger.launch
```

2. **发送触发信号**
```bash
rostopic pub /cube_detector/trigger std_msgs/Bool "data: true" --once
```

3. **监控状态**
```bash
rostopic echo /cube_detector/status
```

### 高级触发配置

1. **使用自定义触发话题**
```bash
roslaunch cube_detector cube_detector_default.launch \
    wait_for_trigger:=true \
    trigger_topic:=/my_system/detection_trigger
```

2. **设置自动触发超时**
```bash
roslaunch cube_detector cube_detector_wait_for_trigger.launch \
    auto_trigger_timeout:=30.0  # 30秒后自动触发
```

3. **组合参数使用**
```bash
roslaunch cube_detector cube_detector_high_precision.launch \
    wait_for_trigger:=true \
    trigger_topic:=/high_precision_trigger \
    auto_trigger_timeout:=60.0
```

### 触发状态说明

检测器会发布以下状态信息到`/cube_detector/status`话题：
- `waiting_for_trigger`: 等待触发信号
- `triggered`: 收到触发信号
- `auto_triggered`: 超时自动触发
- `loading_data`: 正在加载数据
- `processing`: 正在处理检测
- `completed`: 检测完成
- `failed`: 检测失败
- `cancelled`: 用户取消

### 编程示例

**Python脚本触发示例：**
```python
#!/usr/bin/env python3
import rospy
from std_msgs.msg import Bool

def trigger_detection():
    rospy.init_node('trigger_sender')
    trigger_pub = rospy.Publisher('/cube_detector/trigger', Bool, queue_size=10)

    rospy.sleep(1)  # 等待发布器就绪

    trigger_msg = Bool()
    trigger_msg.data = True
    trigger_pub.publish(trigger_msg)

    print("触发信号已发送")

if __name__ == '__main__':
    trigger_detection()
```

通过launch文件，你可以轻松地使用预设的参数配置来启动方块检测器，无需手动输入复杂的命令行参数！