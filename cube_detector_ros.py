#!/usr/bin/env python3
"""
方块尺寸检测器 - ROS版本
基于点云数据检测方块的位置和尺寸
支持ROS参数服务器和launch文件配置
"""

import numpy as np
import open3d as o3d
import cv2
import os
import time
import glob
import sys
from typing import List, Tuple, Optional, Dict
from scipy import ndimage
from datetime import datetime

# 尝试导入ROS，如果失败则使用模拟的参数系统
try:
    import rospy
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False
    print("警告：ROS未安装，将使用命令行参数模式")

# 导入现有的性能计时器和检测器类
from cube_detector_optimized import PerformanceTimer, OptimizedCubeSizeDetector


class RosCubeDetector:
    """ROS版本的方块检测器"""

    def __init__(self):
        """初始化ROS检测器"""
        self.detector = None
        self.params = {}

        if ROS_AVAILABLE:
            rospy.init_node('cube_detector', anonymous=True)
            self.load_ros_params()
        else:
            print("ROS不可用，请使用launch文件或命令行参数运行")

    def load_ros_params(self):
        """从ROS参数服务器加载参数"""
        if not ROS_AVAILABLE:
            return

        # 获取所有参数
        self.params = {
            # 文件路径参数
            'input': rospy.get_param('~input', 'data'),
            'cube_locations': rospy.get_param('~cube_locations', 'data/cube_location.txt'),
            'output_file': rospy.get_param('~output_file', 'results/cube_detection_results.txt'),

            # 检测参数
            'cube_radius': rospy.get_param('~cube_radius', 2.0),
            'fine_radius': rospy.get_param('~fine_radius', 1.0),
            'height_min': rospy.get_param('~height_min', -0.2),
            'height_max': rospy.get_param('~height_max', 4.0),

            # 投影参数
            'projection_resolution': rospy.get_param('~projection_resolution', 0.01),
            'projection_padding': rospy.get_param('~projection_padding', 0.5),
            'median_filter_size': rospy.get_param('~median_filter_size', 3),
            'size_bias': rospy.get_param('~size_bias', 2.0),

            # 体素化参数
            'voxel_size': rospy.get_param('~voxel_size', 0.02),

            # 输出控制参数
            'save_projection_images': rospy.get_param('~save_projection_images', True),
            'projection_output_dir': rospy.get_param('~projection_output_dir', 'projection_images'),
            'verbose': rospy.get_param('~verbose', False),
            'quiet': rospy.get_param('~quiet', False),
        }

        print("从ROS参数服务器加载配置:")
        for key, value in self.params.items():
            print(f"  {key}: {value}")

    def create_detector(self):
        """创建检测器实例"""
        self.detector = OptimizedCubeSizeDetector(
            cube_radius=self.params['cube_radius'],
            fine_radius=self.params['fine_radius'],
            height_threshold=(self.params['height_min'], self.params['height_max']),
            pixel_size=self.params['projection_resolution'],
            projection_padding=self.params['projection_padding'],
            median_filter_size=self.params['median_filter_size'],
            size_bias=self.params['size_bias'],
            verbose=self.params['verbose'],
            save_projection_images=self.params['save_projection_images'],
            projection_output_dir=self.params['projection_output_dir'],
            voxel_size=self.params['voxel_size']
        )

    def run_detection(self):
        """运行检测流程"""
        if not self.detector:
            self.create_detector()

        print("=== ROS方块尺寸检测器 ===")
        print(f"开始时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")

        # 加载数据
        if not self.detector.load_pcd_file(self.params['input']):
            print("❌ 点云数据加载失败")
            return False

        if not self.detector.load_cube_locations(self.params['cube_locations']):
            print("❌ 方块位置数据加载失败")
            return False

        # 处理方块
        start_time = time.time()
        results = self.detector.process_cubes_optimized()
        total_time = time.time() - start_time

        if results:
            # 创建输出目录
            os.makedirs(os.path.dirname(self.params['output_file']), exist_ok=True)

            # 保存结果
            self.detector.save_results(results, self.params['output_file'])

            # 打印统计信息
            if not self.params['quiet']:
                self.detector.timer.print_summary()

            print(f"=== 检测完成 ===")
            print(f"总处理时间: {total_time:.3f}s")
            print(f"检测到 {len(results)} 个方块")

            # 发布结果到ROS话题（如果可用）
            if ROS_AVAILABLE:
                self.publish_results(results)

            return True
        else:
            print("❌ 检测失败")
            return False

    def publish_results(self, results):
        """发布检测结果到ROS话题"""
        if not ROS_AVAILABLE:
            return

        try:
            # 这里可以添加发布检测结果到ROS话题的代码
            # 例如：rospy.Publisher('/cube_detection_results', CubeDetectionArray, queue_size=10)
            rospy.loginfo(f"检测结果已处理，共 {len(results)} 个方块")
        except Exception as e:
            rospy.logwarn(f"发布ROS话题失败: {e}")


def main():
    """主函数"""
    # 检查是否在ROS环境中
    if ROS_AVAILABLE and 'roslaunch' in sys.argv[0]:
        # 通过roslaunch启动
        detector = RosCubeDetector()
        success = detector.run_detection()
        if success:
            rospy.loginfo("方块检测完成")
        else:
            rospy.logerr("方块检测失败")
    else:
        # 直接运行或通过命令行启动
        print("使用命令行参数模式运行...")
        print("请使用以下方式之一启动:")
        print("1. roslaunch cube_detector [配置文件].launch")
        print("2. python cube_detector_optimized.py [参数]")

        # 如果有命令行参数，尝试使用原始脚本
        if len(sys.argv) > 1:
            print("\n切换到原始脚本...")
            from cube_detector_optimized import main as original_main
            original_main()


if __name__ == "__main__":
    main()