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
    from std_msgs.msg import Bool, String
    from geometry_msgs.msg import Point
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
        self.trigger_received = False
        self.detection_running = False
        self.detection_completed = False
        print(rospy.get_namespace())
        if ROS_AVAILABLE:
            # 过滤掉ROS内部参数，避免参数解析错误
            filtered_argv = [arg for arg in sys.argv if not arg.startswith('__')]
            rospy.init_node('cube_detector', anonymous=True, argv=filtered_argv)
            self.load_ros_params()
            self.setup_ros_subscribers()
            self.setup_ros_publishers()
        else:
            print("ROS不可用，请使用launch文件或命令行参数运行")

    def _parse_bool_param(self, value):
        """解析布尔值参数，处理字符串到布尔值的转换"""
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.lower() in ('true', '1', 'yes', 'on')
        return bool(value)

    def load_ros_params(self):
        """从ROS参数服务器加载参数"""
        if not ROS_AVAILABLE:
            return

        # 获取所有参数
        try:
            # 文件路径参数
            input_param = rospy.get_param('/cube_detector/input')
            if not input_param or input_param == '':
                input_param = rospy.get_param('/cube_detector/input_path', 'data')

            self.params = {
                # 文件路径参数
                'input': input_param,
                'cube_locations': rospy.get_param('/cube_detector/cube_locations', 'data/cube_location.txt'),
                'output_file': rospy.get_param('/cube_detector/output_file', 'results/cube_detection_results.txt'),

                # 检测参数
                'cube_radius': rospy.get_param('/cube_detector/cube_radius', 2.0),
                'fine_radius': rospy.get_param('/cube_detector/fine_radius', 1.0),
                'height_min': rospy.get_param('/cube_detector/height_min', -0.2),
                'height_max': rospy.get_param('/cube_detector/height_max', 4.0),

                # 投影参数
                'projection_resolution': rospy.get_param('/cube_detector/projection_resolution', 0.01),
                'projection_padding': rospy.get_param('/cube_detector/projection_padding', 0.5),
                'median_filter_size': rospy.get_param('/cube_detector/median_filter_size', 3),
                'size_bias': rospy.get_param('/cube_detector/size_bias', 2.0),

                # 体素化参数
                'voxel_size': rospy.get_param('/cube_detector/voxel_size', 0.02),

                # 输出控制参数 - 处理布尔值转换
                'save_projection_images': self._parse_bool_param(rospy.get_param('/cube_detector/save_projection_images', 'true')),
                'projection_output_dir': rospy.get_param('/cube_detector/projection_output_dir', 'projection_images'),
                'verbose': self._parse_bool_param(rospy.get_param('/cube_detector/verbose', 'false')),
                'quiet': self._parse_bool_param(rospy.get_param('/cube_detector/quiet', 'false')),

                # 触发控制参数 - 处理布尔值转换
                'wait_for_trigger': self._parse_bool_param(rospy.get_param('/cube_detector/wait_for_trigger', 'false')),
                'trigger_topic': rospy.get_param('/cube_detector/trigger_topic', '/cube_detector/trigger'),
                'auto_trigger_timeout': rospy.get_param('/cube_detector/auto_trigger_timeout', 0.0),  # 0表示无超时
            }
        except Exception as e:
            rospy.logwarn(f"从ROS参数服务器加载参数失败: {e}")
            rospy.logwarn("使用默认参数...")
            # 使用默认参数
            self.params = {
                'input': 'data',
                'cube_locations': 'data/cube_location.txt',
                'output_file': 'results/cube_detection_results.txt',
                'cube_radius': 2.0,
                'fine_radius': 1.0,
                'height_min': -0.2,
                'height_max': 4.0,
                'projection_resolution': 0.01,
                'projection_padding': 0.5,
                'median_filter_size': 3,
                'size_bias': 2.0,
                'voxel_size': 0.02,
                'save_projection_images': True,
                'projection_output_dir': 'projection_images',
                'verbose': False,
                'quiet': False,
                'wait_for_trigger': False,
                'trigger_topic': '/cube_detector/trigger',
                'auto_trigger_timeout': 0.0,
            }

        print("从ROS参数服务器加载配置:")
        for key, value in self.params.items():
            print(f"  {key}: {value}")

    def setup_ros_subscribers(self):
        """设置ROS话题订阅器"""
        if not ROS_AVAILABLE:
            return

        # 订阅触发信号话题
        rospy.Subscriber(self.params['trigger_topic'], Bool, self.trigger_callback)

        if self.params['verbose']:
            print(f"订阅触发话题: {self.params['trigger_topic']}")

    def setup_ros_publishers(self):
        """设置ROS话题发布器"""
        if not ROS_AVAILABLE:
            return

        # 状态发布器
        self.status_publisher = rospy.Publisher(
            '/cube_detector/status', String, queue_size=10)

        # 结果发布器
        self.result_publisher = rospy.Publisher(
            '/cube_detector/results', String, queue_size=10)

    def trigger_callback(self, msg):
        """触发信号回调函数"""
        if not self.detection_running and not self.detection_completed:
            self.trigger_received = True
            rospy.loginfo("收到触发信号，开始检测...")
            self.publish_status("triggered")

    def publish_status(self, status):
        """发布状态信息"""
        if ROS_AVAILABLE and hasattr(self, 'status_publisher'):
            status_msg = String()
            status_msg.data = status
            self.status_publisher.publish(status_msg)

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

    def wait_for_trigger(self):
        """等待触发信号"""
        if not self.params['wait_for_trigger']:
            return True

        print(f"\n=== 等待触发信号 ===")
        print(f"监听话题: {self.params['trigger_topic']}")
        print(f"发送触发命令: rostopic pub {self.params['trigger_topic']} std_msgs/Bool 'data: true'")

        if self.params['auto_trigger_timeout'] > 0:
            print(f"自动触发超时: {self.params['auto_trigger_timeout']}秒")

        print("按 Ctrl+C 退出等待")
        self.publish_status("waiting_for_trigger")

        # 等待触发信号
        rate = rospy.Rate(10)  # 10Hz
        start_time = time.time()

        try:
            while not rospy.is_shutdown() and not self.trigger_received:
                if self.params['auto_trigger_timeout'] > 0:
                    elapsed = time.time() - start_time
                    if elapsed >= self.params['auto_trigger_timeout']:
                        print(f"\n⏰ 超时自动触发 ({self.params['auto_trigger_timeout']}秒)")
                        self.trigger_received = True
                        rospy.loginfo("超时自动触发，开始检测...")
                        self.publish_status("auto_triggered")
                        break

                rate.sleep()
        except KeyboardInterrupt:
            print("\n⚠️ 用户取消，退出等待")
            self.publish_status("cancelled")
            return False

        if not self.trigger_received:
            print("\n⚠️ ROS节点关闭，退出等待")
            return False

        return True

    def run_detection(self):
        """运行检测流程"""
        if not self.detector:
            self.create_detector()

        print("=== ROS方块尺寸检测器 ===")
        print(f"开始时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")

        # 等待触发信号（如果需要）
        if not self.wait_for_trigger():
            return False

        self.detection_running = True
        self.publish_status("loading_data")

        # 加载数据
        if not self.detector.load_pcd_file(self.params['input']):
            print("❌ 点云数据加载失败")
            self.publish_status("data_load_failed")
            self.detection_running = False
            return False

        if not self.detector.load_cube_locations(self.params['cube_locations']):
            print("❌ 方块位置数据加载失败")
            self.publish_status("location_load_failed")
            self.detection_running = False
            return False

        self.publish_status("processing")
        print(f"\n=== 开始处理 ===")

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

            self.detection_running = False
            self.detection_completed = True
            self.publish_status("completed")
            return True
        else:
            print("❌ 检测失败")
            self.detection_running = False
            self.publish_status("failed")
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

    # 检查是否包含ROS内部参数
    has_ros_params = any(arg.startswith('__') for arg in sys.argv)

    # 检查是否在ROS环境中
    if ROS_AVAILABLE and (has_ros_params or 'roslaunch' in sys.argv[0] or len(sys.argv) == 1):
        # 通过roslaunch启动或无参数直接启动
        try:
            detector = RosCubeDetector()
            success = detector.run_detection()
            if success:
                if ROS_AVAILABLE:
                    rospy.loginfo("方块检测完成")
                else:
                    print("方块检测完成")
            else:
                if ROS_AVAILABLE:
                    rospy.logerr("方块检测失败")
                else:
                    print("方块检测失败")
        except Exception as e:
            print(f"ROS检测器运行失败: {e}")
            if has_ros_params:
                print("检测到ROS内部参数，但ROS初始化失败")
            print("切换到原始脚本...")
            from cube_detector_optimized import main as original_main
            original_main()
    else:
        # 直接运行或通过命令行启动
        print("使用命令行参数模式运行...")
        print("请使用以下方式之一启动:")
        print("1. roslaunch cube_size_detector [配置文件].launch")
        print("2. python cube_detector_optimized.py [参数]")
        print("3. python cube_detector_ros.py (使用默认参数)")

        # 如果有命令行参数，尝试使用原始脚本
        if len(sys.argv) > 1:
            print("\n切换到原始脚本...")
            # 过滤掉ROS内部参数
            filtered_argv = [arg for arg in sys.argv if not arg.startswith('__')]
            sys.argv = filtered_argv
            from cube_detector_optimized import main as original_main
            original_main()
        else:
            print("\n使用默认ROS参数...")
            try:
                detector = RosCubeDetector()
                success = detector.run_detection()
                if success:
                    print("方块检测完成")
                else:
                    print("方块检测失败")
            except Exception as e:
                print(f"默认ROS检测失败: {e}")
                print("请使用 roslaunch 或直接运行 cube_detector_optimized.py")


if __name__ == "__main__":
    main()