#!/usr/bin/env python3
"""
方块尺寸检测器运行脚本
"""

import os
import sys
from cube_detector import CubeSizeDetector

def main():
    print("=" * 50)
    print("方块尺寸检测器")
    print("=" * 50)

    # 文件路径配置
    pcd_file = "data/scans.pcd"
    location_file = "data/cube_location.txt"
    output_file = "results/cube_detection_results.txt"

    # 检查输入文件是否存在
    if not os.path.exists(pcd_file):
        print(f"错误：找不到PCD文件 {pcd_file}")
        return False

    if not os.path.exists(location_file):
        print(f"错误：找不到位置文件 {location_file}")
        return False

    # 创建检测器实例
    print("初始化检测器...")
    detector = CubeSizeDetector(
        cube_radius=2.0,    # 初始过滤半径
        fine_radius=1.0,    # 精确检测半径
        height_threshold=(-0.5, 2.0)  # 高度阈值范围
    )

    # 加载数据
    print(f"加载PCD文件: {pcd_file}")
    if not detector.load_pcd_file(pcd_file):
        return False

    print(f"加载位置文件: {location_file}")
    if not detector.load_cube_locations(location_file):
        return False

    # 处理方块检测
    print("\n开始方块检测...")
    results = detector.process_cubes()

    if results:
        # 创建输出目录
        os.makedirs(os.path.dirname(output_file), exist_ok=True)

        # 保存结果
        detector.save_results(results, output_file)

        print("\n" + "=" * 50)
        print("检测完成！")
        print("=" * 50)

        print("\n检测结果摘要：")
        for i, (x, y, z, width, height) in enumerate(results):
            print(f"方块{i+1}: 位置({x:.3f}, {y:.3f}, {z:.3f}), 尺寸({width:.3f}×{height:.3f})m")

        print(f"\n详细结果已保存到: {output_file}")
        return True
    else:
        print("检测失败！")
        return False

if __name__ == "__main__":
    success = main()
    sys.exit(0 if success else 1)