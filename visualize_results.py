#!/usr/bin/env python3
"""
结果可视化脚本
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from mpl_toolkits.mplot3d import Axes3D
import os

def plot_detection_results():
    """
    绘制检测结果可视化图表
    """
    # 读取结果文件
    result_file = "results/cube_detection_results.txt"
    if not os.path.exists(result_file):
        print(f"找不到结果文件: {result_file}")
        return

    # 解析结果数据
    positions = []
    sizes = []

    with open(result_file, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    for line in lines:
        if line.startswith('方块') and ':' in line:
            parts = line.split(':')[1].strip().split(', ')
            if len(parts) == 5:
                x, y, z, width, height = map(float, parts)
                positions.append([x, y, z])
                sizes.append([width, height])

    positions = np.array(positions)
    sizes = np.array(sizes)

    print(f"可视化 {len(positions)} 个方块检测结果")

    # 创建图形
    fig = plt.figure(figsize=(15, 10))

    # 3D位置图
    ax1 = fig.add_subplot(221, projection='3d')
    ax1.scatter(positions[:, 0], positions[:, 1], positions[:, 2],
               c='red', s=100, alpha=0.7, edgecolors='black')

    # 添加方块标签
    for i, pos in enumerate(positions):
        ax1.text(pos[0], pos[1], pos[2], f'  {i+1}', fontsize=10)

    ax1.set_xlabel('X坐标 (m)')
    ax1.set_ylabel('Y坐标 (m)')
    ax1.set_zlabel('Z坐标 (m)')
    ax1.set_title('方块3D位置分布')
    ax1.grid(True, alpha=0.3)

    # XY平面投影
    ax2 = fig.add_subplot(222)
    for i, (pos, size) in enumerate(zip(positions, sizes)):
        # 绘制方块矩形
        rect = patches.Rectangle((pos[0] - size[0]/2, pos[1] - size[1]/2),
                               size[0], size[1],
                               linewidth=2, edgecolor='blue',
                               facecolor='lightblue', alpha=0.6)
        ax2.add_patch(rect)

        # 添加中心点
        ax2.plot(pos[0], pos[1], 'ro', markersize=8)
        ax2.text(pos[0], pos[1], f'  {i+1}', fontsize=10, fontweight='bold')

    ax2.set_xlabel('X坐标 (m)')
    ax2.set_ylabel('Y坐标 (m)')
    ax2.set_title('方块XY平面投影')
    ax2.grid(True, alpha=0.3)
    ax2.axis('equal')

    # 尺寸分布柱状图
    ax3 = fig.add_subplot(223)
    width_indices = np.arange(len(positions))
    width = 0.35

    bars1 = ax3.bar(width_indices - width/2, sizes[:, 0], width,
                    label='宽度', alpha=0.8, color='skyblue')
    bars2 = ax3.bar(width_indices + width/2, sizes[:, 1], width,
                    label='高度', alpha=0.8, color='lightcoral')

    ax3.set_xlabel('方块编号')
    ax3.set_ylabel('尺寸 (m)')
    ax3.set_title('方块尺寸分布')
    ax3.set_xticks(width_indices)
    ax3.set_xticklabels([f'方块{i+1}' for i in range(len(positions))])
    ax3.legend()
    ax3.grid(True, alpha=0.3)

    # 添加数值标签
    for bar in bars1:
        height = bar.get_height()
        ax3.text(bar.get_x() + bar.get_width()/2., height,
                f'{height:.3f}m', ha='center', va='bottom', fontsize=8)

    for bar in bars2:
        height = bar.get_height()
        ax3.text(bar.get_x() + bar.get_width()/2., height,
                f'{height:.3f}m', ha='center', va='bottom', fontsize=8)

    # 统计信息
    ax4 = fig.add_subplot(224)
    ax4.axis('off')

    # 计算统计信息
    avg_width = np.mean(sizes[:, 0])
    avg_height = np.mean(sizes[:, 1])
    std_width = np.std(sizes[:, 0])
    std_height = np.std(sizes[:, 1])

    stats_text = f"""
    检测统计信息
    ================

    检测方块数量: {len(positions)}

    尺寸统计:
    - 平均宽度: {avg_width:.3f} ± {std_width:.3f} m
    - 平均高度: {avg_height:.3f} ± {std_height:.3f} m

    位置范围:
    - X: {positions[:, 0].min():.2f} ~ {positions[:, 0].max():.2f} m
    - Y: {positions[:, 1].min():.2f} ~ {positions[:, 1].max():.2f} m
    - Z: {positions[:, 2].min():.2f} ~ {positions[:, 2].max():.2f} m
    """

    ax4.text(0.1, 0.9, stats_text, transform=ax4.transAxes,
            fontsize=11, verticalalignment='top', fontfamily='monospace')

    plt.tight_layout()

    # 保存图像
    output_dir = "results"
    os.makedirs(output_dir, exist_ok=True)
    output_file = os.path.join(output_dir, "detection_visualization.png")
    plt.savefig(output_file, dpi=300, bbox_inches='tight')

    print(f"可视化图表已保存到: {output_file}")
    plt.show()

def compare_with_original():
    """
    与原始位置进行对比
    """
    # 读取原始位置
    original_file = "data/cube_location.txt"
    result_file = "results/cube_detection_results.txt"

    if not os.path.exists(original_file) or not os.path.exists(result_file):
        print("找不到必要文件进行对比")
        return

    # 解析原始位置
    original_positions = []
    with open(original_file, 'r') as f:
        lines = f.readlines()

    for line in lines:
        line = line.strip()
        if line and not line.startswith('cube'):
            coords = line.split(',')
            if len(coords) == 3:
                x, y, z = map(float, coords)
                original_positions.append([x, y, z])

    original_positions = np.array(original_positions)

    # 解析检测结果
    detected_positions = []
    with open(result_file, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    for line in lines:
        if line.startswith('方块') and ':' in line:
            parts = line.split(':')[1].strip().split(', ')
            if len(parts) == 5:
                x, y, z, _, _ = map(float, parts)
                detected_positions.append([x, y, z])

    detected_positions = np.array(detected_positions)

    if len(original_positions) != len(detected_positions):
        print("原始位置和检测结果数量不匹配")
        return

    # 计算位置差异
    differences = detected_positions - original_positions
    distances = np.linalg.norm(differences[:, :2], axis=1)  # 只计算XY平面距离

    print(f"\n位置对比分析 ({len(original_positions)} 个方块):")
    print("=" * 60)
    print(f"{'方块':<6} {'原始位置':<20} {'检测位置':<20} {'距离(m)':<10}")
    print("-" * 60)

    for i in range(len(original_positions)):
        orig = original_positions[i]
        det = detected_positions[i]
        dist = distances[i]
        print(f"方块{i+1:<4} ({orig[0]:.1f},{orig[1]:.1f})   ({det[0]:.1f},{det[1]:.1f})   {dist:.3f}")

    print("-" * 60)
    print(f"平均位置偏差: {np.mean(distances):.3f} m")
    print(f"最大位置偏差: {np.max(distances):.3f} m")
    print(f"最小位置偏差: {np.min(distances):.3f} m")

if __name__ == "__main__":
    print("=" * 50)
    print("方块检测结果可视化")
    print("=" * 50)

    # 绘制检测结果
    plot_detection_results()

    # 与原始位置对比
    compare_with_original()

    print("\n可视化完成！")