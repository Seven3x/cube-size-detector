"""
方块尺寸检测器 - 优化版本
基于点云数据检测方块的位置和尺寸
性能优化：向量化计算、批量处理、减少重复计算
"""

import numpy as np
import open3d as o3d
import cv2
import argparse
import os
import time
import glob
from typing import List, Tuple, Optional, Dict
from scipy import ndimage
from datetime import datetime


class PerformanceTimer:
    """性能计时器"""
    def __init__(self):
        self.timers = {}
        self.start_times = {}

    def start(self, name: str):
        """开始计时"""
        self.start_times[name] = time.time()

    def end(self, name: str):
        """结束计时"""
        if name in self.start_times:
            elapsed = time.time() - self.start_times[name]
            if name not in self.timers:
                self.timers[name] = []
            self.timers[name].append(elapsed)

    def get_summary(self) -> Dict:
        """获取计时摘要"""
        summary = {}
        for name, times in self.timers.items():
            summary[name] = {
                'total': sum(times),
                'average': np.mean(times),
                'count': len(times)
            }
        return summary

    def print_summary(self):
        """打印计时摘要"""
        summary = self.get_summary()
        print("\n=== 性能统计 ===")
        total_time = 0
        for name, stats in summary.items():
            print(f"{name}: {stats['total']:.3f}s (平均: {stats['average']:.3f}s × {stats['count']}次)")
            total_time += stats['total']
        print(f"总处理时间: {total_time:.3f}s")


class OptimizedCubeSizeDetector:
    def __init__(self, cube_radius=2.0, fine_radius=1.0, height_threshold=(-0.5, 2.0),
                 pixel_size=0.01, projection_padding=0.5, median_filter_size=5,
                 size_bias=2.0, verbose=False, save_projection_images=True,
                 projection_output_dir="projection_images", voxel_size=0.02):
        """
        初始化方块检测器 - 优化版本

        Args:
            cube_radius: 初始点云过滤半径（米）
            fine_radius: 精确检测时点云过滤半径（米）
            height_threshold: 点云高度阈值范围（米）
            pixel_size: 投影图像像素大小（米）
            projection_padding: 投影图像边距（米）
            median_filter_size: 中值滤波核大小
            size_bias: 尺寸偏置值（米）
            verbose: 是否显示详细信息
            save_projection_images: 是否保存投影图像
            projection_output_dir: 投影图像输出目录
            voxel_size: 体素化网格大小（米），设置为0表示不进行体素化
        """
        self.cube_radius = cube_radius
        self.fine_radius = fine_radius
        self.height_threshold = height_threshold
        self.pixel_size = pixel_size
        self.projection_padding = projection_padding
        self.median_filter_size = median_filter_size
        self.size_bias = size_bias
        self.verbose = verbose
        self.save_projection_images = save_projection_images
        self.projection_output_dir = projection_output_dir
        self.voxel_size = voxel_size
        self.pcd = None
        self.cube_points = []
        self.precise_cube_centers = []
        self.pcd_points = None  # 缓存点云数据
        self.timer = PerformanceTimer()

    def voxel_downsample(self, voxel_size: float = None) -> bool:
        """
        体素化下采样预处理

        Args:
            voxel_size: 体素大小（米），如果为None则使用self.voxel_size

        Returns:
            bool: 处理是否成功
        """
        if self.pcd is None:
            print("错误：请先加载点云数据")
            return False

        if voxel_size is None:
            voxel_size = self.voxel_size

        # 如果体素大小为0或负数，则跳过体素化
        if voxel_size <= 0:
            if self.verbose:
                print("跳过体素化处理")
            return True

        self.timer.start("voxel_downsample")

        original_points = len(self.pcd_points)

        try:
            # 执行体素化下采样
            self.pcd = self.pcd.voxel_down_sample(voxel_size=voxel_size)
            self.pcd_points = np.asarray(self.pcd.points)  # 更新缓存的点云数据

            processed_points = len(self.pcd_points)
            reduction_ratio = (original_points - processed_points) / original_points * 100

            if self.verbose:
                print(f"体素化处理完成:")
                print(f"  原始点数: {original_points}")
                print(f"  处理后点数: {processed_points}")
                print(f"  减少比例: {reduction_ratio:.1f}%")
                print(f"  体素大小: {voxel_size}m")
            else:
                print(f"体素化处理: {original_points} -> {processed_points} 点 (减少{reduction_ratio:.1f}%)")

            self.timer.end("voxel_downsample")
            return True

        except Exception as e:
            print(f"体素化处理失败: {e}")
            self.timer.end("voxel_downsample")
            return False

    def load_pcd_file(self, input_path: str) -> bool:
        """
        读取PCD文件或合并data目录下的所有PCD文件

        Args:
            input_path: PCD文件路径或data目录路径

        Returns:
            bool: 读取是否成功
        """
        self.timer.start("load_pcd")
        try:
            # 检查输入是文件还是目录
            if os.path.isdir(input_path):
                # 如果是目录，读取目录下所有PCD文件并合并
                pcd_files = glob.glob(os.path.join(input_path, "*.pcd"))
                pcd_files.extend(glob.glob(os.path.join(input_path, "*.PCD")))  # 支持大写扩展名

                if not pcd_files:
                    print(f"在目录 {input_path} 中未找到PCD文件")
                    self.timer.end("load_pcd")
                    return False

                print(f"在目录 {input_path} 中找到 {len(pcd_files)} 个PCD文件:")
                for i, file in enumerate(pcd_files):
                    print(f"  {i+1}. {os.path.basename(file)}")

                # 合并所有PCD文件
                all_points = []
                total_points = 0

                for i, file_path in enumerate(pcd_files):
                    if self.verbose:
                        print(f"正在读取文件 {i+1}/{len(pcd_files)}: {os.path.basename(file_path)}")

                    pcd = o3d.io.read_point_cloud(file_path)
                    points = np.asarray(pcd.points)

                    if len(points) > 0:
                        all_points.append(points)
                        total_points += len(points)

                        if self.verbose:
                            print(f"  文件包含 {len(points)} 个点")

                if not all_points:
                    print("所有PCD文件都为空或读取失败")
                    self.timer.end("load_pcd")
                    return False

                # 合并所有点云
                merged_points = np.vstack(all_points)
                self.pcd = o3d.geometry.PointCloud()
                self.pcd.points = o3d.utility.Vector3dVector(merged_points)
                self.pcd_points = merged_points

                print(f"成功合并 {len(pcd_files)} 个PCD文件")
                print(f"合并后点云包含 {len(self.pcd_points)} 个点")

            else:
                # 如果是单个文件
                if not os.path.exists(input_path):
                    print(f"文件不存在: {input_path}")
                    self.timer.end("load_pcd")
                    return False

                self.pcd = o3d.io.read_point_cloud(input_path)
                self.pcd_points = np.asarray(self.pcd.points)  # 缓存点云数据
                print(f"成功读取PCD文件: {input_path}")
                print(f"点云包含 {len(self.pcd_points)} 个点")

            # 执行体素化预处理
            if not self.voxel_downsample():
                print("警告：体素化处理失败，继续使用原始点云数据")

            self.timer.end("load_pcd")
            return True
        except Exception as e:
            print(f"读取PCD文件失败: {e}")
            self.timer.end("load_pcd")
            return False

    def load_cube_locations(self, location_file: str) -> bool:
        """
        读取方块位置文件

        Args:
            location_file: 位置文件路径

        Returns:
            bool: 读取是否成功
        """
        self.timer.start("load_locations")
        try:
            with open(location_file, 'r') as f:
                lines = f.readlines()

            self.cube_points = []
            for line in lines:
                line = line.strip()
                if line and not line.startswith('cube'):
                    # 处理坐标行
                    coords = line.split(',')
                    if len(coords) == 3:
                        x, y, z = map(float, coords)
                        self.cube_points.append([x, y, z])

            self.cube_points = np.array(self.cube_points)
            print(f"成功读取 {len(self.cube_points)} 个方块位置")
            self.timer.end("load_locations")
            return True
        except Exception as e:
            print(f"读取位置文件失败: {e}")
            self.timer.end("load_locations")
            return False

    def filter_points_near_cubes_optimized(self, cube_centers: np.ndarray, radius: float) -> List[Dict]:
        """
        优化的点云过滤 - 向量化批量处理

        Args:
            cube_centers: 方块中心坐标
            radius: 过滤半径

        Returns:
            List[Dict]: 每个方块的点云块信息
        """
        self.timer.start("filter_points")
        cube_blocks = []

        # 向量化计算所有点到所有立方体中心的距离
        distances = np.linalg.norm(
            self.pcd_points[:, np.newaxis, :] - cube_centers[np.newaxis, :, :],
            axis=2
        )

        # 为每个立方体创建点云块
        for i, center in enumerate(cube_centers):
            mask = distances[:, i] <= radius
            filtered_points = self.pcd_points[mask]

            cube_blocks.append({
                'center': center,
                'points': filtered_points,
                'point_count': len(filtered_points),
                'indices': np.where(mask)[0]
            })

            print(f"方块位置 {center} 周围 {radius}m 内找到 {len(filtered_points)} 个点")

        self.timer.end("filter_points")
        return cube_blocks

    def project_to_2d_image_optimized(self, points: np.ndarray) -> Tuple[np.ndarray, Dict]:
        """
        优化的2D投影 - 向量化处理

        Args:
            points: 点云数据

        Returns:
            Tuple[np.ndarray, Dict]: 投影图像和元数据
        """
        self.timer.start("project_2d")

        # 过滤高度阈值
        mask = (points[:, 2] >= self.height_threshold[0]) & (points[:, 2] <= self.height_threshold[1])
        filtered_points = points[mask]

        if len(filtered_points) == 0:
            return np.zeros((100, 100), dtype=np.uint8), {'empty': True}

        # 计算图像尺寸
        x_min, x_max = filtered_points[:, 0].min(), filtered_points[:, 0].max()
        y_min, y_max = filtered_points[:, 1].min(), filtered_points[:, 1].max()

        # 添加边距
        margin = self.projection_padding
        x_min -= margin
        x_max += margin
        y_min -= margin
        y_max += margin

        # 计算图像尺寸
        width = int((x_max - x_min) / self.pixel_size)
        height = int((y_max - y_min) / self.pixel_size)

        # 向量化投影
        x_indices = ((filtered_points[:, 0] - x_min) / self.pixel_size).astype(int)
        y_indices = ((filtered_points[:, 1] - y_min) / self.pixel_size).astype(int)

        # 过滤有效索引
        valid_mask = (x_indices >= 0) & (x_indices < width) & (y_indices >= 0) & (y_indices < height)
        valid_x = x_indices[valid_mask]
        valid_y = y_indices[valid_mask]

        # 创建图像
        image = np.zeros((height, width), dtype=np.uint8)
        image[valid_y, valid_x] = 255

        metadata = {
            'x_range': (x_min, x_max),
            'y_range': (y_min, y_max),
            'shape': (height, width),
            'empty': False
        }

        self.timer.end("project_2d")
        return image, metadata

    def detect_center_and_size_optimized(self, image: np.ndarray) -> Tuple[Optional[Tuple[float, float]], Optional[Tuple[float, float]], List[Dict]]:
        """
        优化的中心点和尺寸检测 - 一次性轮廓处理

        Args:
            image: 输入2D图像

        Returns:
            Tuple: (中心点坐标, 尺寸信息, 所有有效矩形列表)
        """
        self.timer.start("detect_contours")

        # 中值滤波去噪
        denoised = cv2.medianBlur(image, self.median_filter_size)

        # 闭操作：先膨胀后腐蚀，连接相邻的区域
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        closed = cv2.morphologyEx(denoised, cv2.MORPH_CLOSE, kernel)

        # 寻找轮廓
        contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            self.timer.end("detect_contours")
            return None, None, []

        # 图像中心
        img_center_y, img_center_x = image.shape[0] // 2, image.shape[1] // 2
        img_center = np.array([img_center_x, img_center_y])

        best_contour = None
        best_rect = None
        min_distance = float('inf')
        all_valid_rects = []  # 存储所有有效的矩形信息

        for contour in contours:
            # 计算轮廓面积
            area = cv2.contourArea(contour)
            if area < 100:  # 面积阈值
                continue

            # 获取最小外接矩形
            rect = cv2.minAreaRect(contour)
            (x, y), (w, h), angle = rect

            # 计算长宽比
            aspect_ratio = max(w, h) / min(w, h) if min(w, h) > 0 else float('inf')

            # 过滤条件：面积和长宽比
            if area < 500 or aspect_ratio > 2:
                continue

            # 添加到所有有效矩形列表
            rect_info = {
                'center': (x, y),
                'size': (w, h),
                'angle': angle,
                'area': area,
                'aspect_ratio': aspect_ratio,
                'is_best': False
            }
            all_valid_rects.append(rect_info)

            # 计算到图像中心的距离
            rect_center = np.array([x, y])
            distance = np.linalg.norm(rect_center - img_center)

            # 选择距离最近的矩形
            if distance < min_distance:
                min_distance = distance
                best_contour = contour
                best_rect = rect

        if best_rect:
            center = best_rect[0]
            (_, _), (w, h), _ = best_rect

            # 中心点坐标 (y, x)
            center_point = (center[1], center[0])

            # 尺寸信息 (减去偏置值)
            bias = self.size_bias  # 使用配置的偏置值
            size_info = (h - bias, w - bias)

            # 标记最佳矩形
            for rect_info in all_valid_rects:
                if rect_info['center'] == center and rect_info['size'] == (w, h):
                    rect_info['is_best'] = True
                    break

            self.timer.end("detect_contours")
            return center_point, size_info, all_valid_rects

        self.timer.end("detect_contours")
        return None, None, all_valid_rects

    def convert_image_coords_to_world(self, image_coords: Tuple[float, float], metadata: Dict) -> Tuple[float, float]:
        """
        将图像坐标转换回世界坐标 - 优化版本

        Args:
            image_coords: 图像坐标 (y, x)
            metadata: 投影元数据

        Returns:
            Tuple[float, float]: 世界坐标 (x, y)
        """
        if metadata.get('empty', False):
            return (0.0, 0.0)

        y_img, x_img = image_coords
        height, width = metadata['shape']
        x_range = metadata['x_range']
        y_range = metadata['y_range']

        # 转换为世界坐标
        x_world = x_range[0] + (x_img / width) * (x_range[1] - x_range[0])
        y_world = y_range[0] + (y_img / height) * (y_range[1] - y_range[0])

        return (x_world, y_world)

    def process_cubes_optimized(self) -> List[Tuple[float, float, float, float, float]]:
        """
        优化的方块处理流程 - 批量处理和向量化计算

        Returns:
            List[Tuple]: 每个方块的结果 (x, y, z, width, height)
        """
        if self.pcd_points is None or len(self.cube_points) == 0:
            print("错误：请先加载PCD文件和方块位置")
            return []

        if self.verbose:
            print("开始优化的方块处理流程...")
        else:
            print("开始方块处理流程...")

        results = []

        # 步骤3-6：检测精确中心点
        if self.verbose:
            print("阶段1: 检测精确中心点...")
        else:
            print("检测精确中心点...")

        cube_blocks = self.filter_points_near_cubes_optimized(self.cube_points, self.cube_radius)

        if self.verbose:
            print(f"总共需要处理 {len(cube_blocks)} 个方块块")
        else:
            print(f"需要处理 {len(cube_blocks)} 个方块")

        precise_centers = []
        for i, block in enumerate(cube_blocks):
            if self.verbose:
                print(f"处理方块 {i+1}/{len(cube_blocks)} (点数: {block['point_count']})")

            if block['point_count'] < 10:  # 点数太少则跳过
                if self.verbose:
                    print(f"方块 {i+1} 点数过少，使用原始位置")
                precise_centers.append(block['center'])

                # 即使点数少，也保存投影图像以便调试
                if self.save_projection_images:
                    image, metadata = self.project_to_2d_image_optimized(block['points'])
                    self.save_projection_image(
                        image=image,
                        metadata=metadata,
                        cube_index=i,
                        stage="center_detection_few_points",
                        center_2d=None,
                        size_2d=None,
                        all_rects=None,
                        output_dir=self.projection_output_dir
                    )
                continue

            # 投影到2D图像
            image, metadata = self.project_to_2d_image_optimized(block['points'])

            # 检测中心点
            center_2d, _, all_rects = self.detect_center_and_size_optimized(image)

            # 保存投影图像（中心点检测阶段）
            if self.save_projection_images:
                self.save_projection_image(
                    image=image,
                    metadata=metadata,
                    cube_index=i,
                    stage="center_detection",
                    center_2d=center_2d,
                    size_2d=None,
                    all_rects=all_rects,
                    output_dir=self.projection_output_dir
                )

            if center_2d is not None:
                # 转换回世界坐标
                world_x, world_y = self.convert_image_coords_to_world(center_2d, metadata)
                world_z = block['center'][2]
                precise_centers.append([world_x, world_y, world_z])
                if self.verbose:
                    print(f"方块 {i+1} 精确中心: ({world_x:.3f}, {world_y:.3f}, {world_z:.3f})")
            else:
                if self.verbose:
                    print(f"方块 {i+1} 中心点检测失败，使用原始位置")
                precise_centers.append(block['center'])

        self.precise_cube_centers = np.array(precise_centers)

        # 步骤7-9：检测尺寸
        if self.verbose:
            print("\n阶段2: 检测方块尺寸...")
        else:
            print("检测方块尺寸...")

        fine_blocks = self.filter_points_near_cubes_optimized(self.precise_cube_centers, self.fine_radius)

        for i, block in enumerate(zip(fine_blocks, self.precise_cube_centers)):
            block_data, center = block
            if self.verbose:
                print(f"检测方块 {i+1}/{len(fine_blocks)} 尺寸 (点数: {block_data['point_count']})")

            if block_data['point_count'] < 10:  # 点数太少则跳过
                if self.verbose:
                    print(f"方块 {i+1} 点数过少，尺寸检测失败")
                results.append((center[0], center[1], center[2], 0.0, 0.0))
                continue

            # 投影到2D图像
            image, metadata = self.project_to_2d_image_optimized(block_data['points'])

            # 检测尺寸
            center_2d, size_2d, _ = self.detect_center_and_size_optimized(image)

            # 保存投影图像（尺寸检测阶段）
            if self.save_projection_images:
                self.save_projection_image(
                    image=image,
                    metadata=metadata,
                    cube_index=i,
                    stage="size_detection",
                    center_2d=center_2d,
                    size_2d=size_2d,
                    all_rects=None,
                    output_dir=self.projection_output_dir
                )

            if size_2d is not None:
                height_pixels, width_pixels = size_2d
                # 转换为实际尺寸
                actual_height = max(height_pixels * self.pixel_size, 0.1)
                actual_width = max(width_pixels * self.pixel_size, 0.1)

                results.append((center[0], center[1], center[2], actual_width, actual_height))
                if self.verbose:
                    print(f"方块 {i+1} 尺寸: 宽度={actual_width:.3f}m, 高度={actual_height:.3f}m")
            else:
                if self.verbose:
                    print(f"方块 {i+1} 尺寸检测失败")
                results.append((center[0], center[1], center[2], 0.0, 0.0))

        return results

    def save_projection_image(self, image: np.ndarray, metadata: Dict, cube_index: int,
                             stage: str, center_2d=None, size_2d=None,
                             all_rects=None, output_dir="projection_images"):
        """
        保存投影图像

        Args:
            image: 投影图像
            metadata: 投影元数据
            cube_index: 方块索引
            stage: 阶段标识 ("center_detection" 或 "size_detection")
            center_2d: 检测到的中心点 (可选)
            size_2d: 检测到的尺寸 (可选)
            all_rects: 所有检测到的矩形信息列表 (可选)
            output_dir: 输出目录
        """
        try:
            # 创建输出目录
            os.makedirs(output_dir, exist_ok=True)

            # 创建图像副本用于可视化
            vis_image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

            # 添加调试信息到图像
            cv2.putText(vis_image, f"Cube {cube_index+1:02d} - {stage}",
                       (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
            cv2.putText(vis_image, f"Shape: {image.shape}",
                       (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

            # 如果有所有矩形信息（用于中心点检测阶段）
            if all_rects is not None:
                for i, rect_info in enumerate(all_rects):
                    try:
                        center = rect_info['center']
                        w, h = rect_info['size']
                        angle = rect_info['angle']
                        is_best = rect_info['is_best']

                        # 创建旋转矩形的点
                        rect = ((center[0], center[1]), (w, h), angle)
                        box = cv2.boxPoints(rect)
                        box = np.array(box, dtype=np.int32)

                        # 选择颜色：最佳矩形用绿色，其他用黄色
                        if is_best:
                            color = (0, 255, 0)  # 绿色
                            thickness = 3
                        else:
                            color = (0, 255, 255)  # 黄色
                            thickness = 2

                        # 绘制矩形
                        # cv2.drawContours(vis_image, [box], 0, color, thickness)

                        # 在矩形中心添加编号
                        cv2.putText(vis_image, str(i+1),
                                   (int(center[0]-10), int(center[1]+5)),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                    except (ValueError, TypeError, IndexError) as e:
                        print(f"警告：绘制矩形 {i+1} 失败，跳过: {e}")

            # 如果有单个检测结果（用于尺寸检测阶段）
            if center_2d is not None:
                # 绘制中心点
                center_x, center_y = int(center_2d[1]), int(center_2d[0])
                cv2.circle(vis_image, (center_x, center_y), 5, (0, 0, 255), -1)
                cv2.circle(vis_image, (center_x, center_y), 8, (255, 255, 255), 2)

            if size_2d is not None and center_2d is not None:
                # 绘制矩形框
                try:
                    h_pixels, w_pixels = size_2d
                    center_x, center_y = int(center_2d[1]), int(center_2d[0])

                    # 确保尺寸为正数
                    h_pixels = max(0, h_pixels)
                    w_pixels = max(0, w_pixels)

                    # 计算矩形顶点
                    rect_corners = [
                        (int(center_x - w_pixels//2), int(center_y - h_pixels//2)),
                        (int(center_x + w_pixels//2), int(center_y - h_pixels//2)),
                        (int(center_x + w_pixels//2), int(center_y + h_pixels//2)),
                        (int(center_x - w_pixels//2), int(center_y + h_pixels//2))
                    ]

                    for i in range(4):
                        cv2.line(vis_image, rect_corners[i], rect_corners[(i+1)%4], (0, 255, 0), 2)
                except (ValueError, TypeError, IndexError) as e:
                    print(f"警告：绘制矩形框失败，跳过: {e}")

            # 保存图像
            filename = f"cube_{cube_index+1:02d}_{stage}.png"
            filepath = os.path.join(output_dir, filename)
            cv2.imwrite(filepath, vis_image)

            if self.verbose:
                rect_count = len(all_rects) if all_rects else 0
                print(f"  投影图像已保存: {filepath} (检测到 {rect_count} 个矩形)")

        except Exception as e:
            print(f"保存投影图像失败: {e}")

    def save_results(self, results: List[Tuple], output_file: str):
        """
        保存检测结果

        Args:
            results: 检测结果
            output_file: 输出文件路径
        """
        try:
            with open(output_file, 'w', encoding='utf-8') as f:
                f.write("方块位置和尺寸检测结果 (优化版本)\n")
                f.write("=" * 50 + "\n")
                f.write("格式: x坐标, y坐标, z坐标, 宽度(m), 高度(m)\n")
                f.write("=" * 50 + "\n")

                for i, (x, y, z, width, height) in enumerate(results):
                    f.write(f"方块{i+1}: {x:.3f}, {y:.3f}, {z:.3f}, {width:.3f}, {height:.3f}\n")

                f.write("=" * 50 + "\n")
                f.write(f"总计检测 {len(results)} 个方块\n")

            print(f"结果已保存到: {output_file}")
        except Exception as e:
            print(f"保存结果失败: {e}")


def main():
    parser = argparse.ArgumentParser(
        description='方块尺寸检测器 - 优化版本',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
使用示例:
  python cube_detector_optimized.py                    # 读取data目录下所有PCD文件并合并
  python cube_detector_optimized.py --input data/      # 读取data目录下所有PCD文件并合并
  python cube_detector_optimized.py --input data/test.pcd  # 读取单个PCD文件
  python cube_detector_optimized.py --cube-radius 2.5
  python cube_detector_optimized.py --projection-resolution 0.005
  python cube_detector_optimized.py --voxel-size 0.01   # 设置体素大小为0.01m
  python cube_detector_optimized.py --voxel-size 0      # 禁用体素化
        """
    )

    # 文件路径参数
    parser.add_argument('--input', '-i',
                       default='data',
                       help='输入点云文件路径或包含PCD文件的目录 (默认: data)')

    # 立方体位置过滤参数
    parser.add_argument('--cube-locations', '-c',
                       default='data/cube_location.txt',
                       help='立方体位置文件路径 (默认: data/cube_location.txt)')

    parser.add_argument('--cube-radius',
                       type=float, default=2.0,
                       help='初始点云过滤半径（米） (默认: 2.0)')

    parser.add_argument('--fine-radius',
                       type=float, default=1.0,
                       help='精确检测时点云过滤半径（米） (默认: 1.0)')

    # 高度阈值参数
    parser.add_argument('--height-min',
                       type=float, default=-0.2,
                       help='点云高度最小阈值（米） (默认: -0.5)')

    parser.add_argument('--height-max',
                       type=float, default=4.0,
                       help='点云高度最大阈值（米） (默认: 2.0)')

    # 投影参数
    parser.add_argument('--projection-resolution',
                       type=float, default=0.01,
                       help='点云投影分辨率（米/像素） (默认: 0.01)')

    parser.add_argument('--projection-padding',
                       type=float, default=0.5,
                       help='投影图像边距（米） (默认: 0.5)')

    # 中值滤波参数
    parser.add_argument('--median-filter-size',
                       type=int, default=3,
                       help='中值滤波核大小 (默认: 5)')

    # 尺寸偏置参数
    parser.add_argument('--size-bias',
                       type=float, default=2.0,
                       help='尺寸偏置值，从计算的最大尺寸中减去此值（米） (默认: 2.0)')

    # 体素化参数
    parser.add_argument('--voxel-size',
                       type=float, default=0.02,
                       help='体素化网格大小（米），设置为0表示不进行体素化 (默认: 0.02)')

    # 输出参数
    parser.add_argument('--output-file', '-o',
                       default='results/cube_detection_results_optimized.txt',
                       help='输出文件路径 (默认: results/cube_detection_results_optimized.txt)')

    # 投影图像输出参数
    parser.add_argument('--save-projection-images',
                       action='store_true',
                       default=True,
                       help='保存投影图像到文件')

    parser.add_argument('--projection-output-dir',
                       type=str, default='projection_images',
                       help='投影图像保存目录 (默认: projection_images)')

    # 输出控制参数
    parser.add_argument('--verbose', '-v',
                       action='store_true',
                       help='显示详细的处理信息')

    parser.add_argument('--quiet', '-q',
                       action='store_true',
                       help='只显示初始参数和最终结果，隐藏中间处理信息')

    args = parser.parse_args()

    # 输出控制
    if args.verbose and args.quiet:
        print("错误：--verbose 和 --quiet 参数不能同时使用")
        return

    print("=== 优化版本方块尺寸检测器 ===")
    print(f"开始时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")

    # 判断输入是目录还是文件
    if os.path.isdir(args.input):
        print(f"输入目录: {args.input}")
        pcd_files = glob.glob(os.path.join(args.input, "*.pcd"))
        pcd_files.extend(glob.glob(os.path.join(args.input, "*.PCD")))
        print(f"将合并 {len(pcd_files)} 个PCD文件")
    else:
        print(f"输入文件: {args.input}")

    print(f"位置文件: {args.cube_locations}")
    print(f"输出文件: {args.output_file}")
    print(f"初始过滤半径: {args.cube_radius}m")
    print(f"精确过滤半径: {args.fine_radius}m")
    print(f"高度阈值: {args.height_min}m ~ {args.height_max}m")
    print(f"投影分辨率: {args.projection_resolution}m/像素")
    print(f"体素化网格大小: {args.voxel_size}m {'(禁用)' if args.voxel_size <= 0 else ''}")
    print(f"保存投影图像: {'是' if args.save_projection_images else '否'}")
    if args.save_projection_images:
        print(f"投影图像输出目录: {args.projection_output_dir}")

    if not args.quiet:
        print("-" * 50)

    # 创建检测器
    detector = OptimizedCubeSizeDetector(
        cube_radius=args.cube_radius,
        fine_radius=args.fine_radius,
        height_threshold=(args.height_min, args.height_max),
        pixel_size=args.projection_resolution,
        projection_padding=args.projection_padding,
        median_filter_size=args.median_filter_size,
        size_bias=args.size_bias,
        verbose=args.verbose,
        save_projection_images=args.save_projection_images,
        projection_output_dir=args.projection_output_dir,
        voxel_size=args.voxel_size
    )

    # 加载数据
    if not detector.load_pcd_file(args.input):
        return

    if not detector.load_cube_locations(args.cube_locations):
        return

    # 处理方块
    start_time = time.time()
    results = detector.process_cubes_optimized()
    total_time = time.time() - start_time

    if results:
        # 创建输出目录
        os.makedirs(os.path.dirname(args.output_file), exist_ok=True)

        # 保存结果
        detector.save_results(results, args.output_file)

        # 打印性能统计
        if not args.quiet:
            detector.timer.print_summary()

        print(f"\n=== 最终结果 ===")
        print(f"总处理时间: {total_time:.3f}s")
        print(f"平均每个方块: {total_time/len(results):.3f}s")

        print(f"\n检测完成！共检测 {len(results)} 个方块:")
        for i, (x, y, z, width, height) in enumerate(results):
            print(f"方块{i+1}: 位置({x:.3f}, {y:.3f}, {z:.3f}), 尺寸({width:.3f}×{height:.3f})m")
    else:
        print("检测失败！")

    print(f"程序结束时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")


if __name__ == "__main__":
    main()