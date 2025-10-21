"""
方块尺寸检测器
基于点云数据检测方块的位置和尺寸
"""

import numpy as np
import open3d as o3d
import cv2
import argparse
import os
from typing import List, Tuple, Optional
from scipy import ndimage


class CubeSizeDetector:
    def __init__(self, cube_radius=2.0, fine_radius=1.0, height_threshold=(-0.5, 2.0)):
        """
        初始化方块检测器

        Args:
            cube_radius: 初始点云过滤半径（米）
            fine_radius: 精确检测时点云过滤半径（米）
            height_threshold: 点云高度阈值范围（米）
        """
        self.cube_radius = cube_radius
        self.fine_radius = fine_radius
        self.height_threshold = height_threshold
        self.pcd = None
        self.cube_points = []
        self.precise_cube_centers = []

    def load_pcd_file(self, pcd_path: str) -> bool:
        """
        读取PCD文件

        Args:
            pcd_path: PCD文件路径

        Returns:
            bool: 读取是否成功
        """
        try:
            self.pcd = o3d.io.read_point_cloud(pcd_path)
            print(f"成功读取PCD文件: {pcd_path}")
            print(f"点云包含 {len(self.pcd.points)} 个点")
            return True
        except Exception as e:
            print(f"读取PCD文件失败: {e}")
            return False

    def load_cube_locations(self, location_file: str) -> bool:
        """
        读取方块位置文件

        Args:
            location_file: 位置文件路径

        Returns:
            bool: 读取是否成功
        """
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
            return True
        except Exception as e:
            print(f"读取位置文件失败: {e}")
            return False

    def filter_points_near_cubes(self, pcd: o3d.geometry.PointCloud, cube_centers: np.ndarray, radius: float) -> List[o3d.geometry.PointCloud]:
        """
        过滤出方块中心周围的点云数据

        Args:
            pcd: 原始点云
            cube_centers: 方块中心坐标
            radius: 过滤半径

        Returns:
            List[o3d.geometry.PointCloud]: 每个方块的点云块
        """
        points = np.asarray(pcd.points)
        cube_blocks = []

        for center in cube_centers:
            # 计算距离
            distances = np.linalg.norm(points - center, axis=1)
            # 筛选半径内的点
            mask = distances <= radius
            filtered_points = points[mask]

            # 创建新的点云对象
            cube_pcd = o3d.geometry.PointCloud()
            cube_pcd.points = o3d.utility.Vector3dVector(filtered_points)
            cube_blocks.append(cube_pcd)

            print(f"方块位置 {center} 周围 {radius}m 内找到 {len(filtered_points)} 个点")

        return cube_blocks

    def project_to_2d_image(self, pcd: o3d.geometry.PointCloud, pixel_size: float = 0.01) -> np.ndarray:
        """
        将点云投影到XY平面生成2D图像

        Args:
            pcd: 输入点云
            pixel_size: 像素大小（米）

        Returns:
            np.ndarray: 2D投影图像
        """
        points = np.asarray(pcd.points)

        # 过滤高度阈值
        mask = (points[:, 2] >= self.height_threshold[0]) & (points[:, 2] <= self.height_threshold[1])
        filtered_points = points[mask]

        if len(filtered_points) == 0:
            return np.zeros((100, 100), dtype=np.uint8)

        # 计算图像尺寸
        x_min, x_max = filtered_points[:, 0].min(), filtered_points[:, 0].max()
        y_min, y_max = filtered_points[:, 1].min(), filtered_points[:, 1].max()

        # 添加边距
        margin = 0.5
        x_min -= margin
        x_max += margin
        y_min -= margin
        y_max += margin

        width = int((x_max - x_min) / pixel_size)
        height = int((y_max - y_min) / pixel_size)

        # 创建空白图像
        image = np.zeros((height, width), dtype=np.uint8)

        # 投影点云到图像
        for point in filtered_points:
            x_idx = int((point[0] - x_min) / pixel_size)
            y_idx = int((point[1] - y_min) / pixel_size)

            if 0 <= x_idx < width and 0 <= y_idx < height:
                image[y_idx, x_idx] = 255

        return image

    def detect_center_point(self, image: np.ndarray) -> Optional[Tuple[float, float]]:
        """
        使用图像处理算法检测中心点

        Args:
            image: 输入2D图像

        Returns:
            Optional[Tuple[float, float]]: 检测到的中心点坐标 (y, x)
        """
        # 中值滤波去噪
        denoised = cv2.medianBlur(image, 5)

        # 寻找轮廓
        contours, _ = cv2.findContours(denoised, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            return None

        # 图像中心
        img_center_y, img_center_x = image.shape[0] // 2, image.shape[1] // 2
        img_center = np.array([img_center_x, img_center_y])

        best_rect = None
        min_distance = float('inf')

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
            if area < 500 or aspect_ratio > 5:
                continue

            # 计算到图像中心的距离
            rect_center = np.array([x, y])
            distance = np.linalg.norm(rect_center - img_center)

            # 选择距离最近的矩形
            if distance < min_distance:
                min_distance = distance
                best_rect = rect

        if best_rect:
            center = best_rect[0]
            return (center[1], center[0])  # 返回 (y, x)

        return None

    def detect_cube_size(self, image: np.ndarray) -> Optional[Tuple[float, float]]:
        """
        检测方块尺寸

        Args:
            image: 输入2D图像

        Returns:
            Optional[Tuple[float, float]]: 检测到的尺寸 (高度, 宽度)
        """
        # 中值滤波去噪
        denoised = cv2.medianBlur(image, 5)

        # 寻找轮廓
        contours, _ = cv2.findContours(denoised, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            return None

        # 图像中心
        img_center_y, img_center_x = image.shape[0] // 2, image.shape[1] // 2
        img_center = np.array([img_center_x, img_center_y])

        best_rect = None
        min_distance = float('inf')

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
            if area < 500 or aspect_ratio > 5:
                continue

            # 计算到图像中心的距离
            rect_center = np.array([x, y])
            distance = np.linalg.norm(rect_center - img_center)

            # 选择距离最近的矩形
            if distance < min_distance:
                min_distance = distance
                best_rect = rect

        if best_rect:
            (_, _), (w, h), _ = best_rect
            # 减去偏置值
            bias = 2.0  # 可调整的偏置值
            return (h - bias, w - bias)

        return None

    def convert_image_coords_to_world(self, image_coords: Tuple[float, float], image_shape: Tuple[int, int],
                                     x_range: Tuple[float, float], y_range: Tuple[float, float],
                                     pixel_size: float) -> Tuple[float, float]:
        """
        将图像坐标转换回世界坐标

        Args:
            image_coords: 图像坐标 (y, x)
            image_shape: 图像尺寸 (height, width)
            x_range: X坐标范围 (min, max)
            y_range: Y坐标范围 (min, max)
            pixel_size: 像素大小

        Returns:
            Tuple[float, float]: 世界坐标 (x, y)
        """
        y_img, x_img = image_coords
        height, width = image_shape

        # 转换为世界坐标
        x_world = x_range[0] + (x_img / width) * (x_range[1] - x_range[0])
        y_world = y_range[0] + (y_img / height) * (y_range[1] - y_range[0])

        return (x_world, y_world)

    def process_cubes(self) -> List[Tuple[float, float, float, float, float]]:
        """
        处理所有方块，检测精确位置和尺寸

        Returns:
            List[Tuple]: 每个方块的结果 (x, y, z, width, height)
        """
        if self.pcd is None or len(self.cube_points) == 0:
            print("错误：请先加载PCD文件和方块位置")
            return []

        results = []

        # 步骤3-6：检测精确中心点
        print("开始检测精确中心点...")
        cube_blocks = self.filter_points_near_cubes(self.pcd, self.cube_points, self.cube_radius)

        precise_centers = []
        for i, (block, original_center) in enumerate(zip(cube_blocks, self.cube_points)):
            print(f"处理方块 {i+1}/{len(cube_blocks)}")

            # 投影到2D图像
            image = self.project_to_2d_image(block)

            # 检测中心点
            center_2d = self.detect_center_point(image)

            if center_2d is not None:
                # 转换回世界坐标
                points = np.asarray(block.points)
                x_min, x_max = points[:, 0].min(), points[:, 0].max()
                y_min, y_max = points[:, 1].min(), points[:, 1].max()

                world_x, world_y = self.convert_image_coords_to_world(
                    center_2d, image.shape, (x_min, x_max), (y_min, y_max), 0.01
                )

                # 使用原始Z坐标
                world_z = original_center[2]
                precise_centers.append([world_x, world_y, world_z])

                print(f"方块 {i+1} 精确中心: ({world_x:.3f}, {world_y:.3f}, {world_z:.3f})")
            else:
                print(f"方块 {i+1} 中心点检测失败，使用原始位置")
                precise_centers.append(original_center)

        self.precise_cube_centers = np.array(precise_centers)

        # 步骤7-9：检测尺寸
        print("开始检测方块尺寸...")
        fine_blocks = self.filter_points_near_cubes(self.pcd, self.precise_cube_centers, self.fine_radius)

        for i, (block, center) in enumerate(zip(fine_blocks, self.precise_cube_centers)):
            print(f"检测方块 {i+1}/{len(fine_blocks)} 尺寸")

            # 投影到2D图像
            image = self.project_to_2d_image(block)

            # 检测尺寸
            size_2d = self.detect_cube_size(image)

            if size_2d is not None:
                height_pixels, width_pixels = size_2d
                # 转换为实际尺寸（假设像素大小为0.01米）
                actual_height = height_pixels * 0.01
                actual_width = width_pixels * 0.01

                # 确保尺寸为正数
                actual_height = max(actual_height, 0.1)
                actual_width = max(actual_width, 0.1)

                results.append((center[0], center[1], center[2], actual_width, actual_height))
                print(f"方块 {i+1} 尺寸: 宽度={actual_width:.3f}m, 高度={actual_height:.3f}m")
            else:
                print(f"方块 {i+1} 尺寸检测失败")
                results.append((center[0], center[1], center[2], 0.0, 0.0))

        return results

    def save_results(self, results: List[Tuple], output_file: str):
        """
        保存检测结果

        Args:
            results: 检测结果
            output_file: 输出文件路径
        """
        try:
            with open(output_file, 'w', encoding='utf-8') as f:
                f.write("方块位置和尺寸检测结果\n")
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
    parser = argparse.ArgumentParser(description='方块尺寸检测器')
    parser.add_argument('--pcd_file', type=str, default='data/scans.pcd', help='PCD文件路径')
    parser.add_argument('--location_file', type=str, default='data/cube_location.txt', help='方块位置文件路径')
    parser.add_argument('--output_file', type=str, default='results/cube_detection_results.txt', help='输出文件路径')
    parser.add_argument('--cube_radius', type=float, default=2.0, help='初始点云过滤半径')
    parser.add_argument('--fine_radius', type=float, default=1.0, help='精确检测时点云过滤半径')
    parser.add_argument('--height_min', type=float, default=-0.5, help='点云高度最小阈值')
    parser.add_argument('--height_max', type=float, default=2.0, help='点云高度最大阈值')

    args = parser.parse_args()

    # 创建检测器
    detector = CubeSizeDetector(
        cube_radius=args.cube_radius,
        fine_radius=args.fine_radius,
        height_threshold=(args.height_min, args.height_max)
    )

    # 加载数据
    if not detector.load_pcd_file(args.pcd_file):
        return

    if not detector.load_cube_locations(args.location_file):
        return

    # 处理方块
    results = detector.process_cubes()

    if results:
        # 创建输出目录
        os.makedirs(os.path.dirname(args.output_file), exist_ok=True)

        # 保存结果
        detector.save_results(results, args.output_file)

        print("\n检测完成！")
        for i, (x, y, z, width, height) in enumerate(results):
            print(f"方块{i+1}: 位置({x:.3f}, {y:.3f}, {z:.3f}), 尺寸({width:.3f}×{height:.3f})m")
    else:
        print("检测失败！")


if __name__ == "__main__":
    main()