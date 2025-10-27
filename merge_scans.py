"""
PCD文件合并工具
读取data目录下所有scans开头的PCD文件，合并后输出为单个PCD文件
"""

import numpy as np
import open3d as o3d
import os
import glob
import argparse
from datetime import datetime


def find_scans_files(data_dir="data"):
    """
    查找data目录下所有scans开头的PCD文件

    Args:
        data_dir: 数据目录路径

    Returns:
        List[str]: 找到的PCD文件列表
    """
    # 查找所有scans开头的PCD文件
    pattern = os.path.join(data_dir, "scans*.pcd")
    pcd_files = glob.glob(pattern)

    # 同时查找大写扩展名
    pattern_upper = os.path.join(data_dir, "scans*.PCD")
    pcd_files.extend(glob.glob(pattern_upper))

    # 排序确保文件顺序一致
    pcd_files.sort()

    return pcd_files


def load_and_merge_pcd_files(pcd_files, verbose=False):
    """
    加载并合并多个PCD文件

    Args:
        pcd_files: PCD文件路径列表
        verbose: 是否显示详细信息

    Returns:
        o3d.geometry.PointCloud: 合并后的点云
    """
    if not pcd_files:
        print("未找到任何PCD文件")
        return None

    all_points = []
    successful_files = []
    failed_files = []
    total_points = 0

    print(f"开始处理 {len(pcd_files)} 个PCD文件...")

    for i, file_path in enumerate(pcd_files):
        try:
            if verbose:
                print(f"[{i+1}/{len(pcd_files)}] 正在读取: {os.path.basename(file_path)}")

            # 读取点云文件
            pcd = o3d.io.read_point_cloud(file_path)
            points = np.asarray(pcd.points)

            if len(points) > 0:
                all_points.append(points)
                successful_files.append(file_path)
                total_points += len(points)

                if verbose:
                    print(f"           成功读取 {len(points):,} 个点")
            else:
                failed_files.append(file_path)
                print(f"           警告: 文件为空")

        except Exception as e:
            failed_files.append(file_path)
            print(f"           错误: 读取失败 - {e}")

    if not all_points:
        print("错误: 所有文件读取都失败")
        return None

    # 合并所有点云
    print(f"\n合并 {len(successful_files)} 个成功读取的文件...")
    merged_points = np.vstack(all_points)

    # 创建合并后的点云对象
    merged_pcd = o3d.geometry.PointCloud()
    merged_pcd.points = o3d.utility.Vector3dVector(merged_points)

    # 显示统计信息
    print(f"\n=== 合并统计 ===")
    print(f"成功读取文件: {len(successful_files)}")
    print(f"读取失败文件: {len(failed_files)}")
    print(f"总点数: {total_points:,}")
    print(f"合并后点数: {len(merged_points):,}")

    if failed_files:
        print(f"\n失败的文件:")
        for file_path in failed_files:
            print(f"  - {os.path.basename(file_path)}")

    return merged_pcd


def save_merged_pcd(merged_pcd, output_path, verbose=False):
    """
    保存合并后的PCD文件

    Args:
        merged_pcd: 合并后的点云
        output_path: 输出文件路径
        verbose: 是否显示详细信息

    Returns:
        bool: 保存是否成功
    """
    try:
        # 创建输出目录
        output_dir = os.path.dirname(output_path)
        if output_dir and not os.path.exists(output_dir):
            os.makedirs(output_dir)
            print(f"创建输出目录: {output_dir}")

        # 保存文件
        success = o3d.io.write_point_cloud(output_path, merged_pcd)

        if success:
            file_size = os.path.getsize(output_path) / (1024 * 1024)  # MB
            print(f"\n✅ 成功保存合并后的PCD文件:")
            print(f"   文件路径: {output_path}")
            print(f"   点云大小: {len(merged_pcd.points):,} 个点")
            print(f"   文件大小: {file_size:.2f} MB")

            if verbose:
                # 显示点云边界信息
                points = np.asarray(merged_pcd.points)
                min_coords = np.min(points, axis=0)
                max_coords = np.max(points, axis=0)
                dimensions = max_coords - min_coords

                print(f"\n点云边界信息:")
                print(f"   X范围: {min_coords[0]:.3f} ~ {max_coords[0]:.3f} (宽度: {dimensions[0]:.3f}m)")
                print(f"   Y范围: {min_coords[1]:.3f} ~ {max_coords[1]:.3f} (深度: {dimensions[1]:.3f}m)")
                print(f"   Z范围: {min_coords[2]:.3f} ~ {max_coords[2]:.3f} (高度: {dimensions[2]:.3f}m)")

            return True
        else:
            print(f"❌ 保存失败: {output_path}")
            return False

    except Exception as e:
        print(f"❌ 保存文件时出错: {e}")
        return False


def main():
    parser = argparse.ArgumentParser(
        description='PCD文件合并工具 - 读取data目录下所有scans开头的PCD文件并合并',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
使用示例:
  python merge_scans.py                                    # 使用默认参数
  python merge_scans.py --input-dir ./data                # 指定输入目录
  python merge_scans.py --output merged_scans.pcd         # 指定输出文件名
  python merge_scans.py --verbose                         # 显示详细信息
  python merge_scans.py --prefix scan_data                # 自定义文件前缀
        """
    )

    # 输入参数
    parser.add_argument('--input-dir', '-i',
                       default='data',
                       help='输入目录路径 (默认: data)')

    parser.add_argument('--prefix', '-p',
                       default='scans',
                       help='文件名前缀 (默认: scans)')

    # 输出参数
    parser.add_argument('--output', '-o',
                       default='merged_scans.pcd',
                       help='输出PCD文件路径 (默认: merged_scans.pcd)')

    # 其他参数
    parser.add_argument('--verbose', '-v',
                       action='store_true',
                       help='显示详细的处理信息')

    parser.add_argument('--list-only', '-l',
                       action='store_true',
                       help='仅列出找到的文件，不进行合并')

    args = parser.parse_args()

    print("=== PCD文件合并工具 ===")
    print(f"开始时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    print(f"输入目录: {args.input_dir}")
    print(f"文件前缀: {args.prefix}")
    print(f"输出文件: {args.output}")

    # 查找PCD文件
    pcd_files = find_scans_files(args.input_dir)

    if not pcd_files:
        print(f"\n❌ 在目录 '{args.input_dir}' 中未找到前缀为 '{args.prefix}' 的PCD文件")
        return

    print(f"\n找到 {len(pcd_files)} 个PCD文件:")
    for i, file_path in enumerate(pcd_files):
        file_size = os.path.getsize(file_path) / (1024 * 1024)  # MB
        print(f"  {i+1:2d}. {os.path.basename(file_path)} ({file_size:.2f} MB)")

    if args.list_only:
        print(f"\n仅列出文件模式，不进行合并操作")
        return

    print(f"\n开始合并操作...")

    # 加载并合并文件
    merged_pcd = load_and_merge_pcd_files(pcd_files, verbose=args.verbose)

    if merged_pcd is None:
        print(f"\n❌ 合并失败")
        return

    # 保存合并后的文件
    success = save_merged_pcd(merged_pcd, args.output, verbose=args.verbose)

    if success:
        print(f"\n🎉 合并完成！")
        print(f"处理时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    else:
        print(f"\n❌ 保存失败")


if __name__ == "__main__":
    main()