#!/usr/bin/env python3

from setuptools import setup

setup(
    name='cube_size_detector',
    version='1.0.0',
    packages=[],
    py_modules=[
        'cube_detector_optimized',
        'cube_detector_ros',
        'merge_scans',
        'visualize_results'
    ],
    install_requires=[
        'open3d',
        'numpy',
        'opencv-python',
        'scipy',
        'rospy',
        'std_msgs',
        'sensor_msgs',
        'geometry_msgs'
    ],
    author='Cube Detector Developer',
    author_email='developer@example.com',
    description='方块尺寸检测器 - 基于点云数据的方块检测和尺寸测量',
    license='MIT',
    url='https://github.com/example/cube_size_detector',
    classifiers=[
        'Programming Language :: Python :: 3',
        'License :: OSI Approved :: MIT License',
        'Operating System :: OS Independent',
    ],
    python_requires='>=3.8',
    entry_points={
        'console_scripts': [
            'cube_detector_node = cube_detector_ros:main',
            'cube_detector = cube_detector_optimized:main',
            'merge_scans = merge_scans:main',
            'visualize_results = visualize_results:main',
        ],
    },
)