# 中文说明：tomato_bot_nav2_baseline 安装入口。
# 安装 launch/config 与 teb_local_client 控制台脚本。

from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'tomato_bot_nav2_baseline'


def _data_files():
    files = [
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['README.md']),
    ]
    for sub in ('launch', 'config', 'maps', 'scripts'):
        pattern = os.path.join(sub, '*')
        matched = [p for p in glob(pattern) if os.path.isfile(p)]
        if matched:
            files.append((os.path.join('share', package_name, sub), matched))
    return files


setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ylubt2204',
    maintainer_email='1154694565@qq.com',
    description='Map-free TEB local planner baseline for TomatoBot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'teb_local_client = tomato_bot_nav2_baseline.teb_local_client:main',
            'odom_to_tf = tomato_bot_nav2_baseline.odom_to_tf:main',
            'points_height_filter = tomato_bot_nav2_baseline.points_height_filter:main',
        ],
    },
)
