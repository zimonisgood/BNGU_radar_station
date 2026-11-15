import os
from glob import glob

from setuptools import setup

package_name = 'tracking'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bngu',
    maintainer_email='bngu@todo.todo',
    description='雷达站聚类目标跟踪（卡尔曼 + 状态机）',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tracker_node = tracking.tracker_node:main',
            'track_viz_node = tracking.track_viz_node:main',
        ],
    },
)
