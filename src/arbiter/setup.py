import os
from glob import glob

from setuptools import setup

package_name = 'arbiter'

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
    description='LiDAR/相机/融合目标仲裁器',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'target_arbiter_node = arbiter.target_arbiter_node:main',
        ],
    },
)
