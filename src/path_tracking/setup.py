import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'path_tracking'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools', 'scipy', 'numpy', 'pytest'],
    zip_safe=True,
    maintainer='poison',
    maintainer_email='abhay25kumr@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'trajectory_node = path_tracking.trajectory_node:main',
            'controller_node = path_tracking.controller_node:main',
            'simulator_node = path_tracking.simulator_node:main',
            'visualization_node = path_tracking.visualization_node:main'
        ],
    },
)
