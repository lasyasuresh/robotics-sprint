import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_nodes'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share',package_name,'launch'),glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lasya',
    maintainer_email='lasya@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
              'publisher_node = robot_nodes.publisher_node:main',
              'subscriber_node = robot_nodes.subscriber_node:main',
              'service_server = robot_nodes.service_server:main',
              'service_client = robot_nodes.service_client:main',
              'fake_scan = robot_nodes.fake_scan:main',  
              'pid_velocity_controller = robot_nodes.pid_velocity_controller:main', 
     ],
    },
)
