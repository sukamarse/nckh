import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'agv_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='triet',
    maintainer_email='triet@todo.com',
    description='AGV Robot - Line following with PID and RFID navigation',
    license='MIT',
    entry_points={
        'console_scripts': [
            'motor_control = agv_robot.motor_control_node:main',
            'logic_core = agv_robot.logic_core_node:main',
            'rfid_node = agv_robot.rfid_node:main',
            'web_bridge = agv_robot.web_bridge_node:main',
        ],
    },
)
