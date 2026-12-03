from setuptools import find_packages, setup
from glob import glob

package_name = 'agv_mujoco_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maintainer TBD',
    maintainer_email='maintainer@example.com',
    description='ROS 2 package skeleton for agv_mujoco_bridge.',
    license='TODO: license not yet specified',
    entry_points={'console_scripts': [
        'bridge_node = agv_mujoco_bridge.bridge_node:main',
    ]},
)
