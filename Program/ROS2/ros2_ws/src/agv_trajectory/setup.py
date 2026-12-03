from setuptools import find_packages, setup

package_name = 'agv_trajectory'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', ['agv_trajectory/web/index.html']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maintainer TBD',
    maintainer_email='maintainer@example.com',
    description='ROS 2 package skeleton for agv_trajectory.',
    license='TODO: license not yet specified',
    entry_points={'console_scripts': ['control_center = agv_trajectory.control_center:main']},
)
