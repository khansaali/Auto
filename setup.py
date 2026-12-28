from setuptools import setup
from glob import glob
import os

package_name = 'shared_autonomy_hand'
setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'models'), glob('models/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project Maintainer',
    maintainer_email='maintainer@example.com',
    description='Headless MuJoCo ROS 2 shared autonomy gripper simulation',
    license='MIT',
    entry_points={'console_scripts': ['hand_sim_node = shared_autonomy_hand.hand_sim_node:main']},
)
