import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'huraken_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tristan Immanuel Munthe',
    maintainer_email='tristan25-el@users.noreply.github.com',
    description='Simulasi Robot Line Follower Huraken dengan Sensor IR di ROS 2 Humble dan Gazebo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pid_controller = huraken_sim.pid_line_follower:main',
        ],
    },
)
