from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'linekart'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'urdf'),   glob(os.path.join('urdf', '*.xacro'))),
        (os.path.join('share', package_name, 'urdf', 'sensors'), glob(os.path.join('urdf', 'sensors', '*.xacro'))),
        (os.path.join('share', package_name, 'configs'), glob(os.path.join('configs', '*'))),
        (os.path.join('share', package_name, 'worlds'), glob(os.path.join('worlds', '*'))),
        (os.path.join('share', package_name, 'maps'), glob(os.path.join('maps', '*'))),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Hitesh',
    maintainer_email='hitesh164722@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'state_publisher=linekart.demo.state_publisher:main',
            'dashboard_world=linekart.dashboard_world:main',
            'line_follower=linekart.control.line_follower:main',
            'distance_mapper=linekart.control.distance_mapper:main',
        ],
    },
)


# ros2 launch linekart demo.launch.py
