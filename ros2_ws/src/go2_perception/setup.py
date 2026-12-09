from setuptools import setup
import os
from glob import glob

package_name = 'go2_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'models'),
         [p for p in glob('models/*.pt') if '_old' not in p]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tristan',
    maintainer_email='tristan@tristanjean.com',
    description='UDP JPEG + YOLO perception for Go2 on host PC',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'perception = go2_perception.perception_node:main',
            'pick_trigger = go2_perception.pick_trigger:main',
            'obstacles_udp = go2_perception.obstacles_udp:main',
            'cmd_vel_udp = go2_perception.cmd_vel_udp:main',
        ],
    },
)
