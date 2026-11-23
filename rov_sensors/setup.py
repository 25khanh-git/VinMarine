import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rov_sensors'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='khanh',
    maintainer_email='25khanh.nd@vinuni.edu.vn',
    description='Cameras and YOLO vision for the VinMarine ROV',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_node = rov_sensors.camera_node:main',
            'yolo_detector = rov_sensors.yolo_detector:main',
            'gate_detector = rov_sensors.gate_detector:main',
            'bucket_detector = rov_sensors.bucket_detector:main',
            'pole_detector = rov_sensors.pole_detector:main',
            'fake_gate_camera = rov_sensors.fake_gate_camera:main',
        ],
    },
)
