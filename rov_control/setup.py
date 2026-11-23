from setuptools import find_packages, setup

package_name = 'rov_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='khanh',
    maintainer_email='25khanh.nd@vinuni.edu.vn',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'thruster_mixer = rov_control.thruster_mixer:main',
            'mavros_bridge = rov_control.mavros_bridge:main',
            'mission_basic = rov_control.mission_basic:main',
            'mission_gate = rov_control.mission_gate:main',
            'calibrate_speed = rov_control.calibrate_speed:main',
        ],
    },
)
