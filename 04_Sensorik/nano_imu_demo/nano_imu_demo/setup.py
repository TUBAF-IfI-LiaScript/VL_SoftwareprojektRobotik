from glob import glob

from setuptools import find_packages, setup

package_name = 'nano_imu_demo'

setup(
    name=package_name,
    version='0.1.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sebastian Zug',
    maintainer_email='sebastian.zug@informatik.tu-freiberg.de',
    author='Sebastian Zug, Claude (Anthropic)',
    description='Live-Demo VL 04: Messkette vom IMU-Chip des Arduino Nano 33 BLE Sense Rev2 bis zur Drift.',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'treiber = nano_imu_demo.treiber:main',
            'drift = nano_imu_demo.drift:main',
            'board_simulator = nano_imu_demo.board_simulator:main',
        ],
    },
)
