from setuptools import find_packages, setup

package_name = 'car_calibration'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@todo.todo',
    description='F1TENTH sensor calibration tools',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'imu_check = car_calibration.imu_check:main',
            'imu_bias_corrector = car_calibration.imu_bias_corrector:main',
            'erpm_calib = car_calibration.erpm_calib:main',
            'scan_wall_check = car_calibration.scan_wall_check:main',
        ],
    },
)
