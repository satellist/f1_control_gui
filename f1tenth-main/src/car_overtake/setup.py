from glob import glob

from setuptools import find_packages, setup

package_name = 'car_overtake'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='satellist',
    maintainer_email='satellist@users.noreply.github.com',
    description='超車整合：car_v2v + overtaking_ros2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'overtake_inputs = car_overtake.inputs_node:main',
            'overtake_supervisor = car_overtake.supervisor_node:main',
            'build_overtake_map = car_overtake.build_map_assets:main',
            'overtake_relative_state = car_overtake.relative_state_node:main',
            'overtake_path_generation = car_overtake.path_generation_node:main',
            'overtake_decision = car_overtake.decision_node:main',
        ],
    },
)
