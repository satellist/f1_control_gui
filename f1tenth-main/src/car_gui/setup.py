from setuptools import find_packages, setup

package_name = 'car_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chanky',
    maintainer_email='chanky@todo.todo',
    description='F1TENTH 實車整合 GUI',
    license='MIT',
    entry_points={
        'console_scripts': [
            'car_gui = car_gui.main:main',
        ],
    },
)
