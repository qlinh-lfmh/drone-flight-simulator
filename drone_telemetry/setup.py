from setuptools import find_packages, setup

package_name = 'drone_telemetry'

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
    maintainer='qlinh',
    maintainer_email='lvqlinh132@gmail.com',
    description='ROS 2 node that logs PX4 telemetry to a CSV file',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'telemetry = drone_telemetry.telemetry_node:main',
        ],
    },
)
