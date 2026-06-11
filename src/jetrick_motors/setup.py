from setuptools import find_packages, setup

package_name = 'jetrick_motors'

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
    maintainer='arjuna',
    maintainer_email='arjuna@todo.todo',
    description='Motor driver and odometry publisher for Arjuna M1 AMR',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motor_node = jetrick_motors.motor_node:main',
            'odometry_node = jetrick_motors.odometry_node:main',
        ],
    },
)
