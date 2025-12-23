from setuptools import find_packages, setup
from glob import glob

package_name = 'parol6_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='joler',
    maintainer_email='joler@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hardware_interface = parol6_hardware.hardware_interface:main',
            'circular_motion_controller = parol6_hardware.circular_motion_controller:main',
            'test_hardware_interface = parol6_hardware.test_hardware_interface:main',
            'vision_to_arm = parol6_hardware.vision_to_arm:main',
        ],
    },
)
