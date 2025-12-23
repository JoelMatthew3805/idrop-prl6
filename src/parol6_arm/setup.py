from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'parol6_arm'


def data_files_if_exists(target, pattern):
    files = glob(pattern)
    return [(target, files)] if files else []


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[

        # Required by ROS 2 indexing
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        # Include package.xml
        ('share/' + package_name, ['package.xml']),

        # Install launch files (if exist)
        *data_files_if_exists(
            os.path.join('share', package_name, 'launch'),
            'launch/*'
        ),

        # Install config files (if exist)
        *data_files_if_exists(
            os.path.join('share', package_name, 'config'),
            'config/*'
        ),

        # Install URDF files (ABSOLUTELY REQUIRED!)
        *data_files_if_exists(
            os.path.join('share', package_name, 'urdf'),
            'urdf/*'
        ),

        # Install meshes (STL, DAE)
        *data_files_if_exists(
            os.path.join('share', package_name, 'meshes'),
            'meshes/*'
        ),

        # Install tests (optional)
        *data_files_if_exists(
            os.path.join('share', package_name, 'test'),
            'test/*'
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='joler',
    maintainer_email='joler@todo.todo',
    description='Parol6 robotic arm URDF + meshes package',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
