from setuptools import find_packages, setup

package_name = 'parol6_ik'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/ik_rviz.launch.py', 'launch/circular_motion.launch.py']),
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
            'ik_node = parol6_ik.ik_node:main',
            'joint_trajectory_to_joint_state = parol6_ik.joint_trajectory_to_joint_state:main',
            'joint_trajectory_to_joint_command = parol6_ik.joint_trajectory_to_joint_command:main',
            'circular_motion_planner = parol6_ik.circular_motion_planner:main',
            'circular_motion_executor = parol6_ik.circular_motion_executor:main',
            'arm_homing_publisher = parol6_ik.arm_homing_publisher:main',
        ],
    },
)
