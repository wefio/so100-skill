from setuptools import setup

setup(
    name='so100_moveit_config',
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/so100_moveit_config/config', [
            'config/so100.srdf',
            'config/ompl_planning.yaml',
            'config/kinematics.yaml',
            'config/joint_limits.yaml',
            'config/ros2_controllers.yaml',
            'config/moveit_controllers.yaml',
            'config/pilz_cartesian_limits.yaml',
        ]),
        ('share/so100_moveit_config/launch', [
            'launch/demo.launch.py',
            'launch/move_group.launch.py',
            'launch/so100.rviz',
            'launch/so100_moveit.rviz',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
)
