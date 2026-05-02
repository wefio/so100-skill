from setuptools import setup

setup(
    name='so100',
    version='0.1.0',
    packages=['scripts'],
    package_dir={'': '.'},
    data_files=[
        ('share/so100', ['package.xml']),
        ('share/so100', ['so100.urdf']),
        ('share/so100/meshes', [
            'meshes/Base.stl',
            'meshes/Base_Motor.stl',
            'meshes/Fixed_Jaw.stl',
            'meshes/Fixed_Jaw_Motor.stl',
            'meshes/Lower_Arm.stl',
            'meshes/Lower_Arm_Motor.stl',
            'meshes/Moving_Jaw.stl',
            'meshes/Rotation_Pitch.stl',
            'meshes/Rotation_Pitch_Motor.stl',
            'meshes/Upper_Arm.stl',
            'meshes/Upper_Arm_Motor.stl',
            'meshes/Wrist_Pitch_Roll.stl',
            'meshes/Wrist_Pitch_Roll_Motor.stl',
        ]),
    ],
    entry_points={
        'console_scripts': [
            'so100_joint_state_publisher = scripts.so100_joint_state_publisher:main',
            'so100_set_state = scripts.so100_set_state:main',
            'so100_move_gripper = scripts.move_gripper:main',
        ],
    },
    install_requires=['setuptools'],
    zip_safe=True,
)
