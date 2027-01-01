from setuptools import find_packages, setup

package_name = 'gc_arm_teleop'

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
    maintainer='skg57605',
    maintainer_email='todo@example.com',
    description='Keyboard and gamepad jogging and demo motions for the GC 6-DOF arm (MoveIt).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'keyboard_jog = gc_arm_teleop.keyboard_jog:main',
            'joy_jog = gc_arm_teleop.joy_jog:main',
            'wiggle = gc_arm_teleop.wiggle:main',
            'demo_motion = gc_arm_teleop.demo_motion:main',
            'move_to = gc_arm_teleop.move_to:main',
        ],
    },
)
