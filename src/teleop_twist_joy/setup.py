from glob import glob
import os

from setuptools import setup

package_name = 'teleop_twist_joy'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            [os.path.join('resource', package_name)],
        ),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    scripts=[
        'scripts/teleop_twist_joy.py',
        'scripts/pole_gate_navigation.py',
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sky',
    maintainer_email='sky@example.com',
    description='Simple joystick teleop node for cmd_vel.',
    license='Apache-2.0',
    tests_require=['pytest'],
)
