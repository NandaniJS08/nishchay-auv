from glob import glob

from setuptools import find_packages, setup

package_name = 'auv_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='devo',
    maintainer_email='devo@todo.todo',
    description='Keyboard teleop for the AUV',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'keyboard_teleop = auv_teleop.keyboard_teleop:main',
        ],
    },
)
