import os
from glob import glob
from setuptools import setup

package_name = 'auv_vision'


def model_files():
    """Install everything inside models/ (any .pt file or *_ncnn_model folder).
    So when you add gate_v2 later, you do NOT need to edit this file."""
    out = []
    for root, _, files in os.walk('models'):
        files = [f for f in files if f != 'PUT_MODELS_HERE.txt']
        if files:
            out.append((os.path.join('share', package_name, root),
                        [os.path.join(root, f) for f in files]))
    return out


setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ] + model_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='devo',
    maintainer_email='devo@todo.todo',
    description='AUV vision: YOLO detector for gate, ball, drum and pole',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gate_detector = auv_vision.gate_detector:main',
        ],
    },
)
