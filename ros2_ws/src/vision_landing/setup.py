import os
from glob import glob

from setuptools import find_packages, setup

setup(
    name='vision_landing',
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/vision_landing']),
        ('share/vision_landing', ['package.xml']),
        (os.path.join('share', 'vision_landing', 'launch'), glob('launch/*.py')),
        (os.path.join('share', 'vision_landing', 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [
            'landing_node = vision_landing.landing_node:main',
            'marker_node = vision_landing.marker_node:main',
        ],
    },
)
