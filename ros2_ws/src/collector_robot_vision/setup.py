from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'collector_robot_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            [os.path.join('resource', package_name)],
        ),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vinicius Ferreira Matias',
    maintainer_email='vinicius@utfpr.edu.br',
    description=(
        'Modulo de percepcao visual (OpenCV + cv_bridge + TF2) para deteccao de '
        'pecas e estimativa de pose 3D relativa para o robo coletor autonomo.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vision_node = collector_robot_vision.vision_node:main',
        ],
    },
)
