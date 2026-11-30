from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'collector_robot_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vinicius Ferreira Matias',
    maintainer_email='vinicius@utfpr.edu.br',
    description='Controle fino de posicionamento e succao para o robo coletor diferencial.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'approach_controller = collector_robot_control.approach_controller_node:main',
            'mock_part_tf_publisher = collector_robot_control.mock_part_tf_publisher:main',
        ],
    },
)
