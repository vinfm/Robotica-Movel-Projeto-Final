import os
from setuptools import find_packages, setup

package_name = 'collector_robot_common'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vinicius Ferreira Matias',
    maintainer_email='vinicius@utfpr.edu.br',
    description=(
        'Utilitarios compartilhados de geometria basica e launch para os pacotes '
        'do robo diferencial coletor.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
)
