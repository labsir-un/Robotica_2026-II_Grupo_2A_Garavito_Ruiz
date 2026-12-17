from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'pincher_lab5'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Felipe Ruiz Reyes, Marbel Alexandra Garavito Cordero',
    maintainer_email='pendiente@ejemplo.invalid',
    description='Laboratorio 5: control articular, cinemática, teach and repeat y coreografía del PhantomX Pincher X100 No. 2.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lab5 = pincher_lab5.cli:main',
        ],
    },
)
