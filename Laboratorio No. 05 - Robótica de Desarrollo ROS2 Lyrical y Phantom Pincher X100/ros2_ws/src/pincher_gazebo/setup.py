from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'pincher_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='David Felipe Ruiz Reyes, Marbel Alexandra Garavito Cordero',
    maintainer_email='pendiente@ejemplo.invalid',
    description='Gazebo del PhantomX Pincher X100 con la interfaz del robot real.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gz_command_bridge = pincher_gazebo.gz_command_bridge:main',
            'escena_gz = pincher_gazebo.escena_gz:main',
        ],
    },
)
