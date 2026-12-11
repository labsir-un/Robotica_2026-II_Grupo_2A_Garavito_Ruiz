from setuptools import find_packages, setup

package_name = 'my_turtle_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='alexandra',
    maintainer_email='mgaravito@unal.edu.co',
    description='Lab 04 Robotica UNAL: control de turtlesim con teclado, figuras, letras y lider-seguidor',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'move_turtle = my_turtle_controller.move_turtle:main',
            'turtle_follower = my_turtle_controller.turtle_follower:main',
        ],
    },
)
