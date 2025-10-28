from setuptools import find_packages, setup
import os 
from glob import glob

package_name = 'turtle_closed_loop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='sit@edu.sg',
    description='Package description',
    license='License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'spawn_turtleB = turtle_closed_loop.spawn_turtleB:main',
            'turtleA_to_turtleB = turtle_closed_loop.turtleA_to_turtleB:main',
            'turtleA_enclose_turtleB = turtle_closed_loop.turtleA_enclose_turtleB:main',
            'turtleA_catch_turtleB = turtle_closed_loop.turtleA_catch_turtleB:main',
        ],
    },
)
