import os
from glob import glob
from setuptools import setup

package_name = 'firefighter_bringup'

setup(
    name=package_name,
    version='3.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Samuel Barbosa Silveira',
    maintainer_email='samuel.barbosa.silveira91@gmail.com',
    description='Bringup do Robo Bombeiro: launch, mundo Gazebo, URDF, RViz, SLAM e parametros',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
