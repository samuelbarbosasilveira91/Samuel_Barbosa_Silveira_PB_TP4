import os
from glob import glob
from setuptools import setup

package_name = 'firefighter_nav'

setup(
    name=package_name,
    version='4.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Samuel Barbosa Silveira',
    maintainer_email='samuel.barbosa.silveira91@gmail.com',
    description='Navegacao autonoma (Nav2), behavior tree e analise de ros2 bag do Robo Bombeiro',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'patrulha_bt = firefighter_nav.patrulha_bt:main',
        'analisar_bag = firefighter_nav.analisar_bag:main',
    ]},
)
