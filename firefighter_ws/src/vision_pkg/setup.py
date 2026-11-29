from setuptools import find_packages, setup

package_name = 'vision_pkg'

setup(
    name=package_name,
    version='3.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='samuel',
    maintainer_email='samuel.barbosa.silveira91@gmail.com',
    description='Camera publisher e vision subscriber do TP1',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_publisher = vision_pkg.camera_publisher:main', 
            'vision_subscriber = vision_pkg.vision_subscriber:main',
        ],
    },
)
