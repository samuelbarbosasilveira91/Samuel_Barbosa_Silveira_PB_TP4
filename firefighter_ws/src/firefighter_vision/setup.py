from setuptools import setup

package_name = 'firefighter_vision'

setup(
    name=package_name,
    version='3.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Samuel Barbosa Silveira',
    maintainer_email='samuel.barbosa.silveira91@gmail.com',
    description='Rastreamento YOLO com filtro (TP2) e segmentacao semantica YOLOv8-seg (TP3)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'yolo_tracker = firefighter_vision.yolo_tracker_node:main',
            'segmentacao_semantica = firefighter_vision.segmentacao_node:main',
        ],
    },
)
