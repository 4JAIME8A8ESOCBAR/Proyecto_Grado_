from glob import glob
import os

from setuptools import setup

package_name = 'oak_d_detect'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        # Indice de paquetes de ROS 2 (para que 'ros2 run' lo encuentre)
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch, configuracion y modelo
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='andres',
    maintainer_email='jaime.escobar.c@ucb.edu.bo',
    description='Deteccion de postura (standing/lying) y distancia sobre OAK-D',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'posture_detector = oak_d_detect.posture_detector:main',
        ],
    },
)
