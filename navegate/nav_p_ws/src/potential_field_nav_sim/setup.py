from setuptools import find_packages, setup

package_name = 'potential_field_nav_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/potential_field_nav_sim.launch.py']),
        ('share/' + package_name + '/worlds', ['worlds/potential_field_world.sdf']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='andres',
    maintainer_email='jaime.escobar.c@ucb.edu.bo',
    description='Potential field navigation for Gazebo simulation',
    license='TODO',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'potential_field_nav_sim = potential_field_nav_sim.main:main',
        ],
    },
)
