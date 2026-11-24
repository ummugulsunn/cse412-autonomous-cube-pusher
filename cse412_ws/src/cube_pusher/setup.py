from glob import glob
from setuptools import setup

package_name = 'cube_pusher'


def files(pattern):
    return [f for f in glob(pattern)]


setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', files('launch/*.launch.py')),
        ('share/' + package_name + '/config', files('config/*')),
        ('share/' + package_name + '/urdf', files('urdf/*')),
        ('share/' + package_name + '/worlds', files('worlds/*')),
        ('share/' + package_name + '/maps', files('maps/*')),
        ('share/' + package_name + '/rviz', files('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ümmügülsün Türkmen',
    maintainer_email='ummugulsun.turkmen@istun.edu.tr',
    description='CSE412 Autonomous Object-Pushing Challenge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'color_detector = cube_pusher.color_detector:main',
            'mission = cube_pusher.mission:main',
            'map_explorer = cube_pusher.map_explorer:main',
            'fix_map_origin = cube_pusher.fix_map_origin:main',
            'delivery_judge = cube_pusher.delivery_judge:main',
        ],
    },
)
