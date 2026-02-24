from setuptools import find_packages, setup
from glob import glob

package_name = 'arbiter'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/rviz',   glob('rviz/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='username',
    maintainer_email='username@arbiter.local',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'encoder = arbiter.encoder:main',
            'driver = arbiter.driver:main',
            'wheelcontrol = arbiter.wheelcontrol:main',
            'gyro = arbiter.gyro:main',
            'odometry = arbiter.odometry:main',
            'wheelcontrolplus = arbiter.wheelcontrolplus:main',
            'autodrive = arbiter.autodrive:main',
            'localize = arbiter.localize:main',
            'planner = arbiter.planner:main',
        ],
    },
)
