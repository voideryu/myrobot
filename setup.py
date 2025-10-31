from setuptools import setup
import os
from glob import glob

package_name = 'g1'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [os.path.join('resource', package_name)]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        # Install all SDF world files from the local worlds directory. This allows
        # Gazebo worlds such as ground_world.sdf to be resolved via
        # get_package_share_directory(). Ensure that the 'worlds' directory exists
        # and contains your SDF files before building.
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User Name',
    maintainer_email='user@example.com',
    description='Python package for the G1 robot controllers and simulation launch files',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'balance_controller = g1.balance_controller:main',
        ],
    },
)
