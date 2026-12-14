import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'omnirace_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'plans'), glob('plans/*.npz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Simone Tolomei',
    maintainer_email='tolomei.simone5@gmail.com',
    description='Bringup launch files for the Mulinex omnirace stack',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'demo_run_node = omnirace_bringup.demo_run_node:main',
            'max_speed_node = omnirace_bringup.max_speed_node:main',
            'plan_run_node = omnirace_bringup.plan_run_node:main',
            'go_to_start_node = omnirace_bringup.go_to_start_node:main',
        ],
    },
)
