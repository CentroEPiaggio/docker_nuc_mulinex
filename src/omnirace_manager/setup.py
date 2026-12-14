import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'omnirace_manager'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/dashboard', ['dashboard/index.html', 'dashboard/view3d.js']),
        ('share/' + package_name + '/dashboard/vendor', [f for f in glob('dashboard/vendor/*') if os.path.isfile(f)]),
        ('share/' + package_name + '/dashboard/vendor/fonts', glob('dashboard/vendor/fonts/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tolomeig15',
    maintainer_email='tolomeig15@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'omnirace_telemetry = omnirace_manager.omnirace_telemetry:main',
            'check_bag = omnirace_manager.check_bag:main',
        ],
    },
)
