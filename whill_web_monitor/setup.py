from setuptools import setup
from glob import glob
import os

package_name = 'whill_web_monitor'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='selab',
    maintainer_email='ed26002@nda.ac.jp',
    description='Read-only web dashboard for WHILL ROS 2 navigation',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'web_monitor = whill_web_monitor.monitor:main',
    ]},
)
