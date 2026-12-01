import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'code_example'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tobia',
    maintainer_email='tobia@example.com',
    description='Counter publisher and subscriber example',
    license='MIT',
    entry_points={
        'console_scripts': [
            'my_publisher = code_example.feed_class:main',
            'my_subscriber = code_example.my_subscriber:main',
            'lock_node = code_example.lock_node:main',
            'detector_node = code_example.detector_node:main'
        ],
    },
)
