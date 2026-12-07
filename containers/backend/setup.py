import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'code_example'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['*.yaml']},   # botsort_p3.yaml next to detector_node
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'static'), glob('static/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tobia',
    maintainer_email='tobia@example.com',
    description='Counter publisher and subscriber example',
    license='MIT',
    entry_points={
        'console_scripts': [
            'feed_node = code_example.feed_node:main',
            'lock_node = code_example.lock_node:main',
            'detector_node = code_example.detector_node:main',
            'position_node = code_example.position_node:main',
            'controller_node = code_example.controller_node:main',
            'gui_node = code_example.gui_node:main',
            'recorder_node = code_example.recorder_node:main',
            'sweep_node = code_example.sweep_node:main',
        ],
    },
)
