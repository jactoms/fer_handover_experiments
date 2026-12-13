from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'fer_hand_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'scenarios'), glob('scenarios/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tom Jacob',
    maintainer_email='47330917+jactoms@users.noreply.github.com',
    description='Simulated human hand moved by scripted scenarios, published on ROS 2 as a '
                'tracker measurement.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hand_sim_node = fer_hand_sim.hand_sim_node:main',
            'hand_scenario_lint = fer_hand_sim.scenario.cli:lint_main',
            'hand_scenario_plot = fer_hand_sim.scenario.cli:plot_main',
        ],
    },
)
