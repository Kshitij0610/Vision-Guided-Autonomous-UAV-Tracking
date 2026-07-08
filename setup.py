from setuptools import setup
import os
from glob import glob

package_name = 'target_tracking_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include launch files
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        # Include worlds
        (os.path.join('share', package_name, 'worlds'), glob(os.path.join('worlds', '*.world'))),
        # Include models (note: Gazebo expects models in GAZEBO_MODEL_PATH)
        # But we can also install them here if needed
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kshitij',
    maintainer_email='user@todo.todo',
    description='Vision-based autonomous drone tracking simulation infrastructure.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gazebo_pose_sync = target_tracking_sim.gazebo_pose_sync:main',
            'test_gimbal = target_tracking_sim.test_gimbal:main',
            'tracker_pipeline = target_tracking_sim.tracker_pipeline:main',
            'person_mover = target_tracking_sim.person_mover:main',
            'dataset_generator = target_tracking_sim.dataset_generator:main',
            'dataset_generator_forward = target_tracking_sim.dataset_generator_forward:main',
        ],
    },
)
