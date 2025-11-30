from setuptools import setup
import os
from glob import glob

package_name = 'pose2grasp_core'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.npy')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Marijan Miletic',
    maintainer_email='marijan.miletic@example.com',
    description='Core logic for Pose2Grasp (ROS 2)',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_detector = pose2grasp_core.pose_detector:main',
            'object_detector = pose2grasp_core.object_detector:main',
            'grasp_executor = pose2grasp_core.grasp_executor:main',
        ],
    },
)
