from setuptools import find_packages, setup

package_name = 'depth_cam_drive'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='gvrose8192@gmail.com',
    description='Depth camera drive with point cloud obstacle avoidance',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_cam_drive_node = depth_cam_drive.depth_cam_drive_node:main',
            'reset_service_depth_cam = depth_cam_drive.reset_service_node:main',
        ],
    },
)
