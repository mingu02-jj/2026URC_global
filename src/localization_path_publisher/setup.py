from setuptools import setup

package_name = 'localization_path_publisher'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/odom_paths.launch.py']),
        ('share/' + package_name + '/config', ['config/odom_paths.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Publish nav_msgs/Path from multiple nav_msgs/Odometry topics for localization visualization.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'odom_to_path_node = localization_path_publisher.odom_to_path_node:main',
        ],
    },
)
