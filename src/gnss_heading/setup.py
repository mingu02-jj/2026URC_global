from setuptools import setup

package_name = 'gnss_heading'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Bridge u-blox RELPOSNED heading to sensor_msgs/Imu (yaw-only) for robot_localization.',
    license='MIT',
)
