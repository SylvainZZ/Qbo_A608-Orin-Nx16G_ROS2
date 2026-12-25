from setuptools import find_packages, setup

package_name = 'qbo_respeaker'

setup(
    name=package_name,
    version='0.2.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', ['config/respeaker.yaml']),
        ('share/' + package_name + '/launch', ['launch/respeaker.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='qbo_ros2',
    maintainer_email='sylvain-zwolinski@orange.fr',
    description='ReSpeaker XVF3800 USB qualification for Qbo',
    license='BSD-3-Clause',
    entry_points={'console_scripts': [
        'respeaker_probe = qbo_respeaker.probe:main',
        'respeaker_node = qbo_respeaker.node:main',
    ]},
)
