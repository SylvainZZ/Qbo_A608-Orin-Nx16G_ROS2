from setuptools import find_packages, setup

package_name = 'qbo_respeaker'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='qbo_ros2',
    maintainer_email='sylvain-zwolinski@orange.fr',
    description='ReSpeaker XVF3800 USB qualification for Qbo',
    license='BSD-3-Clause',
    entry_points={'console_scripts': [
        'respeaker_probe = qbo_respeaker.probe:main',
    ]},
)
