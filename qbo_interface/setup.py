from setuptools import find_packages, setup

package_name = 'qbo_interface'

setup(
    name=package_name,
    version='0.1.1',
    packages=find_packages(exclude=['test'], include=['qbo_interface', 'qbo_interface.*']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zwolinski',
    maintainer_email='sylvain-zwolinski@orange.fr',
    description='Reserved package for Qbo independent human-machine interface.',
    license='BSD-3-Clause',
)
