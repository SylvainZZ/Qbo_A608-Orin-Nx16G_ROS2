from glob import glob
from setuptools import find_packages, setup

package_name = 'qbo_interface'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test'], include=['qbo_interface', 'qbo_interface.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'AUDIT.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/static', glob('static/*.html') +
         glob('static/*.js') + glob('static/*.css')),
        ('share/' + package_name + '/static/img', glob('static/img/*.png')),
    ],
    install_requires=['setuptools', 'aiohttp'],
    zip_safe=False,
    maintainer='zwolinski',
    maintainer_email='sylvain-zwolinski@orange.fr',
    description='Independent Qbo web interface and technical supervision.',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'qbo_interface_web = qbo_interface.app_qbo:main',
        ],
    },
)
