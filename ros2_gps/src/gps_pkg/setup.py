from setuptools import setup
from glob import glob
import os
package_name = 'gps_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tir',
    maintainer_email='priscillatiara112@gmail.com',
    description='GPS map visualization package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'heading = gps_pkg.heading:main',
            'gps_path = gps_pkg.gps_path:main',
            'ekf_path = gps_pkg.ekf_path:main',
            'dualmap = gps_pkg.dualmap:main',
            'maf = gps_pkg.maf:main',
            'readserial = gps_pkg.readserial:main',
            'filter = gps_pkg.filter:main',
            'mappp = gps_pkg.mappp:main',
            'quaternion = gps_pkg.quaternion:main',
            'heading_tilt = gps_pkg.heading_tilt:main',
            'full = gps_pkg.full:main',
            'serial_splitter = gps_pkg.serial_splitter:main',
            'wiliserial = gps_pkg.wiliserial:main',
            'wilifilter = gps_pkg.wilifilter:main',
            'wiliquaternion = gps_pkg.wiliquaternion:main',
            'wilimap = gps_pkg.wilimap:main',
            'wilifull= gps_pkg.wilifull:main',
            'wilisplitter = gps_pkg.wilisplitter:main',
            'odomdummy = gps_pkg.odomdummy:main',
            'custom_ekf = gps_pkg.custom_ekf:main',
        ],
    },
)
