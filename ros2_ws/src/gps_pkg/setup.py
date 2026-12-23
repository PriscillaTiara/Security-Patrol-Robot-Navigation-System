from setuptools import setup
from glob import glob
import os
package_name = 'gps_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    package_data={
        package_name: ['tracking_map.html'] + [
            path[len(package_name) + 1:]
            for path in (
                glob(os.path.join(package_name, 'leaflet', '**', '*'), recursive=True)
                + glob(os.path.join(package_name, 'tiles', '**', '*'), recursive=True)
            )
            if os.path.isfile(path)
        ],
    },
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
            'readserial = gps_pkg.readserial:main',
            'mappp = gps_pkg.mappp:main',
            'quaternion = gps_pkg.quaternion:main',
            'custom_ekf = gps_pkg.custom_ekf:main',
            'gps_csv_logger = gps_pkg.gps_csv_logger:main',
        ],
    },
)
