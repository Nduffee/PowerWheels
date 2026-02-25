from setuptools import find_packages, setup

package_name = 'gps_nmea_pub'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name,
         ['package.xml']),
        ('share/' + package_name + '/launch',
         ['launch/nmea_fix.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='group4',
    maintainer_email='group4@todo.todo',
    description='GPS publisher for SIM7600 (NMEA + AT+CGPSINFO) -> NavSatFix',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'nmea_navsat_node = gps_nmea_pub.nmea_navsat_node:main',
            'at_gpsinfo_node = gps_nmea_pub.at_gpsinfo_node:main',
        ],
    },
)
