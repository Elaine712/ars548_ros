from glob import glob
from setuptools import find_packages, setup


package_name = 'ars548_bev_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zgx',
    maintainer_email='zgx@example.com',
    description='Radar-centric BEV visualization tools for ARS548 ObjectList messages.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'object_markers_node = ars548_bev_tools.object_markers_node:main',
        ],
    },
)
