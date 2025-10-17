from setuptools import setup, find_packages
from glob import glob

package_name = 'egm_control_node'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='.', include=['egm_control_node', 'egm_control_node.*']),
    package_dir={'': '.'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/'+package_name+'/config', [
        'config/ports_config.xml',
        'config/config.xml',
    ]),

    ],
    install_requires=['setuptools', 'numpy', 'protobuf', 'matplotlib', 'ikpy'],
    zip_safe=True,
    maintainer='alejandro',
    maintainer_email='alejandro@todo.todo',
    description='Nodo para integrar control EGM en ROS 2',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'seno = egm_control_node.seno:main',
            'egm_control = egm_control_node.egm_control:main',
            'csv_logger_node = egm_control_node.csv_logger_node:main',
            'record_published = egm_control_node.record_published:main',
            'timestamp = egm_control_node.timestamp:main',
        ],
    },
)

