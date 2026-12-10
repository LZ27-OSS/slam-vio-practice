from setuptools import find_packages, setup
import os
from glob import glob


package_name = 'autopatrol_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='uadmin',
    maintainer_email='LZ27-OSS@users.noreply.github.com',
    description='Autopatrol robot application',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
    'console_scripts': [
        'patrol_node = autopatrol_robot.patrol_node:main',
        'speaker = autopatrol_robot.speaker:main',
'speaker_client = autopatrol_robot.speaker_client:main',
    ],
},
)
