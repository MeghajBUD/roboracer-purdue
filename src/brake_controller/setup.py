from setuptools import setup
from glob import glob
import os


package_name = 'brake_controller'


setup(

    name=package_name,

    version='0.0.1',

    packages=[
        package_name,
    ],

    data_files=[

        (
            'share/ament_index/resource_index/packages',
            [
                'resource/' + package_name
            ]
        ),

        (
            'share/' + package_name,
            [
                'package.xml'
            ]
        ),

        (
            os.path.join(
                'share',
                package_name,
                'config'
            ),
            glob('config/*.yaml')
        ),

        (
            os.path.join(
                'share',
                package_name,
                'launch'
            ),
            glob('launch/*.launch.py')
        ),
    ],

    install_requires=[
        'setuptools'
    ],

    zip_safe=True,

    maintainer='arc',

    maintainer_email='arc@todo.todo',

    description=(
        'Desired-deceleration to motor-brake-current controller '
        'for F1TENTH.'
    ),

    license='MIT',

    tests_require=[
        'pytest'
    ],

    entry_points={
        'console_scripts': [
            'brake_controller = '
            'brake_controller.brake_controller_node:main',
        ],
    },
)