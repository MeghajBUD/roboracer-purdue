import os

from glob import glob
from setuptools import find_packages, setup


package_name = 'joy_safety'


setup(

    name=package_name,

    version='0.0.1',

    packages=find_packages(
        exclude=['test']
    ),

    data_files=[

        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        (
            'share/' + package_name,
            ['package.xml']
        ),

        (
            os.path.join(
                'share',
                package_name,
                'launch'
            ),
            glob('launch/*.launch.py')
        ),

        (
            os.path.join(
                'share',
                package_name,
                'config'
            ),
            glob('config/*.yaml')
        ),
    ],

    install_requires=[
        'setuptools'
    ],

    zip_safe=True,

    maintainer='arc',

    maintainer_email='arc@todo.todo',

    description=(
        'Global joystick safety, deadman protection '
        'and proportional braking for F1TENTH.'
    ),

    license='MIT',

    tests_require=['pytest'],

    entry_points={

        'console_scripts': [

            'joy_safety_node = '
            'joy_safety.joy_safety_node:main',

        ],

    },
)