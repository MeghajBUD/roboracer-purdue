import os

from glob import glob
from setuptools import find_packages, setup


package_name = 'follow_the_gap'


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

        'Reactive Follow the Gap autonomous driving '

        'with active deceleration for F1TENTH.'
    ),

    license='MIT',

    tests_require=['pytest'],

    entry_points={

        'console_scripts': [

            'follow_the_gap_node = '

            'follow_the_gap.follow_the_gap_node:main',

        ],

    },
)