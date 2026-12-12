from setuptools import setup

package = 'drive_mode_manager'
setup(
    name=package,
    version='0.0.1',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/config', ['config/drive_mode_manager.yaml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'drive_mode_manager = drive_mode_manager.drive_mode_manager_node:main',
    ]},
)
