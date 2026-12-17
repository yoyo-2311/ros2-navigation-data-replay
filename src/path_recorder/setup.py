from glob import glob
from setuptools import setup

package_name = 'path_recorder'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['path_to_csv_recorder = path_recorder.path_to_csv_recorder:main']},
)
