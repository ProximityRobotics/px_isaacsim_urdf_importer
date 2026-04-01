import os
from glob import glob

from setuptools import find_packages, setup


package_name = 'px_isaacsim_urdf_importer'

data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ]

for path in glob('scripts/**/*', recursive=True):
    if os.path.isfile(path):
        install_dir = os.path.join(
            'share', package_name, os.path.dirname(path)
        )
        data_files.append((install_dir, [path]))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot',
    maintainer_email='robot@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
