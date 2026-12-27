from glob import glob

from setuptools import setup

name = 'mse_simulation'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
)
