from setuptools import setup

name = 'mse_exploration'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', ['config/exploration.yaml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'goal_assigner = mse_exploration.goal_assigner:main',
        'check_exploration = mse_exploration.check:main',
    ]},
)
