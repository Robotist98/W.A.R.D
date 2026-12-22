from setuptools import setup

name = 'ward_simulation'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'simulation_node = ward_simulation.simulation_node:main',
        'pose_panel = ward_simulation.pose_panel:main',
    ]},
)
