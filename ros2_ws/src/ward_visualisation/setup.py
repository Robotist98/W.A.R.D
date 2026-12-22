from setuptools import setup

name = 'ward_visualisation'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'visualisation_node = ward_visualisation.visualisation_node:main',
    ]},
)
