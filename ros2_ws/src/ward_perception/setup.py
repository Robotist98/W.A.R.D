from setuptools import setup

name = 'ward_perception'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'perception_node = ward_perception.perception_node:main',
    ]},
)
