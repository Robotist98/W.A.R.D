from glob import glob
from setuptools import setup

name = 'ward_description'
setup(
    name=name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + name + '/meshes/visual', glob('meshes/visual/*.stl')),
        ('share/' + name + '/rviz', ['rviz/ward.rviz']),
    ],
)
