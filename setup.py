from setuptools import find_packages, setup

package_name = 'depth_floor_filter'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jesse',
    maintainer_email='jesse@todo.todo',
    description="Finds the floor in a depth sensor's point cloud and picks out what stands on it",
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': ['floor_filter = depth_floor_filter.node:main'],
    },
)
