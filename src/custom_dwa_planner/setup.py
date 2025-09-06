from setuptools import setup

package_name = 'custom_dwa_planner'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name, package_name + '.utils'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/sim_and_planner.launch.py', 'launch/planner_only.launch.py']),
        ('share/' + package_name + '/params', ['params/dwa_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mohith',
    maintainer_email='mohith11sv55@gmail.com',
    description='Custom DWA Local Planner for TurtleBot3',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'planner_node = custom_dwa_planner.planner_node:main'
        ],
    },
)
