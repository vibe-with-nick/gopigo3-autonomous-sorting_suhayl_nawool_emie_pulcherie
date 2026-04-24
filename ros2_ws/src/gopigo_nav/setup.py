from setuptools import setup

package_name = 'gopigo_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='pi@todo.todo',
    description='Projet GoPiGo3 Navigation',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odometry = gopigo_nav.odometry_node:main',
            'detector = gopigo_nav.color_detector:main',
            'mission  = gopigo_nav.cube_mission:main',
        ],
    },
)