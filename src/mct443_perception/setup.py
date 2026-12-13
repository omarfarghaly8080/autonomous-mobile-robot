from setuptools import setup
package_name = 'mct443_perception'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/perception.launch.py']),
        ('share/' + package_name + '/config', ['config/perception.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443 Team',
    maintainer_email='student@example.com',
    description='Perception nodes for MCT443 AMR simulation.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': [
        'lane_detector = mct443_perception.lane_detector:main',
        'obstacle_detector = mct443_perception.obstacle_detector:main',
    ]},
)
