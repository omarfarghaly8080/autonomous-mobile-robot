from setuptools import setup
package_name = 'mct443_control'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/control.launch.py']),
        ('share/' + package_name + '/config', ['config/control.yaml', 'config/control_task1.yaml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='MCT443 Team', maintainer_email='student@example.com',
    description='Motion control for MCT443.', license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': [
        'motion_controller = mct443_control.motion_controller:main',
        'task_state_machine = mct443_control.task_state_machine:main',
    ]},
)
