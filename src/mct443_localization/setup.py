from setuptools import setup
package_name = 'mct443_localization'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/localization.launch.py']),
        ('share/' + package_name + '/config', ['config/localization.yaml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='MCT443 Team', maintainer_email='student@example.com',
    description='Localization for MCT443.', license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': ['pose_estimator = mct443_localization.pose_estimator:main']},
)
