from setuptools import setup
package_name = 'arm_v2_ros'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/arm_sim.launch.py']),
        ('share/' + package_name + '/config', ['config/arm.rviz']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'claw_ik = arm_v2_ros.claw_ik:main',
        'real_bridge = arm_v2_ros.real_bridge:main',
    ]},
)
