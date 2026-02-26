from setuptools import setup

package_name = 'roboteq_mid360_bringup'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/twist_mux.yaml',
            'config/pc_to_scan.yaml',
            'config/slam_toolbox.yaml',
        ]),
        ('share/' + package_name + '/launch', [
            'launch/mapping_teleop.launch.py',
            'launch/nav_teleop.launch.py',
        ]),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='colel',
    maintainer_email='colel@todo.com',
    description='Roboteq SDC2160 + Livox MID-360 bringup (cmd_vel, odom, scan conversion)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'roboteq_base_node = roboteq_mid360_bringup.roboteq_base_node:main',
            'roboteq_odom_node = roboteq_mid360_bringup.roboteq_odom_node:main',
        ],
    },
)
