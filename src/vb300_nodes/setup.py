from setuptools import setup

package_name = 'vb300_nodes'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/waypoints.yaml',
            'config/vehicle.yaml',
            'config/waypoints_flowerbed.yaml',
            'config/ndt_scan_matcher.param.yaml',
            'config/vb300_debug.rviz',
        ]),
        ('share/' + package_name + '/launch', [
            'launch/vb300.launch.py',
            'launch/livox_view.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'ins_node    = vb300_nodes.ins_node:main',
            'ins_nav_node = vb300_nodes.ins_nav_node:main',
            'cloud_relay_node = vb300_nodes.cloud_relay_node:main',
            'waypoint_recorder = vb300_nodes.waypoint_recorder:main',
            'grid_node   = vb300_nodes.grid_node:main',
            'perception_merge_node = vb300_nodes.perception_merge_node:main',
            'objects_marker_node = vb300_nodes.objects_marker_node:main',
            'planner_node = vb300_nodes.planner_node:main',
            'control_node = vb300_nodes.control_node:main',
            'can_bridge_ros = vb300_nodes.can_bridge_ros:main',
            'keyboard_teleop = vb300_nodes.keyboard_teleop:main',
            'send_cmd   = vb300_nodes.send_cmd:main',
            'livox_udp = vb300_nodes.livox_udp_bridge:main',
            'pcd_map_server = vb300_nodes.pcd_map_server:main',
            'ndt_adapter_node = vb300_nodes.ndt_adapter_node:main',
            'remote_drive_node = vb300_nodes.remote_drive_node:main',
            'mqtt_monitor = vb300_nodes.mqtt_monitor:main',
        ],
    },
)
