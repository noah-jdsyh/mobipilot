#!/usr/bin/env python3
"""
vb300.launch.py  —  VB300 一键启动
启动顺序: CAN → INS → Livox → 感知 → 规划 → 控制
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction, DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('vb300_nodes'), 'config')
    livox_cfg = os.path.join(get_package_share_directory('livox_ros_driver2'),
                             'config', 'MID360_config.json')

    # INS 串口设备参数 (可通过命令行覆盖; 默认 udev 别名, 见 /etc/udev/rules.d/99-ins5715.rules)
    ins_port_arg = DeclareLaunchArgument('ins_port', default_value='/dev/ins_data')
    ins_baud_arg = DeclareLaunchArgument('ins_baud', default_value='460800')
    # Autoware 目标层感知 (合并→地面分割→聚类→形状估计→marker): true=启动
    # 仅感知/可视化, 不参与控制与停障; 栅格停障链不受此开关影响
    use_perception_arg = DeclareLaunchArgument('use_perception', default_value='true')
    use_perception = LaunchConfiguration('use_perception')
    # NDT 定位模式 (2026-11-06): true=用 ndt_scan_matcher+pcd地图 替代 INS/RTK 做循迹定位
    # 前提: use_perception 必须为 true (NDT 固定吃 /localization/ndt/input_cloud)
    use_ndt_arg = DeclareLaunchArgument('use_ndt', default_value='false')
    use_ndt = LaunchConfiguration('use_ndt')
    # 远程驾驶桥 (MQTT ⇄ ROS 2): 默认开启随开机自启; 需临时关闭传 remote_drive:=false
    use_remote_drive_arg = DeclareLaunchArgument('remote_drive', default_value='true')
    use_remote_drive = LaunchConfiguration('remote_drive')

    return LaunchDescription([
        ins_port_arg,
        ins_baud_arg,
        use_perception_arg,
        use_ndt_arg,
        use_remote_drive_arg,

        # ==== 第0步: 初始化 CAN ====
        # EAORA10 厂商镜像开机自动 UP can0/can1, 必须先 down 才能改波特率;
        # 三步串成一条命令执行, 避免多个 ExecuteProcess 并发竞争
        ExecuteProcess(
            cmd=['bash', '-c',
                 'sudo ip link set can0 down; '
                 'sudo ip link set can0 type can bitrate 500000; '
                 'sudo ip link set can0 up'],
            name='can_setup',
            shell=False,
        ),

        # ==== 1. CAN 收发  Node ====
        Node(
            package='vb300_nodes',
            executable='can_bridge_ros',
            name='can_bridge_ros',
            parameters=[os.path.join(cfg, 'vehicle.yaml')],
            output='full',
                    respawn=True,
                    respawn_delay=2.0,
        ),

        # ==== 2. INS 定位链: 官方 pbox_node 解析串口帧 -> ins_nav_node 转换发布 ====
        # pbox_node: INS5715DAA 官方驱动, MsgType=1 发 imu_msgs/Imu(/Ins)+Gnss(/Gnss)
        # use_ndt:=true 时不启动 (NDT 模式一般不接 INS, 且 pbox 对空串口不健壮)
        Node(
            package='pbox_node',
            executable='pbox_pub',
            name='pbox_node',
            parameters=[{
                'MsgType': 1,                       # 1=Asensing自定义msg (imu_msgs)
                'ConnectionType': 0,                # 0=串口
                'UART_Port': LaunchConfiguration('ins_port'),
                'UART_Baudrate': LaunchConfiguration('ins_baud'),
                'USB_LatencyTime': 16,
                'ProtocolType': 0,
                'Grange0B': 300.0,                  # BDDB0B 陀螺量程 (手册 ±300°/s)
                'Arange0B': 12.0,                   # BDDB0B 加表量程 (手册 ±12g)
                'LogLevel': 2,                      # WARNING, 减少日志
            }],
            output='full',
                    respawn=True,
                    respawn_delay=2.0,
            condition=UnlessCondition(use_ndt),
        ),
        # ins_nav_node: /Ins -> UTM投影/坐标换算 -> /ins/nav + /ins/odom + /ins/status
        # use_ndt:=true 时退出, 由 ndt_adapter 接管 /ins/nav /ins/odom
        Node(
            package='vb300_nodes',
            executable='ins_nav_node',
            name='ins_nav_node',
            parameters=[os.path.join(cfg, 'vehicle.yaml')],
            output='full',
                    respawn=True,
                    respawn_delay=2.0,
            condition=UnlessCondition(use_ndt),
        ),

        # ==== 3. Livox MID360 驱动(需先安装 livox_ros_driver2) ====
        # 注意: 请确认 LiDAR IP 和序列号
        Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='livox_driver',
            parameters=[{
                'xfer_format': 0,           # PointCloud2
                'multi_topic': 1,           # 每个雷达独立 topic
                'data_src': 0,              # 在线模式
                'publish_freq': 10.0,
                'user_config_path': livox_cfg,
            }],
            output='full',
            respawn=True,
            respawn_delay=2.0,
        ),

        # ==== 3.1 静态 TF (左右对称倒置安装, 参数与 vehicle.yaml grid_perception 一致) ====
        # base_link: 后轴中心地面投影, 车头 +x, 左 +y, 上 +z
        # 雷达系约定: M12 出线 = -X。左雷达(.33) Y 朝车头 yaw=+π/2; 右雷达(.34) Y 朝车尾 yaw=-π/2
        # static_transform_publisher 参数顺序: x y z yaw pitch roll 父坐标系 子坐标系
        # 数值来自 lidar-lidar-calib 标定 (2026-11-27, save/ 与 save34/), 替代 2026-10-30 法兰中心手量值
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_livox_left',
            arguments=['1.412076', '0.701953', '0.440439', '1.554628', '0.004829', '3.145475', 'base_link', 'livox_left'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_livox_right',
            arguments=['1.399604', '-0.702330', '0.455889', '-1.567000', '-0.024151', '3.146298', 'base_link', 'livox_right'],
        ),
        # 图达通: 上盖十字中心距后轴1.57m, 中轴线, 离地0.605m; 正装, 坐标已由驱动转为前/左/上
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_base_to_seyond',
            arguments=['1.57', '0', '0.605', '0', '0', '0', 'base_link', 'seyond'],
        ),

        # ==== 3.2 点云可视化转发 (降带宽 + frame_id + Seyond 时间戳规范化) ====
        # Livox: → /livox/points_left|right
        # Seyond: /iv_points → /perception/seyond_points (改写为当前系统时间, 否则 RViz 丢弃)
        # 仅可视化链路限频抽稀; 栅格/NDT 仍消费原始全量点云
        # Seyond 单独 2Hz/每20点留1点, 避免 RViz 加载大帧卡死
        Node(
            package='vb300_nodes',
            executable='cloud_relay_node',
            name='cloud_relay',
            parameters=[{
                'viz_rate': 5.0,
                'viz_stride': 4,
                'viz_rate_3': 2.0,
                'viz_stride_3': 20,
            }],
            output='full',
            respawn=True,
            respawn_delay=2.0,
        ),

        # ==== 3.3 图达通 Seyond Robin W1G 驱动 (2026-11-03 接入, IP 192.168.1.35) ====
        # 128万点/秒, 仅感知目标层消费, 跟随 use_perception 开关; 驱动内 coordinate_mode=3 输出前/左/上
        Node(
            package='seyond',
            executable='seyond_node',
            name='seyond_driver',
            parameters=[{'config_path': os.path.join(
                get_package_share_directory('seyond'), 'config.yaml')}],
            output='full',
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(use_perception),
        ),

        # ==== 4. 栅格感知 Node ====
        TimerAction(
            period=3.0,    # 等 LiDAR 启动后再启动
            actions=[
                Node(
                    package='vb300_nodes',
                    executable='grid_node',
                    name='grid_perception',
                    parameters=[os.path.join(cfg, 'vehicle.yaml')],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                ),
            ],
        ),

        # ==== 4b. Autoware 目标层感知链 (use_perception:=true 时启动, 默认开) ====
        # 合并降采样 → RANSAC去地面 → 欧氏聚类 → 包围盒估计 → rviz marker
        # 仅感知/可视化: 输出 /perception/objects_with_shape + /perception/markers,
        # 控制与栅格停障完全不消费这些话题, 关掉不影响循迹
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='vb300_perception_cpp',
                    executable='perception_merge_node',
                    name='perception_merge',
                    parameters=[os.path.join(cfg, 'vehicle.yaml')],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_perception),
                ),
                Node(
                    package='autoware_ground_segmentation',
                    executable='ransac_ground_filter_node',
                    name='ransac_ground_filter',
                    parameters=[os.path.join(
                        get_package_share_directory('autoware_ground_segmentation'),
                        'config', 'ransac_ground_filter.param.yaml')],
                    remappings=[
                        ('input', '/perception/input_cloud'),
                        ('output', '/perception/obstacle_segmentation/pointcloud'),
                    ],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_perception),
                ),
                Node(
                    package='autoware_euclidean_cluster',
                    executable='voxel_grid_based_euclidean_cluster_node',
                    name='euclidean_cluster',
                    parameters=[os.path.join(
                        get_package_share_directory('autoware_euclidean_cluster'),
                        'config', 'voxel_grid_based_euclidean_cluster.param.yaml')],
                    remappings=[
                        ('input', '/perception/obstacle_segmentation/pointcloud'),
                        ('output', '/perception/objects'),
                    ],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_perception),
                ),
                Node(
                    package='autoware_shape_estimation',
                    executable='shape_estimation_node',
                    name='shape_estimation',
                    parameters=[os.path.join(
                        get_package_share_directory('autoware_shape_estimation'),
                        'config', 'shape_estimation.param.yaml')],
                    remappings=[
                        ('input', '/perception/objects'),
                        ('objects', '/perception/objects_with_shape'),
                    ],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_perception),
                ),
                Node(
                    package='vb300_nodes',
                    executable='objects_marker_node',
                    name='objects_marker',
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_perception),
                ),
            ],
        ),

        # ==== 4c. NDT 定位链 (use_ndt:=true 时替代 ins_nav_node) ====
        # pcd地图服务 → ndt_scan_matcher → ndt_adapter(发 /ins/odom + /ins/nav)
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='vb300_nodes',
                    executable='pcd_map_server',
                    name='pcd_map_server',
                    parameters=[os.path.join(cfg, 'vehicle.yaml')],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_ndt),
                ),
                Node(
                    package='autoware_ndt_scan_matcher',
                    executable='autoware_ndt_scan_matcher_node',
                    name='ndt_scan_matcher',
                    parameters=[os.path.join(cfg, 'ndt_scan_matcher.param.yaml')],
                    remappings=[
                        ('points_raw', '/localization/ndt/input_cloud'),
                        ('ekf_pose_with_covariance', '/localization/ekf_pose_with_covariance'),
                        ('ndt_pose', '/localization/ndt/pose'),
                        ('ndt_pose_with_covariance', '/localization/ndt/pose_with_covariance'),
                        ('pcd_loader_service', '/map/get_differential_pcd_map'),
                        ('trigger_node_srv', '/localization/ndt/trigger_node_srv'),
                        ('transform_probability', '/localization/ndt/transform_probability'),
                    ],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_ndt),
                ),
                Node(
                    package='vb300_nodes',
                    executable='ndt_adapter_node',
                    name='ndt_adapter',
                    parameters=[os.path.join(cfg, 'vehicle.yaml')],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                    condition=IfCondition(use_ndt),
                ),
            ],
        ),

        # ==== 5. 路点规划 Node ====
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='vb300_nodes',
                    executable='planner_node',
                    name='planner_node',
                    parameters=[os.path.join(cfg, 'vehicle.yaml')],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                ),
            ],
        ),

        # ==== 6. 纯跟踪控制 Node ====
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='vb300_nodes',
                    executable='control_node',
                    name='control_node',
                    parameters=[os.path.join(cfg, 'vehicle.yaml')],
                    output='full',
                    respawn=True,
                    respawn_delay=2.0,
                ),
            ],
        ),

        # ==== 7. 远程驾驶桥 (默认开启): remote_drive:=false 可关闭 ====
        Node(
            package='vb300_nodes',
            executable='remote_drive_node',
            name='remote_drive_node',
            parameters=[os.path.join(cfg, 'vehicle.yaml')],
            output='full',
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(use_remote_drive),
        ),
    ])
