import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    launch_description = LaunchDescription()

    robotXacroName = 'uas_ros'
    namePackage = 'vision_nav'
    package_share_dir = get_package_share_directory(namePackage)

    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(package_share_dir, 'world') + ':' + os.path.join(package_share_dir, 'model')
    )

    modelFileRelativePath = 'model/robot2.xacro'
    pathModelFile = os.path.join(package_share_dir, modelFileRelativePath)
    robotDescription = xacro.process_file(pathModelFile).toxml() if os.path.exists(pathModelFile) else ""

    field_xacro_path = os.path.join(package_share_dir, 'model', 'field.xacro')
    field_description = xacro.process_file(field_xacro_path).toxml() if os.path.exists(field_xacro_path) else "<robot name='dummy'></robot>"

    world_file_name = 'field.sdf'
    gazebo_rosPackageLaunch = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    )
    gazeboLaunch = IncludeLaunchDescription(
        gazebo_rosPackageLaunch,
        launch_arguments={'gz_args': f'-r -v 4 {world_file_name}', 'on_exit_shutdown': 'true'}.items()
    )

    nodeRobotStatePublisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robotDescription, 'use_sim_time': True}]
    )

    nodeFieldStatePublisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': field_description, 'use_sim_time': True}],
        remappings=[('/robot_description', '/field_description')]
    )

    # TF STATIS HANYA UNTUK LAPANGAN
    field_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--yaw', '0', '--pitch', '0', '--roll', '0',
            '--frame-id', 'map', '--child-frame-id', 'field_base'
        ]
    )

    # JALANKAN GROUND TRUTH NODE
    ground_truth_node = ExecuteProcess(
        cmd=['python3', '/home/kia/ros2_ws/src/vision_nav/scripts/ground_truth_tf.py'],
        output='screen'
    )

    # --- TAMBAHKAN NODE RVIZ DI SINI ---
    rviz_config_path = os.path.join(package_share_dir, 'rviz', 'asv_view.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}] # Wajib agar RViz mengikuti waktu Gazebo
    )

    spawnModelNodeGazebo = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', robotXacroName, '-topic', 'robot_description',
            '-x', '2.4', '-y', '-2.1', '-z', '0.5', '-Y', '1.5708', '-timeout', '30.0'
        ],
        output='screen',
    )
    spawn_delayed = TimerAction(period=15.0, actions=[spawnModelNodeGazebo])

    bridge_params = os.path.join(package_share_dir, 'parameters', 'bridge_parameters.yaml')
    start_gazebo_ros_bridge_cmd = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={bridge_params}'],
        output='screen',
    )

    launch_description.add_action(gz_resource_path)
    launch_description.add_action(gazeboLaunch)
    launch_description.add_action(nodeRobotStatePublisher)
    launch_description.add_action(nodeFieldStatePublisher) 
    launch_description.add_action(field_tf_node)
    launch_description.add_action(ground_truth_node) # Script penyelamat
    launch_description.add_action(spawn_delayed)
    launch_description.add_action(start_gazebo_ros_bridge_cmd)

    launch_description.add_action(rviz_node)

    return launch_description