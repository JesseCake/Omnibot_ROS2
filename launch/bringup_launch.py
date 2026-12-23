from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction, RegisterEventHandler, OpaqueFunction
from launch.event_handlers import OnProcessStart, OnProcessIO, OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
	bringup_dir = get_package_share_directory('tommy')
	ekf_params = bringup_dir + '/config/ekf_odom.yaml'
	map_params = bringup_dir + '/config/map_server_params.yaml'
	amcl_params = bringup_dir + '/config/amcl_params.yaml'
	controller_params = bringup_dir + '/config/controller_server_params.yaml'
	planner_params = bringup_dir + '/config/planner_server_params.yaml'
	local_costmap_params = bringup_dir + '/config/local_costmap_params.yaml'
	global_costmap_params = bringup_dir + '/config/global_costmap_params.yaml'
	behavior_params = bringup_dir + '/config/behavior_server_params.yaml'
	bt_params = bringup_dir + '/config/bt_navigator_params.yaml'
	#oakd_params = bringup_dir + '/config/oakd_params.yaml'

	#debugging:
	#print("Controller params file:", controller_params)

	# Micro-ROS for linking to motor control etc:
	micro_ros_agent = ExecuteProcess(
		cmd=['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 
			'serial', '--dev', '/dev/serial/by-id/usb-Raspberry_Pi_Pico_E660D0511384AF30-if00', '-b', '115200'],
		output='screen'
	)

	# Static transforms for now to define where our sensors are mounted compared to the base_link (body)
	lidar_tf = Node(
		package='tf2_ros',
		executable='static_transform_publisher',
		name='lidar_tf_pub',
		arguments=[
			'--x', '0.15', '--y', '0', '--z', '0.1525',  # x: measured from the middle of the driven wheels
			'--roll', '3.1416', '--pitch', '0', '--yaw', '3.1416',
			'--frame-id', 'base_link',
			'--child-frame-id', 'lidar_link'
		]
	)

	# MaixSense A010 depth sensor, on its side with its left edge down. The lens
	# is 19.5 cm ahead of the middle of the wheels and 7.4 cm up (from its view
	# of the floor). The quaternion turns its optical frame to the robot's.
	depth_tf = Node(
		package='tf2_ros',
		executable='static_transform_publisher',
		name='depth_tf_pub',
		arguments=[
			'--x', '0.195', '--y', '0', '--z', '0.074',
			'--qx', '0.70711', '--qy', '0', '--qz', '0.70711', '--qw', '0',
			'--frame-id', 'base_link',
			'--child-frame-id', 'tof',  # the driver always uses "tof"
		]
	)

	# trying to stop jiggle from alternate sources of positioning:
	#basefoot_tf = Node(
    	#	package='tf2_ros',
	#	executable='static_transform_publisher',
    	#	name='basefoot_tf',
    	#	arguments=['0','0','0.05','0','0','0','base_footprint','base_link']
	#)


	depth_node = Node(
		package='sipeed_tof_ms_a010',
		executable='publisher',
		name='maixsense_a010',
		output='screen',
		parameters=[{
			'device': '/dev/serial/by-id/usb-SIPEED_SIPEED_Meta_Sense_Lite_202206_129813-if00-port0',
			# lidar_gate turns it on once the lidar is spinning
			'start_enabled': False,
		}],
		# It exits if the sensor stops answering, so start it again
		respawn=True,
		respawn_delay=3.0,
	)

	# Picks out low obstacles from the depth sensor, allowing for the robot's lean.
	# Publishes /depth_floor_filter/obstacles and /depth_floor_filter/clearing.
	floor_filter = Node(
		package='depth_floor_filter',
		executable='floor_filter',
		name='depth_floor_filter',
		output='screen',
		parameters=[{'base_frame': 'base_link', 'floor_z': 0.0,
			'min_range': 0.12,  # nearer readings are the bumper or the edge of the view
			# Socks and the like. Voting over pictures in the odom frame (the
			# default) keeps the floor's noise out at this height.
			'obstacle_height': 0.01,
			# Past about 1 m the A010 reads the floor as rising (2-4 cm by 1.4 m),
			# which at 1 cm marks a false wall across the hallway
			'max_range': 1.0}],
	)

	#oak_tf = Node(
	#	package='tf2_ros',
	#	executable='static_transform_publisher',
	#	name='oak_tf_pub',
	#	arguments=['-0.015', '0', '0.2125', '0', '0', '0', 'base_link', 'oak_link']
	#)

	#oak_optical_tf = Node(
	#	package='tf2_ros',
	#	executable='static_transform_publisher',
	#	name='oak_optical_tf_pub',
	#	arguments=['0', '0', '0', '-1.5708', '0', '-1.5708', 'oak_link', 'camera_rgb_camera_optical_frame']
	#)

	# Pointcloud generation from stereo rectified image
	#pointcloud_converter = Node(
	#	package='depth_image_proc',
	#	executable='point_cloud_xyz_node',
	#	name='point_cloud_xyz',
	#	remappings=[
	#		('image_rect', '/camera/stereo/image_raw'),
	#		('camera_info', '/camera/stereo/camera_info'),
	#		('points', '/camera/points')
	#	],
	#	parameters=[{'approx_sync': True}]
	#)
	
	# Filter node to make a low bandwidth pointcloud for viewing in rviz etc
	#voxel_filter_node = Node(
	#	package='pcl_ros',
	#	executable='filter_voxel_grid_node',
	#	name='voxel_grid_filter',
	#	output='screen',
	#	remappings=[
	#		('input', '/camera/points'),
	#		('output', '/camera/points_downsampled')
	#	],
	#	parameters=[{'leaf_size': 0.05}]
	#)

	# EKF node
	ekf_node = Node(
		package='robot_localization',
		executable='ekf_node',
		name='ekf_filter_node',
		output='screen',
		parameters=[ekf_params]
	)
	# LIDAR - using original launch file because it's a bit odd
	#lidar_launch = IncludeLaunchDescription(
	#	PythonLaunchDescriptionSource(
        #    		os.path.join(get_package_share_directory('sllidar_ros2'), 'launch', 'sllidar_a1_launch.py')
        #	),
	#	launch_arguments={
        #    		'serial_port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
        #    		'serial_baudrate': '115200',
        #    		'frame_id': 'lidar_link',  # was 'base_link' for initial ease
        #    		#'inverted': 'false',
        #    		#'angle_compensate': 'true',
        #    		#'scan_mode': 'Sensitivity'
        #	}.items()
	#)
	
	# newer driver than above provided by SLAMTEC:
	lidar_node = Node(
		package='rplidar_ros',
		executable='rplidar_composition',
		name='rplidar_node',
		output='screen',
		parameters=[{
			'serial_port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
			'serial_baudrate': 115200,
			'frame_id': 'lidar_link',
			'angle_min': -0.3927,  # -22.5 deg in radians - we can only see the front 45 degrees in the case!
			'angle_max': 0.3927,   # 22.5 deg in radians
		}]
	)
	# The lidar motor must not start while the depth sensor's light is on: the
	# two together trip the Pi's USB current limit, and the sensor comes up lit
	# when powered. Its driver turns the light off as it starts, so start the
	# lidar once it says so. Also if the driver exits, or after 15 s anyway, so
	# a missing depth sensor can't keep the lidar off.
	lidar_started = []

	def start_lidar_once(*_):
		if lidar_started:
			return None
		lidar_started.append(True)
		return [lidar_node]

	def when_paused(event):
		return start_lidar_once() if b'Paused until' in event.text else None

	start_lidar = [
		RegisterEventHandler(OnProcessIO(target_action=depth_node,
			on_stdout=when_paused, on_stderr=when_paused)),
		RegisterEventHandler(OnProcessExit(target_action=depth_node, on_exit=start_lidar_once)),
		TimerAction(period=15.0, actions=[OpaqueFunction(function=start_lidar_once)]),
	]

	# Stops the lidar when idle, and wakes it before each goal
	lidar_gate = ExecuteProcess(
		cmd=['python3', os.path.expanduser('~/ros2_ws/src/Tommy/tools/lidar_gate.py')],
		output='screen'
	)
	# action to stop the motor on launch:
	stop_when_lidar_starts = RegisterEventHandler(
		OnProcessStart(
			target_action=lidar_node,
			on_start=[ExecuteProcess(
				cmd=['ros2','service','call','/stop_motor','std_srvs/srv/Empty','{}'],
				output='screen'
			)]
		)
	)

	# Map server
	map_server = Node(
		package='nav2_map_server',
		executable='map_server',
		name='map_server',
		output='screen',
		parameters=[map_params]
	)
	# AMCL localization
	amcl = Node(
		package='nav2_amcl',
		executable='amcl',
		name='amcl',
		output='screen',
		parameters=[amcl_params]
	)
	# initial pose for starting from dock:
	auto_initial_pose = RegisterEventHandler(
		OnProcessStart(
			target_action=amcl,
		    	on_start=[TimerAction(
		        	period=3.0,  # wait a bit for AMCL to finish configuring
		            	actions=[ExecuteProcess(
		                	cmd=[
		                    		'ros2', 'topic', 'pub', '--once', '/initialpose',
				                'geometry_msgs/PoseWithCovarianceStamped',
				                '{header: {frame_id: map}, '
				                ' pose: {'
				                '  pose: {'
				                '    position: {x: -0.404, y: -0.337, z: 0.0}, '
				                '    orientation: {z: -0.3088655201, w: 0.9511057199}'
				                '  }, '
				                '  covariance: ['
				                '    0.25,0,0,0,0,0, '
				                '    0,0.25,0,0,0,0, '
				                '    0,0,0.0,0,0,0, '
				                '    0,0,0,0.0685,0,0, '
				                '    0,0,0,0,0.0685,0, '
				                '    0,0,0,0,0,0.0685]'
				                ' }'
				                '}'
		                	],
		                	output='screen'
		            	)]
			)]
		)
	)
	# Controller server (local costmap)
	controller_server = Node(
		package='nav2_controller',
		executable='controller_server',
		name='controller_server',
		output='screen',
		parameters=[controller_params, local_costmap_params],
		#arguments=['--ros-args', '--log-level', 'nav2_controller:=debug']
	)
	# Planner server (global costmap)
	planner_server = Node(
		package='nav2_planner',
		executable='planner_server',
		name='planner_server',
		output='screen',
		parameters=[planner_params, global_costmap_params]
	)
	# Behaviour server (recovery behaviours)
	behavior_server = Node(
		package='nav2_behaviors',
		executable='behavior_server',
		name='behavior_server',
		output='screen',
		parameters=[behavior_params]
	)
	# BT Navigator
	bt_navigator = Node(
		package='nav2_bt_navigator',
		executable='bt_navigator',
		name='bt_navigator',
		output='screen',
		parameters=[bt_params]
	)

	# Lifecycle Manager
	lifecycle_manager_node = Node(
		package='nav2_lifecycle_manager',
		executable='lifecycle_manager',
		name='lifecycle_manager_navigation',
		output='screen',
		parameters=[{
			'use_sim_time': False,
			'autostart': True,
			'node_names': [
				'map_server',
				'amcl',
				'behavior_server',
				'bt_navigator',
				'planner_server',
				'controller_server',
			]
		}]
	)

	lifecycle_manager = TimerAction(
		period=5.0,  # wait 5 seconds for other nodes
		actions=[lifecycle_manager_node]
	)

	# Motor tuning lives in the Pico's flash, so it isn't set here.
	# See README.md in the Omnibot_ROS2_bodylink repo to change it.

	# Gyro. Calibrates as it starts, so keep the robot still at launch.
	imu_node = Node(
		package='mpu6050driver',
		executable='mpu6050driver',
		name='mpu6050driver_node',
		output='screen',
		parameters=[os.path.join(get_package_share_directory('mpu6050driver'), 'params', 'mpu6050.yaml')]
	)

	return LaunchDescription([
		micro_ros_agent,
		imu_node,
		lidar_tf,
		depth_tf,
		#basefoot_tf,
		depth_node,
		floor_filter,
		ekf_node,
		#pointcloud_converter,
		#voxel_filter_node,
		*start_lidar,  # lidar_node, once the depth sensor's light is off
		lidar_gate,
		#stop_when_lidar_starts,
		#oakd_node,
		map_server,
		amcl,
		auto_initial_pose,
		planner_server,
		controller_server,
		behavior_server,
		bt_navigator,
		lifecycle_manager
	])
