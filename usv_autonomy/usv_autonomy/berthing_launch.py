"""Managed Gazebo backend: arbiters publish private candidates, never actuators."""
from pathlib import Path
import atexit
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction
from launch.actions import LogInfo
from launch_ros.actions import Node


def backend_parameters(package, namespace, simulated, map_topic='/map', maximum_map_age=0., damping=None):
    share = Path(get_package_share_directory(package))
    operation = 'docking' if package == 'usv_docking' else 'undocking'
    algorithm_name = 'autonomous_' + operation + '_node'
    def rewrite(value):
        if isinstance(value, dict):
            return {k: rewrite(v) for k, v in value.items()}
        if isinstance(value, list):
            return [rewrite(v) for v in value]
        if isinstance(value, str):
            return value.replace('usv_1/', namespace + '/')
        return value
    algorithm = rewrite(yaml.safe_load((share / ('config/autonomous_' + operation + '.yaml')).read_text())[algorithm_name]['ros__parameters'])
    bridge = rewrite(yaml.safe_load((share / ('config/' + operation + '_bridge.yaml')).read_text()))
    footprint = str(share / 'config/footprint.urdf')
    if namespace != 'usv_1':
        with tempfile.NamedTemporaryFile(mode='w', prefix='usv_berthing_footprint_', suffix='.urdf', delete=False) as stream:
            stream.write(Path(footprint).read_text().replace('usv_1/', namespace + '/'))
            footprint = stream.name
        atexit.register(lambda path=Path(footprint): path.unlink(missing_ok=True))
    algorithm.update(use_sim_time=simulated, footprint_urdf_path=footprint,
                     map_topic=map_topic, maximum_map_age=maximum_map_age,
                     joint_state_topic=f'/model/{namespace}/joint_state',
                     contact_topic=f'/{namespace}/berthing/contacts',
                     auto_start=False)  # Only the orchestrator may start the algorithm.
    algorithm.update(damping or {})
    for params in bridge.values():
        params['ros__parameters']['use_sim_time'] = simulated
    arbiter = bridge['command_arbiter']['ros__parameters']
    arbiter['namespace'] = namespace
    arbiter['output_topics'] = [f'/{namespace}/autonomy/{operation}/candidate/{part}'
        for part in ('left/thrust', 'left/pos', 'right/thrust', 'right/pos')]
    orchestrator = bridge[operation + '_orchestrator']['ros__parameters']
    arbiter['managed_command_topic'] = f'/{namespace}/autonomy/{operation}/command'
    # These deadlines use wall time. At the observed 0.19 real-time factor,
    # 30 wall seconds allow only ~6 physics seconds to stop a moving vessel.
    # Keep measured stop tolerances intact and allow a bounded longer handoff.
    orchestrator['handoff_settle_timeout'] = 120.
    if simulated:
        # The arbiter/watchdog deadlines are wall-clock, while the docking and
        # undocking controllers publish on the simulation clock at 10 Hz. At
        # low real-time factor one control tick can take close to 1 wall second,
        # which tripped the stock 1 s source/switch timeouts and forced the
        # arbiter into FAULT mid-tracking. Widen only the simulation watchdogs;
        # real-vessel defaults stay unchanged.
        source_timeout = ('undock' if operation == 'undocking' else 'dock') + '_source_timeout'
        arbiter[source_timeout] = max(float(arbiter.get(source_timeout, 1.0)), 5.0)
        arbiter['brake_source_timeout'] = max(float(arbiter.get('brake_source_timeout', 1.0)), 5.0)
        arbiter['switch_timeout'] = max(float(arbiter.get('switch_timeout', 1.0)), 5.0)
        orchestrator['handoff_timeout_sec'] = max(
            float(orchestrator.get('handoff_timeout_sec', 5.0)), 20.0)
        orchestrator['input_timeout_sec'] = max(
            float(orchestrator.get('input_timeout_sec', 0.5)), 2.0)
        algorithm['maximum_odom_age'] = max(
            float(algorithm.get('maximum_odom_age', 0.5)), 2.0)
        algorithm['maximum_joint_state_age'] = max(
            float(algorithm.get('maximum_joint_state_age', 0.5)), 2.0)
    candidates = arbiter['brake_candidate_topics']
    brake = yaml.safe_load((share / ('config/' + operation + '_brake.yaml')).read_text())['/**']['ros__parameters']
    brake.update(use_sim_time=simulated, namespace=namespace,
        cmd_vel_topic=orchestrator['brake_cmd_vel_topic'], cmd_vel_fallback_topic=orchestrator['brake_cmd_vel_topic'],
        odom_topic=orchestrator['odom_topic'], left_thrust_topic=candidates[0], left_pos_topic=candidates[1],
        right_thrust_topic=candidates[2], right_pos_topic=candidates[3])
    return operation, algorithm_name, algorithm, arbiter, orchestrator, brake


def _rewrite_robot(value, namespace):
    if isinstance(value, dict):
        return {k: _rewrite_robot(v, namespace) for k, v in value.items()}
    if isinstance(value, list):
        return [_rewrite_robot(v, namespace) for v in value]
    if isinstance(value, str):
        return value.replace('usv_1/', namespace + '/')
    return value


def sensor_map_parameters(namespace, simulated):
    """Plan A: fuse the static /map with the live forward-LiDAR grid."""
    share = Path(get_package_share_directory('usv_docking'))
    data = yaml.safe_load((share / 'config/autonomous_docking.yaml').read_text())
    params = _rewrite_robot(
        data.get('sensor_occupancy_map_node', {}).get('ros__parameters', {}), namespace)
    params.update(
        use_sim_time=simulated,
        odom_topic=f'/{namespace}/odom',
        map_topic=f'/{namespace}/docking/planning_map',
        static_map_topic='/map',
        merge_static_map=True,
        publish_detected_goal=False,
        fallback_goal_enabled=False,
    )
    return params


def resolve_berthing_map_source(source, simulated, sensor_map=True):
    if source == 'auto':
        source = ('gazebo_collision' if simulated else 'sensor') if sensor_map else 'provided'
    if source not in ('sensor', 'gazebo_collision', 'provided'):
        raise ValueError('berthing_map_source must be auto, sensor, gazebo_collision or provided')
    if source == 'gazebo_collision' and not simulated:
        raise ValueError('Gazebo collision maps are simulation-only')
    if source == 'sensor' and not sensor_map:
        source = 'provided'
    return source


def managed_berthing_nodes(namespace, simulated, map_topic='/map', maximum_map_age=0.,
                           model_manifest='', sensor_map=True, map_source='sensor', world_name=''):
    source = resolve_berthing_map_source(map_source, simulated, sensor_map)
    damping = {}
    if model_manifest:
        from usv_berthing_support.model_parameters import berthing_damping_from_manifest
        damping = berthing_damping_from_manifest(model_manifest, namespace)
    planning_map = f'/{namespace}/docking/planning_map' if source != 'provided' else map_topic
    if source != 'provided' and maximum_map_age <= 0.0:
        maximum_map_age = 10. if source == 'gazebo_collision' else 1.5
    # The generic world already publishes Gazebo contacts; bridge the real events
    # to a vessel-local ROS input instead of disabling collision monitoring.
    nodes = [Node(package='ros_gz_bridge', executable='parameter_bridge',
        name='berthing_contact_bridge', namespace='/' + namespace, output='screen',
        arguments=['/vrx/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'],
        parameters=[{'use_sim_time': simulated}],
        remappings=[('/vrx/contacts', f'/{namespace}/berthing/contacts')])]
    if source == 'gazebo_collision':
        nodes.append(Node(package='usv_docking', executable='gazebo_collision_map_node',
            name='gazebo_collision_map_node', namespace='/' + namespace, output='screen',
            additional_env={'PYTHONNOUSERSITE': '1'},
            parameters=[{'use_sim_time': True, 'world_name': world_name, 'model_name': namespace,
                 'base_frame': f'{namespace}/base_link', 'map_topic': planning_map,
                 'snapshot_max_age': maximum_map_age,
                'status_topic': f'/{namespace}/docking/map_status'}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
        nodes.insert(0, LogInfo(msg=(
            'Berthing map: LIVE GAZEBO COLLISION GEOMETRY (simulation only), '
            f'0.10 m -> {planning_map}; no coarse-chart fallback')))
    if source == 'sensor' or source == 'gazebo_collision' and sensor_map:
        sensor_params = sensor_map_parameters(namespace, simulated)
        if source == 'gazebo_collision':
            # Keep measured evidence available, but never OR a coarse chart or
            # accumulated noisy returns back into the authoritative sim grid.
            sensor_params['map_topic'] = f'/{namespace}/docking/perception_map'
        nodes.append(Node(package='usv_docking', executable='sensor_occupancy_map_node',
            name='sensor_occupancy_map_node', namespace='/' + namespace, output='screen',
            parameters=[sensor_params],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
    # RViz "改变船位置" (USV Placement Pose) -> stop tasks -> move the Gazebo boat.
    # The simulation localization config relaxes the odometry jump guard so a drag
    # does not latch the navigation_source fault.
    nodes.append(Node(package='usv_docking', executable='pose_placement',
        name='o5_pose_placement', namespace='/' + namespace, output='screen',
        parameters=[{'use_sim_time': simulated, 'world_name': 'ccs_open_water_crop',
                     'model_name': namespace}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
    for package in ('usv_docking', 'usv_undocking'):
        operation, algorithm_name, algorithm, arbiter, orchestrator, brake = backend_parameters(
              package, namespace, simulated, planning_map, maximum_map_age, damping)
        if source == 'gazebo_collision':
            # Unavailable/expired geometry is published as UNKNOWN, never free.
            algorithm['unknown_is_occupied'] = True
        ns = '/' + namespace
        for executable, name, parameters in [
                (algorithm_name, algorithm_name, algorithm),
                ('brake_controller', operation + '_brake', brake),
                ('command_arbiter', operation + '_arbiter', arbiter),
                (operation + '_orchestrator', operation + '_orchestrator', orchestrator)]:
            nodes.append(Node(package=package, executable=executable, name=name, namespace=ns,
                parameters=[parameters], output='screen', remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
        nodes.append(TimerAction(period=2., actions=[Node(package='nav2_lifecycle_manager',
            executable='lifecycle_manager', name='lifecycle_manager_' + operation, namespace=ns,
            parameters=[{'use_sim_time': simulated, 'autostart': True, 'bond_timeout': 0.,
                         'node_names': [operation + '_orchestrator']}], output='screen')]))
    # The sole Gazebo bridge already has a steady-clock command/odometry watchdog.
    # Standalone failsafe_watchdogs must not create extra actuator publishers here.
    if damping:
        nodes.insert(0, LogInfo(msg=f'Berthing dynamics from {model_manifest}: {damping}'))
    return nodes
