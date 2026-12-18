"""Real task BT, planners, NMPC and final bridge with an isolated planar plant.

The plant supplies simulated sensor data; no process connects to the live boat.
"""
import json
import math
import os
import signal
import subprocess
from time import monotonic
import uuid
import xml.etree.ElementTree as ET

import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
from tf2_ros import TransformBroadcaster
from nav2_maritime_situation_msgs.msg import SituationReportArray
from usv_interfaces.msg import AutonomyState, ExecutionEvidence
from usv_interfaces.srv import ManageMission


@pytest.mark.parametrize('mode,input_delay,long_route,complete', [
    ('DOCK', 0., False, False), ('UNDOCK', 0., False, False),
    ('DOCK', 2., False, False), ('UNDOCK', 2., False, False), ('DOCK', 0., True, False),
    pytest.param('DOCK', 0., True, True, id='complete_m5_dock'),
    pytest.param('UNDOCK', 0., False, True, id='complete_m5_undock')])
def test_selected_mode_waits_then_target_plans_and_drives_final_thrusters(
        tmp_path, mode, input_delay, long_route, complete):
    namespace = 'berthing_execution'
    prefix = '/' + namespace
    log = (tmp_path / 'execution.log').open('w+')
    params = tmp_path / 'params.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        # Use the scene permit. The node default (1 m/s) cuts thrust mid-route.
        **({'max_speed': 6.0} if mode == 'DOCK' else {}),
        'rules_checkpoint': str(tmp_path / 'rules.json'),
        'require_radar': False, 'clear_time': .1, 'observe_time': .1,
        'survey.journal_root': str(tmp_path / 'journal')}}}))
    env = dict(os.environ, GZ_PARTITION='berthing_execution_' + uuid.uuid4().hex)
    model_arguments = []
    damping = [300., 450., 500., 500., 2300., 800.]
    if complete:
        # Use the M5 scene's physical damping, not the controller's demo model.
        from ament_index_python.packages import get_package_share_directory
        from pathlib import Path as FilePath
        scene = yaml.safe_load((FilePath(get_package_share_directory('usv_bringup')) /
            'config/simulation/ccs_config.yaml').read_text())['robot_1']['buoyancy_params']
        root = ET.Element('robot', name=namespace)
        plugin = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin',
            name='gz::sim::systems::Hydrodynamics')
        ET.SubElement(plugin, 'link_name').text = namespace + '/base_link'
        damping = [scene[k] for k in ('xU', 'xUU', 'yV', 'yVV', 'nR', 'nRR')]
        for key, value in zip(('xU', 'xUabsU', 'yV', 'yVabsV', 'nR', 'nRabsR'), damping):
            ET.SubElement(plugin, key).text = str(-value)
        urdf = tmp_path / 'm5.urdf'
        ET.ElementTree(root).write(urdf)
        manifest = tmp_path / 'model.yaml'
        manifest.write_text(yaml.safe_dump(dict(schema_version=1, kind='robot_model_manifest',
            robots=[dict(name=namespace, urdf_path=str(urdf))])))
        model_arguments = ['use_sim_time:=true', 'berthing_model_manifest:=' + str(manifest)]
    process = subprocess.Popen(['ros2', 'launch', 'usv_autonomy', 'autonomy.launch.py',
        'namespace:=' + namespace, 'launch_nav2:=false', 'launch_berthing:=true',
        'simulation_thrusters:=true', 'authority_adapter:=false',
        'simulation_test_controls:=true', 'simulation_authority:=true',
        'database:=' + str(tmp_path / 'tasks.db'), 'autonomy_params:=' + str(params), *model_arguments],
        stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    rclpy.init()
    peer = Node('berthing_execution_plant', cli_args=['--ros-args',
        '-r', '/tf:=' + prefix + '/tf', '-r', '/tf_static:=' + prefix + '/tf_static'])
    tf = TransformBroadcaster(peer)
    clock = peer.create_publisher(Clock, '/clock', 10)
    simulation_time = [10.]
    odom = peer.create_publisher(Odometry, prefix + '/odom', 10)
    joints = peer.create_publisher(JointState, '/model/' + namespace + '/joint_state', 10)
    contact = peer.create_publisher(Contacts, prefix + '/berthing/contacts', 10)
    producer = peer.create_publisher(ExecutionEvidence, prefix + '/autonomy/producer', 10)
    situations = peer.create_publisher(SituationReportArray, '/maritime_situation', 10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    maps = peer.create_publisher(OccupancyGrid, '/map', latched)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'  # Static map has no periodic timestamp renewal.
    grid.info.resolution = .5
    grid.info.width = grid.info.height = 320 if long_route else 200
    grid.info.origin.position.x = grid.info.origin.position.y = -40.
    grid.info.origin.orientation.w = 1.
    grid.data = [0] * (grid.info.width * grid.info.height)
    maps.publish(grid)
    states, paths, statuses, bridges = [], [], [], []
    commands, nonzero = [0.] * 4, []
    peer.create_subscription(AutonomyState, prefix + '/autonomy/state', states.append, 10)
    operation = 'docking' if mode == 'DOCK' else 'undocking'
    peer.create_subscription(Path, prefix + '/' + operation + '/path', paths.append, latched)
    peer.create_subscription(String, prefix + '/' + operation + '/status',
        lambda msg: statuses.append(json.loads(msg.data)), 10)
    peer.create_subscription(String, prefix + '/' + operation + '_bridge/status',
        lambda msg: bridges.append(json.loads(msg.data)), 10)
    for index, part in enumerate(('left/thrust', 'left/pos', 'right/thrust', 'right/pos')):
        def command(msg, key=index):
            commands[key] = msg.data
            if key in (0, 2) and abs(msg.data) > .01:
                nonzero.append(msg.data)
        peer.create_subscription(Float64, prefix + '/thrusters/' + part, command, 10)
    # UNDOCK derives its berth mouth from the current docked pose/heading.
    pose = [0., 0., 0., 0., 0., 0.] if mode == 'DOCK' else [30., 20., 0., 0., 0., 0.]
    initial = tuple(pose[:2])
    last = [monotonic()]
    joint_release = [None]
    pretracking_sources = []
    def inputs():
        now = monotonic()
        dt = min(.05, now - last[0]) * (3. if complete else 1.); last[0] = now
        if complete:
            simulation_time[0] += dt
            stamp = Time(sec=int(simulation_time[0]),
                         nanosec=int((simulation_time[0] % 1.) * 1.e9))
            clock.publish(Clock(clock=stamp))
        else:
            stamp = peer.get_clock().now().to_msg()
        x, y, yaw, u, v, rate = pose
        left, a, right, b = commands
        fx = left * math.cos(a) + right * math.cos(b)
        fy = left * math.sin(a) + right * math.sin(b)
        torque = -2.373776 * fy - .7 * left * math.cos(a) + .8 * right * math.cos(b)
        for _ in range(10):
            small_dt = dt / 10.
            u += small_dt * ((fx - damping[0]*u - damping[1]*abs(u)*u) / 531.22
                             + (0. if complete else v*rate))
            v += small_dt * ((fy - damping[2]*v - damping[3]*abs(v)*v) / (531.22 if complete else 731.22)
                             - (0. if complete else u*rate))
            rate += small_dt * (torque - damping[4]*rate - damping[5]*abs(rate)*rate) / 400.
            x += small_dt * (math.cos(yaw)*u - math.sin(yaw)*v)
            y += small_dt * (math.sin(yaw)*u + math.cos(yaw)*v)
            yaw += small_dt * rate
        pose[:] = [x, y, yaw, u, v, rate]
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id = stamp, 'map'
        transform.child_frame_id = namespace + '/base_link'
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.rotation.z, transform.transform.rotation.w = math.sin(yaw/2.), math.cos(yaw/2.)
        tf.sendTransform(transform)
        sample = Odometry()
        sample.header.stamp, sample.header.frame_id = stamp, 'map'
        sample.child_frame_id, sample.pose.pose = transform.child_frame_id, PoseStamped().pose
        sample.pose.pose.position.x, sample.pose.pose.position.y = x, y
        sample.pose.pose.orientation = transform.transform.rotation
        sample.twist.twist.linear.x, sample.twist.twist.linear.y = u, v
        sample.twist.twist.angular.z = rate
        odom.publish(sample)
        joint = JointState()
        joint.header.stamp = stamp
        joint.name = [namespace + '/left_chassis_engine_joint', namespace + '/right_chassis_engine_joint']
        joint.position = [a, b]
        if input_delay and statuses and statuses[-1].get('run_active'):
            if joint_release[0] is None:
                joint_release[0] = now + input_delay
        if not input_delay or joint_release[0] is not None and now >= joint_release[0]:
            joints.publish(joint)
        elif joint_release[0] is not None and bridges:
            pretracking_sources.append(bridges[-1]['requested_source'])
        contact.publish(Contacts())
        evidence = ExecutionEvidence()
        evidence.header.stamp, evidence.role, evidence.boot_id = stamp, 'controller', 'idle-controller'
        producer.publish(evidence)
        report = SituationReportArray()
        report.header.stamp, report.header.frame_id, report.observations_valid = stamp, 'map', True
        situations.publish(report)
    timer = peer.create_timer(.025, inputs)
    manage = peer.create_client(ManageMission, prefix + '/autonomy/manage')
    berthing_goal_pub = peer.create_publisher(PoseStamped, prefix + '/autonomy/goal_pose', 10)
    authority = peer.create_client(SetBool, prefix + '/autonomy/test/authority')
    def until(predicate, timeout=25.):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            rclpy.spin_once(peer, timeout_sec=.02)
            if predicate():
                return
        log.flush(); log.seek(0)
        pytest.fail(f'state={states[-1] if states else None}\n'
                    f'algorithm={statuses[-1] if statuses else None}\n{log.read()[-16000:]}')
    def request(command, target=None, expected=None):
        req = ManageMission.Request()
        req.command, req.mode = command, mode
        req.expected_boot_id = states[-1].boot_id
        req.request_id = uuid.uuid4().hex
        req.task_id = states[-1].task_id if command in ('pause', 'resume') else 'target-' + uuid.uuid4().hex
        if target:
            req.goals = [target]
        future = manage.call_async(req)
        until(future.done)
        # Lifecycle status can arrive before DDS discovers every action endpoint.
        deadline = monotonic() + 5.
        while (command == 'start' and not future.result().accepted
               and future.result().reason == mode + ' Action server unavailable'
               and monotonic() < deadline):
            next_attempt = monotonic() + .2
            until(lambda: monotonic() >= next_attempt)
            req.request_id = uuid.uuid4().hex
            future = manage.call_async(req)
            until(future.done)
        if expected:
            assert future.result().code == expected, future.result().reason
        else:
            assert future.result().accepted, future.result().reason
    try:
        until(lambda: states and manage.service_is_ready() and authority.service_is_ready() and statuses)
        request('switch')
        until(lambda: states[-1].mode == mode and states[-1].phase == 'PAUSED')
        assert states[-1].waypoint_count == 0 and not nonzero
        assert states[-1].task_id
        request('resume', expected=409)  # Rejection must not terminate the service's executor.
        future = authority.call_async(SetBool.Request(data=True))
        until(future.done)
        assert future.result().success
        until(lambda: not states[-1].blockers)
        until(lambda: bridges and bridges[-1]['lifecycle_active'] and bridges[-1]['inputs_ready']
              and isinstance(bridges[-1].get(operation + '_status'), dict))
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x = 8. if mode == 'DOCK' else 10.
        goal.pose.position.y = 0. if mode == 'DOCK' else 20.
        goal.pose.orientation.w = 1. if mode == 'DOCK' else 0.
        goal.pose.orientation.z = 0. if mode == 'DOCK' else 1.
        if long_route:
            # Match the live target whose ~1.8 s trajectory fit outlasted the
            # old 1 s arbiter switch watchdog.
            goal.pose.position.x, goal.pose.position.y = 60.55939483642578, 43.33515930175781
            goal.pose.orientation.z = math.sin(1.0743734782727186 / 2.)
            goal.pose.orientation.w = math.cos(1.0743734782727186 / 2.)
        if complete and mode == 'DOCK':
            goal.pose.position.x, goal.pose.position.y = 34.181480407714844, 34.183624267578125
            goal.pose.orientation.z = math.sin(1.0056470491373672 / 2.)
            goal.pose.orientation.w = math.cos(1.0056470491373672 / 2.)
        until(lambda: peer.count_subscribers(prefix + '/autonomy/goal_pose') > 0)
        deadline = monotonic() + 10.
        while monotonic() < deadline and states[-1].waypoint_count != 1:
            berthing_goal_pub.publish(goal)
            rclpy.spin_once(peer, timeout_sec=.02)
        assert states[-1].waypoint_count == 1
        request('resume')
        until(lambda: paths and paths[-1].poses and nonzero
              and math.hypot(pose[0] - initial[0], pose[1] - initial[1]) > .1)
        assert any(s.get('state') == 'TRACKING' for s in statuses)
        assert all(s['arbiter']['state'] != 'FAULT' for s in bridges if s.get('arbiter'))
        if input_delay:
            assert pretracking_sources and set(pretracking_sources) == {'stop'}
            assert any('azimuth joint states' in s.get('reason', '') for s in statuses)
        if complete:
            until(lambda: states[-1].phase == 'COMPLETED', timeout=65.)
            if mode == 'DOCK':
                assert math.hypot(pose[0]-goal.pose.position.x,
                                  pose[1]-goal.pose.position.y) <= .3
            else:
                # Single-stage undocking only reverses to the berth-exit staging
                # pose; the requested final target is not driven to.
                stage = statuses[-1].get('stage_goal') or {}
                assert stage, statuses[-1]
                assert statuses[-1]['mission_stage'] == 'reverse_exit'
                assert math.hypot(pose[0]-stage['x'], pose[1]-stage['y']) <= .3
                assert abs(pose[2]-stage['yaw']) <= .15
            assert math.hypot(pose[3], pose[4]) <= .05 and abs(pose[5]) <= .05
            assert statuses[-1]['state'] in ('DOCKED', 'UNDOCKED')
        else:
            request('pause')
        until(lambda: all(abs(value) < 1.e-6 for value in commands))
        print(mode, 'input delay=', input_delay, 'long route=', long_route,
              'planned poses=', len(paths[-1].poses), 'displacement=',
              math.hypot(pose[0] - initial[0], pose[1] - initial[1]))
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL); process.wait()
        peer.destroy_timer(timer)
        peer.destroy_node()
        rclpy.shutdown()
        log.close()
