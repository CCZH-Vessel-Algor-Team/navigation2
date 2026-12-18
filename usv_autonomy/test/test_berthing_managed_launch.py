"""Real orchestrators become admissible without owning final thruster topics."""
import json
import os
import signal
import subprocess
from time import monotonic

import pytest
rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from usv_interfaces.msg import ExecutionEvidence
from usv_interfaces.srv import ManageMission
from usv_docking.action import Dock
from usv_undocking.action import Undock
from rclpy.action import ActionClient


def test_managed_launch_exposes_both_actions_and_accepts_map_target(tmp_path):
    log = (tmp_path / 'launch.log').open('w+')
    params = tmp_path / 'params.yaml'
    params.write_text('/**:\n  ros__parameters:\n    survey.journal_root: ' + str(tmp_path / 'journal') + '\n')
    process = subprocess.Popen(['ros2', 'launch', 'usv_autonomy', 'autonomy.launch.py',
        'namespace:=berthing_smoke', 'launch_nav2:=false', 'launch_berthing:=true',
        'simulation_backend:=true', 'authority_adapter:=false',
        'database:=' + str(tmp_path / 'tasks.db'), 'autonomy_params:=' + str(params)],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    peer = Node('berthing_smoke_observer', cli_args=['--ros-args',
        '-r', '/tf:=/berthing_smoke/tf', '-r', '/tf_static:=/berthing_smoke/tf_static'])
    tf = TransformBroadcaster(peer)
    odom = peer.create_publisher(Odometry, '/berthing_smoke/odom', 10)
    producer = peer.create_publisher(ExecutionEvidence, '/berthing_smoke/autonomy/producer', 10)
    statuses = {}
    subscriptions = []
    for mode, topic in [('DOCK', 'docking'), ('UNDOCK', 'undocking')]:
        subscriptions.append(peer.create_subscription(String,
            '/berthing_smoke/' + topic + '_bridge/status',
            lambda msg, key=mode: statuses.update({key: json.loads(msg.data)}), 10))
    dock = ActionClient(peer, Dock, '/berthing_smoke/dock')
    undock = ActionClient(peer, Undock, '/berthing_smoke/undock')
    manage = peer.create_client(ManageMission, '/berthing_smoke/autonomy/manage')
    from usv_interfaces.msg import AutonomyState
    states = []
    peer.create_subscription(AutonomyState, '/berthing_smoke/autonomy/state', states.append, 10)
    def inputs():
        stamp = peer.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id = stamp, 'map'
        transform.child_frame_id = 'berthing_smoke/base_link'
        transform.transform.rotation.w = 1.
        tf.sendTransform(transform)
        sample = Odometry()
        sample.header.stamp, sample.header.frame_id = stamp, 'map'
        sample.child_frame_id = transform.child_frame_id
        sample.pose.pose.orientation.w = 1.
        odom.publish(sample)
        # Navigation is stopped: its fresh exit heartbeat permits mode handoff.
        evidence = ExecutionEvidence()
        evidence.header.stamp = stamp
        evidence.role, evidence.boot_id = 'controller', 'smoke-idle-controller'
        evidence.active = False
        producer.publish(evidence)
    timer = peer.create_timer(.05, inputs)
    def until(predicate):
        deadline = monotonic() + 25.
        while monotonic() < deadline:
            rclpy.spin_once(peer, timeout_sec=.05)
            if predicate():
                return
        log.flush(); log.seek(0)
        pytest.fail(log.read()[-16000:])
    try:
        until(lambda: len(statuses) == 2 and states and manage.service_is_ready()
              and dock.server_is_ready() and undock.server_is_ready()
              and all(s.get('lifecycle_active') and s.get('inputs_ready') for s in statuses.values()))
        # Backend arbiters cannot compete with the navigation bridge for actuators.
        for side in ('left', 'right'):
            for channel in ('thrust', 'pos'):
                assert not peer.get_publishers_info_by_topic('/berthing_smoke/thrusters/' + side + '/' + channel)
        from geometry_msgs.msg import PoseStamped
        target = PoseStamped()
        target.header.frame_id = 'map'; target.pose.orientation.w = 1.
        target.pose.position.x = 3.
        for mode in ('DOCK', 'UNDOCK'):
            request = ManageMission.Request()
            request.command, request.mode = 'switch', mode
            request.task_id = 'smoke-' + mode.lower()
            request.request_id = request.task_id + '-switch'
            request.expected_boot_id = states[-1].boot_id
            request.goals = [target]
            future = manage.call_async(request)
            until(future.done)
            assert future.result().accepted and future.result().code == 202, future.result().reason
            until(lambda: states[-1].mode == mode and states[-1].task_id == request.task_id)
        # No authority/safety lease exists in this test, so no goal may execute.
        assert all(not s['goal_active'] for s in statuses.values())
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        peer.destroy_timer(timer)
        peer.destroy_node()
        rclpy.shutdown()
        log.close()
