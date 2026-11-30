"""Stand-on follows a scoped, immutable approved route, never a blanked costmap."""
import copy
from time import monotonic

import pytest
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from usv_autonomy.stand_on_path import StandOnRoute


@pytest.fixture
def route():
    now = [0.]
    keeper = StandOnRoute(lambda: now[0], 'map')
    task = dict(id='route', index=0, lap=0, spec=dict(
        mode='NAVIGATION', policy='REQUIRED',
        goals=[dict(frame='map', position=[10., 0., 0.], orientation=[0., 0., 0., 1.])]))
    path = Path()
    path.header.frame_id = 'map'
    for x in range(11):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(x)
        pose.pose.orientation.w = 1.
        path.poses.append(pose)
    return keeper, task, path, now


def test_reference_keeps_geometry_even_if_new_plans_or_callers_mutate(route):
    keeper, task, path, _ = route
    expected = copy.deepcopy(path)
    assert keeper.observe(path, task, 'execution')
    assert keeper.enter(task, 'execution', bytes(range(16)))
    path.poses[3].pose.position.y = 100.
    assert keeper.observe(path, task, 'execution')
    assert keeper.get(task) == expected
    fetched = keeper.get(task)
    fetched.poses.clear()
    assert keeper.get(task) == expected
    assert keeper.get(task, target=bytes(range(1, 17))) is None


@pytest.mark.parametrize('change', ['task', 'lap', 'leg', 'goal', 'mode'])
def test_reference_cannot_cross_task_lap_leg_goal_or_mode(route, change):
    keeper, task, path, _ = route
    keeper.observe(path, task, 'execution')
    assert keeper.enter(task, 'execution', bytes(range(16)))
    if change == 'task':
        task['id'] = 'other'
    elif change == 'lap':
        task['lap'] += 1
    elif change == 'leg':
        task['index'] += 1
    elif change == 'goal':
        task['spec']['goals'][0]['position'][0] += 1.
    else:
        task['spec']['mode'] = 'HOLD'
    assert keeper.get(task) is None


@pytest.mark.parametrize('failure', ['missing', 'stale', 'execution', 'zero_target', 'bad_target'])
def test_missing_or_unscoped_reference_is_refused(route, failure):
    keeper, task, path, now = route
    if failure != 'missing':
        keeper.observe(path, task, 'execution')
    if failure == 'stale':
        now[0] = 10.1
    execution = 'other' if failure == 'execution' else 'execution'
    target = bytes(16) if failure == 'zero_target' else (
        b'x' if failure == 'bad_target' else bytes(range(16)))
    assert not keeper.enter(task, execution, target)
    assert keeper.get(task) is None


@pytest.mark.parametrize('invalid', ['empty', 'frame', 'pose_frame', 'nan', 'quaternion', 'endpoint'])
def test_invalid_path_is_never_captured(route, invalid):
    keeper, task, path, _ = route
    if invalid == 'empty':
        path.poses.clear()
    elif invalid == 'frame':
        path.header.frame_id = 'odom'
    elif invalid == 'pose_frame':
        path.poses[0].header.frame_id = 'odom'
    elif invalid == 'nan':
        path.poses[3].pose.position.x = float('nan')
    elif invalid == 'quaternion':
        path.poses[3].pose.orientation.w = 0.
    else:
        path.poses[-1].pose.position.x = 100.
    assert not keeper.observe(path, task, 'execution')
    assert not keeper.enter(task, 'execution', bytes(range(16)))


def test_via_passed_points_preserve_reference_but_new_lap_does_not(route):
    keeper, task, path, _ = route
    task['spec']['policy'] = 'VIA'
    task['spec']['goals'].insert(0, dict(frame='map', position=[5., 0., 0.],
                                      orientation=[0., 0., 0., 1.]))
    keeper.observe(path, task, 'execution')
    assert keeper.enter(task, 'execution', bytes(range(16)))
    task['index'] = 1
    trimmed = keeper.get(task, (8., 0., 0.))
    assert trimmed.poses == path.poses[7:]
    assert keeper.get(task).poses == path.poses
    task['lap'] = 1
    assert keeper.get(task) is None


def test_same_encounter_can_retry_but_new_target_cannot_reuse_old_reference(route):
    keeper, task, path, now = route
    keeper.observe(path, task, 'execution')
    assert keeper.enter(task, 'execution', bytes(range(16)))
    now[0] = 100.
    assert keeper.enter(task, 'retry-execution', bytes(range(16)))
    assert not keeper.enter(task, 'retry-execution', bytes(range(1, 17)))
    assert keeper.get(task) is None


def test_mission_service_rejects_missing_reference_and_stale_identity(tmp_path):
    import rclpy
    from usv_interfaces.srv import GetStandOnPath
    from usv_autonomy.mission_node import Mission
    rclpy.init(args=['--ros-args', '-p', 'database:=' + str(tmp_path / 'tasks.db')])
    node = Mission()
    try:
        c = node.core
        c.task = c.new_task('route', dict(mode='NAVIGATION', hold={},
            goals=[dict(frame='map', position=[10., 0., 0.], orientation=[0., 0., 0., 1.])]))
        c.blockers.clear()
        c.authority, c.permitted, c.frozen = True, True, False
        c.execution, c.attempt, c.epoch = 'execution', 'attempt', 3
        node.active_stand_on = node.desired_stand_on = node.rules_valid = True
        node.rules_time = monotonic()
        request = GetStandOnPath.Request(execution_id='execution', attempt_id='attempt', epoch=3)
        for field, value in [('execution_id', 'wrong'), ('attempt_id', 'wrong'), ('epoch', 2)]:
            stale = copy.deepcopy(request)
            setattr(stale, field, value)
            response = node.get_stand_on_path(stale, GetStandOnPath.Response())
            assert not response.accepted and c.permitted  # No stale-caller side effects.
        node.rules_time = float('-inf')
        response = node.get_stand_on_path(request, GetStandOnPath.Response())
        assert not response.accepted and c.permitted
        node.rules_time = monotonic()
        response = node.get_stand_on_path(request, GetStandOnPath.Response())
        assert not response.accepted and not c.permitted
        assert c.blockers['stand_on_reference'] and not c.runnable()
    finally:
        node.store.close()
        node.destroy_node()
        rclpy.shutdown()


def test_target_replacement_quiesces_even_if_stand_on_boolean_stays_true(tmp_path, route):
    import rclpy
    from usv_interfaces.msg import MaritimeRuleDecision
    from usv_autonomy.mission_node import Mission
    rclpy.init(args=['--ros-args', '-p', 'database:=' + str(tmp_path / 'tasks.db'),
                    '-p', 'left_crossing_stand_on:=true'])
    node = Mission()
    try:
        _, task, path, _ = route
        c = node.core
        c.task = c.new_task(task['id'], task['spec'])
        c.blockers.clear()
        c.authority, c.permitted, c.frozen = True, True, False
        c.execution, c.attempt, c.epoch = 'execution', 'attempt', 1
        assert node.stand_on_route.observe(path, c.task, c.execution)
        msg = MaritimeRuleDecision()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.valid = msg.stand_on = True
        msg.target_id.uuid = [1] + [0] * 15
        node.rules(msg)
        assert not c.permitted and node.stand_on_route.get(c.task) is not None
        # Emulate completed policy-switch cleanup/new stand-on execution.
        c.set_blocker('planner_switch', False)
        c.execution = 'stand-on-execution'
        c.permitted, c.frozen, node.active_stand_on = True, False, True
        msg.target_id.uuid = [2] + [0] * 15
        msg.header.stamp = node.get_clock().now().to_msg()
        node.rules(msg)
        assert node.desired_stand_on and c.blockers['planner_switch']
        assert not c.permitted and c.frozen and node.stand_on_route.get(c.task) is None
    finally:
        node.store.close()
        node.destroy_node()
        rclpy.shutdown()
