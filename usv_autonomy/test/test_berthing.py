"""Fault-oriented berthing adapter checks without a running ROS graph."""
from concurrent.futures import Future
from types import SimpleNamespace as NS
import copy
import sys

import pytest
from usv_autonomy.berthing import BerthingExecutor, stopped_status
from usv_autonomy.lifecycle import Coordinator, FAILURE, SUCCESS, RUNNING
from usv_autonomy.store import Store


def idle(mode='DOCK', task='berth'):
    return dict(task_id=task, goal_active=False, requested_source='stop',
        inputs_ready=True, lifecycle_active=True, arbiter=dict(zero=True),
        **{'docking_status' if mode == 'DOCK' else 'undocking_status': dict(run_active=False)})


@pytest.mark.parametrize('mode', ['DOCK', 'UNDOCK'])
def test_exit_requires_matching_task_algorithm_exit_and_zero(mode):
    data = idle(mode)
    assert stopped_status(data, mode, 'berth')
    for field, value in [('task_id', 'old-task'), ('goal_active', True),
                         ('requested_source', 'dock'), ('arbiter', {'zero': False}),
                         ('inputs_ready', False)]:
        bad = copy.deepcopy(data)
        bad[field] = value
        assert not stopped_status(bad, mode, 'berth')
    data['docking_status' if mode == 'DOCK' else 'undocking_status']['run_active'] = True
    assert not stopped_status(data, mode, 'berth')


@pytest.fixture
def adapter(tmp_path, monkeypatch):
    c = Coordinator(Store(tmp_path / 'tasks.db'), lambda: 0.)
    c.blockers.clear()
    c.set_authority(True)
    c.producer_update('', '', 0, False, 'producer')
    c.acknowledge_gate(c.boot, c.permit_revision, False)
    goal = dict(frame='map', position=[1., 2., 0.], orientation=[0., 0., 0., 1.])
    c.berthing_admission = lambda mode, spec: ''
    assert c.manage('start', 'berth', dict(mode='DOCK', goals=[goal]), 'start')[0]
    sent, finished = Future(), Future()
    handle = NS(accepted=True, get_result_async=lambda: finished, cancels=0)
    def cancel():
        handle.cancels += 1
        return Future()
    handle.cancel_goal_async = cancel
    requests = []
    def send(request, **kwargs):
        requests.append(request)
        return sent
    executor = BerthingExecutor.__new__(BerthingExecutor)
    executor.core = c
    executor.node = NS(get_clock=lambda: NS(now=lambda: NS(to_msg=lambda: 'now')),
                       get_logger=lambda: NS(info=lambda message: None))
    executor.timeout = 300.
    executor.types = {mode: NS(Goal=NS) for mode in ('DOCK', 'UNDOCK')}
    executor.clients = {mode: NS(server_is_ready=lambda: True, send_goal_async=send)
                        for mode in executor.types}
    from time import monotonic
    executor.status = {mode: (idle(mode), monotonic()) for mode in executor.types}
    executor.operation, executor.result = None, None
    monkeypatch.setitem(sys.modules, 'usv_autonomy.ros_helpers',
        NS(pose_message=lambda data: NS(header=NS(), data=data)))
    monkeypatch.setitem(sys.modules, 'action_msgs.msg', NS(GoalStatus=NS(STATUS_SUCCEEDED=4)))
    yield executor, c, sent, finished, handle, requests
    c.store.close()


@pytest.mark.parametrize('mode', ['DOCK', 'UNDOCK'])
@pytest.mark.parametrize('success', [True, False])
def test_result_and_post_terminal_exit_are_both_required(adapter, mode, success):
    executor, c, sent, finished, handle, requests = adapter
    c.task['spec']['mode'] = mode
    assert executor.execute(mode) == RUNNING
    assert requests[0].task_id == c.execution
    assert requests[0].target_pose.data == c.task['spec']['goals'][0]
    sent.set_result(handle)
    # Idle heartbeat before terminal is insufficient.
    import json
    executor.observe(mode, NS(data=json.dumps(idle(mode, executor.operation['task_id']))))
    assert c.records
    finished.set_result(NS(status=4, result=NS(success=success, code=0, message='done')))
    assert c.outer_terminal and c.records
    assert executor.execute(mode) == RUNNING
    executor.observe(mode, NS(data=json.dumps(idle(mode, executor.operation['task_id']))))
    assert not c.records
    assert executor.execute(mode) == (SUCCESS if success else FAILURE)
    assert executor.feedback['message'] == 'done'


def test_pause_during_goal_send_cancels_late_acceptance_and_waits_for_terminal(adapter):
    executor, c, sent, finished, handle, _ = adapter
    executor.execute('DOCK')
    c.stop(cause='pause')
    executor.cancel()
    assert c.outer_pending and c.records
    sent.set_result(handle)
    assert handle.cancels == 1
    executor.cancel()
    assert handle.cancels == 1
    assert not c.quiet()
    finished.set_result(NS(status=5, result=NS(success=False, code=11, message='canceled')))
    assert c.records  # Cancel response and terminal still do not prove loop exit.


def test_goal_rejection_releases_only_its_record(adapter):
    executor, c, sent, _, _, _ = adapter
    executor.execute('DOCK')
    sent.set_result(NS(accepted=False))
    assert c.outer_terminal and not c.outer_pending and not c.records
    assert executor.execute('DOCK') == FAILURE


def test_admission_requires_server_and_fresh_active_inputs(adapter):
    executor, _, _, _, _, _ = adapter
    assert not executor.admission('DOCK', {})
    executor.status['DOCK'] = (idle(), float('-inf'))
    assert 'stale' in executor.admission('DOCK', {})
    executor.clients.pop('DOCK')
    assert 'unavailable' in executor.admission('DOCK', {})


@pytest.mark.parametrize('command,goals,loop', [
    ('start', [], False), ('switch', [{}, {}], False), ('switch', None, True)])
def test_invalid_berthing_does_not_replace_active_task(adapter, command, goals, loop):
    executor, c, _, _, _, _ = adapter
    previous = c.task
    spec = dict(mode='UNDOCK', goals=goals if goals is not None else previous['spec']['goals'], loop=loop)
    assert c.manage(command, 'invalid', spec, 'invalid')[1] == 400
    assert c.task is previous


def test_success_status_with_backend_error_is_failure(adapter):
    executor, _, sent, finished, handle, _ = adapter
    executor.execute('DOCK')
    sent.set_result(handle)
    finished.set_result(NS(status=4, result=NS(success=True, code=9, message='timeout')))
    import json
    executor.observe('DOCK', NS(data=json.dumps(idle(task=executor.operation['task_id']))))
    assert executor.execute('DOCK') == FAILURE


def test_lost_status_revokes_execution_and_cancels(adapter):
    executor, c, sent, _, handle, _ = adapter
    executor.execute('DOCK')
    sent.set_result(handle)
    executor.status['DOCK'] = (idle(), float('-inf'))
    executor.tick()
    assert c.frozen and c.blockers['execution_failed']
    assert handle.cancels == 1 and c.records


@pytest.mark.parametrize('mode', ['DOCK', 'UNDOCK'])
def test_existing_berthing_task_spec_maps_to_action_target(mode):
    pytest.importorskip('rclpy')
    from usv_autonomy.mission_node import Mission
    from usv_interfaces.msg import BerthingTaskOptions, HoldTaskOptions
    options = BerthingTaskOptions()
    options.operation = mode
    options.dock_id = 'pier-2'
    options.dock_pose.header.frame_id = 'map'
    options.dock_pose.pose.orientation.w = 1.
    options.dock_pose.pose.position.x = 12.
    mission = NS(frame='map', survey_defaults={})
    spec = Mission.specification(mission, 'BERTHING', [], HoldTaskOptions(), options)
    assert spec['mode'] == mode and spec['berth_id'] == 'pier-2'
    assert spec['goals'][0]['position'][0] == 12.
    options.executor_plugin = 'unknown'
    with pytest.raises(ValueError, match='not supported'):
        Mission.specification(mission, 'BERTHING', [], HoldTaskOptions(), options)


def test_feedback_is_scoped_and_frozen_execution_cannot_update_progress(adapter):
    executor, c, _, _, _, _ = adapter
    executor.execute('DOCK')
    op = executor.operation
    feedback = NS(feedback=NS(progress_percent=45., phase='DOCKING', status_text='approach', error_code=0))
    executor.on_feedback({}, feedback)
    assert not executor.feedback
    executor.on_feedback(op, feedback)
    assert executor.feedback['progress'] == 45.
    c.stop()
    feedback.feedback.progress_percent = 90.
    executor.on_feedback(op, feedback)
    assert executor.feedback['progress'] == 45.


@pytest.mark.parametrize('package,mode,source_key', [
    ('usv_docking', 'dock', 'dock_source_timeout'),
    ('usv_undocking', 'undock', 'undock_source_timeout'),
])
def test_simulated_berthing_timeouts_cover_slow_simulation_clock(package, mode, source_key):
    pytest.importorskip('ament_index_python')
    from usv_autonomy.berthing_launch import backend_parameters
    _, _, algorithm, arbiter, orchestrator, _ = backend_parameters(package, 'usv_1', True)
    # Controllers publish on the sim clock at 10 Hz; wall-clock watchdogs must
    # tolerate a low real-time factor instead of faulting mid-tracking.
    assert arbiter[source_key] >= 5.0
    assert arbiter['brake_source_timeout'] >= 5.0
    assert arbiter['switch_timeout'] >= 5.0
    assert orchestrator['handoff_timeout_sec'] >= 20.0
    assert orchestrator['input_timeout_sec'] >= 2.0
    assert algorithm['maximum_odom_age'] >= 2.0
    assert algorithm['maximum_joint_state_age'] >= 2.0
    # Real-vessel defaults must remain unchanged.
    _, _, real_algorithm, real_arbiter, real_orchestrator, _ = backend_parameters(
        package, 'usv_1', False)
    assert real_arbiter[source_key] == 1.0
    assert real_arbiter['switch_timeout'] == 1.0
    assert real_orchestrator['input_timeout_sec'] == 0.5
    assert real_orchestrator['handoff_timeout_sec'] == 5.0
    assert real_algorithm['maximum_odom_age'] <= 1.5


@pytest.mark.parametrize('mode', ['DOCK', 'UNDOCK'])
def test_supervisory_rules_do_not_cancel_berthing_execution(adapter, mode):
    executor, c, sent, _, handle, _ = adapter
    c.task['spec']['mode'] = mode
    assert executor.execute(mode) == RUNNING
    sent.set_result(handle)
    # A stale/unknown COLREGS sample is navigation supervision, not a berthing
    # safety stop. It must not quiesce the BT and cancel the precision run.
    c.set_blocker('rules_unknown', True)
    c.set_blocker('planner_switch', True)
    assert 'rules_unknown' not in c.blockers and 'planner_switch' not in c.blockers
    assert c.runnable() and not c.frozen and handle.cancels == 0
    # Execution-relevant safety loss still revokes output immediately.
    c.set_blocker('position', True)
    assert c.frozen and c.cancel_scope == 'EXECUTION'


@pytest.mark.parametrize('mode', ['DOCK', 'UNDOCK'])
def test_remote_panel_switch_selects_mode_and_goal_then_resumes(adapter, mode):
    executor, c, _, _, _, requests = adapter
    # Remote bt_v2 panel sends switch DOCK/UNDOCK with no goals.
    assert c.manage('switch', 'remote-panel', dict(mode=mode, goals=[]), 'select')[0]
    c.tick()
    assert c.task['id'] == 'remote-panel'
    assert c.task['spec']['mode'] == mode
    assert c.task['intent'] == 'PAUSE' and not c.task['spec']['goals']
    assert not c.runnable() and not requests and not executor.operation
    assert c.manage('resume', request_id='no-target')[1] == 409
    target = dict(frame='map', position=[8., 0., 0.], orientation=[0., 0., 0., 1.])
    assert c.set_berthing_target(target)[0]
    assert c.task['spec']['goals'] == [target]
    assert c.manage('resume', 'remote-panel', request_id='resume')[0]
    c.tick()
    assert c.task['intent'] == 'RUN'
    assert c.task['spec']['goals'] == [target]
