"""Dock/Undock action adapter for the task BT (single event-loop writer).

The orchestrator owns planning, handoff and settling. Its action terminal AND a
subsequent idle/zero status are required before retiring the execution record.
"""
import json
import math
from time import monotonic

from .lifecycle import FAILURE, SUCCESS, RUNNING


def stopped_status(data, mode, task_id):
    algorithm = data.get('docking_status' if mode == 'DOCK' else 'undocking_status')
    arbiter = data.get('arbiter') or {}
    return (data.get('task_id') == task_id and data.get('goal_active') is False
            and data.get('requested_source') == 'stop' and arbiter.get('zero') is True
            and data.get('inputs_ready') is True
            and isinstance(algorithm, dict) and algorithm.get('run_active') is False)


class BerthingExecutor:
    def __init__(self, node):
        from rclpy.action import ActionClient
        from std_msgs.msg import String
        self.node, self.core = node, node.core
        self.timeout = node.declare_parameter('berthing_timeout', 300.0).value
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('berthing_timeout must be finite and positive')
        self.types, self.clients, self.status = {}, {}, {}
        self.operation = None
        self.result = None
        self.feedback = {}
        self.subscriptions = []
        # Existing navigation installations remain usable before these optional
        # packages have been built. Admission explicitly reports unavailable.
        try:
            from usv_docking.action import Dock
            from usv_undocking.action import Undock
        except ImportError:
            node.get_logger().warning('Build usv_docking and usv_undocking to enable DOCK/UNDOCK')
            return
        self.types = {'DOCK': Dock, 'UNDOCK': Undock}
        for mode, action in self.types.items():
            name = node.declare_parameter(mode.lower() + '_action', mode.lower()).value
            topic = node.declare_parameter(mode.lower() + '_status_topic',
                'docking_bridge/status' if mode == 'DOCK' else 'undocking_bridge/status').value
            self.clients[mode] = ActionClient(node, action, name)
            self.subscriptions.append(node.create_subscription(String, topic,
                lambda msg, m=mode: self.observe(m, msg), 10))

    def admission(self, mode, spec):
        client = self.clients.get(mode)
        if client is None:
            return 'berthing action interfaces unavailable; build usv_docking/usv_undocking'
        if not client.server_is_ready():
            return mode + ' Action server unavailable'
        observed = self.status.get(mode)
        if not observed or monotonic() - observed[1] > 1.0:
            return mode + ' orchestrator status missing or stale'
        data = observed[0]
        if not data.get('lifecycle_active') or not data.get('inputs_ready'):
            return mode + ' orchestrator not ready: ' + str(data.get('inputs_reason', 'inactive lifecycle'))
        algorithm = data.get('docking_status' if mode == 'DOCK' else 'undocking_status')
        if not isinstance(algorithm, dict):
            return mode + ' algorithm status missing; check autonomous node startup'
        return ''

    def observe(self, mode, msg):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if not isinstance(data, dict):
            return
        self.status[mode] = (data, monotonic())
        op = self.operation
        if (op and op['mode'] == mode and op['terminal']
                and stopped_status(data, mode, op['task_id'])):
            self.core.records.pop(op['key'], None)
            op['idle'] = True

    def execute(self, mode):
        from .ros_helpers import pose_message
        c, task = self.core, self.core.task
        previous = c.execution
        status = c.activate()
        if status != SUCCESS:
            return status
        if previous != c.execution:
            self.operation, self.result = None, None
        if self.operation:
            if not self.operation['idle']:
                return RUNNING
            return SUCCESS if self.result == 'SUCCEEDED' else FAILURE
        denial = self.admission(mode, task['spec'])
        if denial:
            c.reason = denial
            return FAILURE
        goal = self.types[mode].Goal()
        goal.task_id = c.execution  # Unique on every pause/resume; final output rejects stale runs.
        goal.target_pose = pose_message(task['spec']['goals'][0])
        goal.target_pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.berth_id = task['spec'].get('berth_id', '')
        goal.timeout_sec = self.timeout
        execution = c.execution
        # Use the existing permit protocol before the backend can request thrust.
        c.outer_terminal = False
        begun = c.navigation_control('begin', execution, c.attempt, c.epoch)
        if begun != SUCCESS:
            c.outer_terminal = True
            return begun
        op = dict(mode=mode, task_id=execution, business_task_id=task['id'], execution=execution,
                  key='berthing:' + execution, handle=None, terminal=False,
                  idle=False, cancel_sent=False, sent=monotonic())
        self.operation = op
        self.feedback = {}
        c.outer_pending, c.outer_terminal = True, False
        c.records[op['key']] = (execution, c.attempt, c.epoch, monotonic())
        try:
            future = self.clients[mode].send_goal_async(goal,
                feedback_callback=lambda msg: self.on_feedback(op, msg))
            future.add_done_callback(lambda f: self.accepted(op, f))
        except Exception as exc:
            self.uncertain(exc)
        return RUNNING

    def on_feedback(self, op, msg):
        if self.operation is not op or op['terminal'] or self.core.frozen:
            return
        feedback = msg.feedback
        percent = float(feedback.progress_percent)
        if not math.isfinite(percent):
            return
        self.feedback = dict(progress=max(0., min(100., percent)),
            phase=feedback.phase, message=feedback.status_text, code=int(feedback.error_code))

    def uncertain(self, exc):
        self.core.fault = 'uncertain berthing action state: ' + str(exc)
        self.core.stop(cause=self.core.fault)

    def accepted(self, op, future):
        try:
            handle = future.result()
            self.core.outer_pending = False
            self.core.audit('berthing_goal_response', dict(mode=op['mode'], accepted=handle.accepted))
            if not handle.accepted:
                self.core.outer_terminal = True
                op['terminal'] = op['idle'] = True  # No control loop was started.
                self.core.records.pop(op['key'], None)
                self.result = 'REJECTED'
                return
            op['handle'] = handle
            handle.get_result_async().add_done_callback(lambda f: self.finished(op, f))
            if self.core.frozen or op['execution'] != self.core.execution:
                self.cancel()
        except Exception as exc:
            self.uncertain(exc)

    def finished(self, op, future):
        from action_msgs.msg import GoalStatus
        try:
            wrapped = future.result()
            op['terminal'] = True
            self.core.outer_terminal = True
            self.result = ('SUCCEEDED' if wrapped.status == GoalStatus.STATUS_SUCCEEDED
                           and wrapped.result.success and wrapped.result.code == 0 else 'FAILED')
            self.feedback = dict(progress=100. if self.result == 'SUCCEEDED' else
                self.feedback.get('progress', 0.), phase=self.result,
                message=wrapped.result.message, code=int(wrapped.result.code))
            self.node.get_logger().info(f"{op['mode']} result code={wrapped.result.code}: {wrapped.result.message}")
            self.core.audit('berthing_terminal', dict(mode=op['mode'], status=wrapped.status,
                code=wrapped.result.code, message=wrapped.result.message))
            # A cached pre-result heartbeat must never prove producer exit.
            # observe() retires this record on the next matching idle heartbeat.
        except Exception as exc:
            self.uncertain(exc)

    def cancel(self):
        op = self.operation
        if op and op['handle'] and not op['terminal'] and not op['cancel_sent']:
            try:
                op['handle'].cancel_goal_async()
                op['cancel_sent'] = True
            except Exception as exc:
                self.uncertain(exc)

    def tick(self):
        op = self.operation
        if not op or op['idle']:
            return
        status = self.status.get(op['mode'])
        if (not status or monotonic() - status[1] > 1.0
                or monotonic() - op['sent'] > self.timeout + 5.0):
            self.core.set_blocker('execution_failed', True)
        if self.core.frozen:
            self.cancel()
