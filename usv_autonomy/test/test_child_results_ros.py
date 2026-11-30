"""Real action protocol: late acceptance without a BT acceptance callback."""
from time import monotonic
from types import SimpleNamespace

import rclpy
from nav2_msgs.action import FollowPath
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future

from usv_autonomy.child_results import ChildResults
from usv_autonomy.lifecycle import Coordinator
from usv_autonomy.store import Store


def test_registered_goal_is_cancelled_after_late_acceptance_without_bt(tmp_path):
    rclpy.init()
    node = Node('late_goal_protocol_test', namespace='/late_goal_protocol')
    group = ReentrantCallbackGroup()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    store = Store(tmp_path / 'task.db')
    core = Coordinator(store, monotonic)
    core.execution, core.attempt, core.epoch = 'execution', 'attempt', 1
    key = 'follow_path:registered-before-send'
    core.records[key] = ('execution', 'attempt', 1, monotonic())
    watcher = ChildResults(node, core)
    received = []

    async def delay(interval):
        future = Future()
        timer = node.create_timer(interval,
            lambda: future.set_result(True) if not future.done() else None,
            callback_group=group)
        try:
            await future
        finally:
            node.destroy_timer(timer)

    async def accept(goal):
        await delay(.7)  # Later than both the BT deadline and the first cancel.
        return GoalResponse.ACCEPT

    async def execute(handle):
        received.append(bytes(handle.goal_id.uuid))
        while not handle.is_cancel_requested:
            await delay(.02)
        handle.canceled()
        return FollowPath.Result()

    server = ActionServer(node, FollowPath, 'follow_path', execute,
        goal_callback=accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
        callback_group=group)
    sender = node.create_client(FollowPath.Impl.SendGoalService, 'follow_path/_action/send_goal')

    def until(predicate):
        end = monotonic() + 8.
        while monotonic() < end:
            executor.spin_once(timeout_sec=.01)
            watcher.tick()
            if predicate():
                return
        raise AssertionError('late goal cleanup timed out: ' + repr(core.exit_obstacles()))

    try:
        until(lambda: sender.service_is_ready()
              and watcher.clients['follow_path'].service_is_ready()
              and watcher.cancel_clients['follow_path'].service_is_ready())
        uuid = bytes(range(1, 17))
        watcher.watch(SimpleNamespace(key=key, goal_id=uuid.hex(),
            execution_id='execution', attempt_id='attempt', epoch=1))
        # Query before SendGoal exists: UNKNOWN must not discard the observer.
        until(lambda: watcher.pending[key]['unknown_reported'])
        assert key in core.records
        request = FollowPath.Impl.SendGoalService.Request()
        request.goal_id.uuid = list(uuid)
        # Deliberately do not use the SendGoal reply to notify the watcher.
        sender.call_async(request)
        until(lambda: key not in core.records)
        assert received == [uuid]
        assert not watcher.pending
        assert not core.quiet()  # Still no producer-idle or gate-revocation ACK.
    finally:
        server.destroy()
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown()
        store.close()
        rclpy.shutdown()
