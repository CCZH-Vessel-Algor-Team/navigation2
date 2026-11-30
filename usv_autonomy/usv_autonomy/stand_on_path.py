"""Keep an approved route, not an obstacle-free copy of the public costmap."""
import copy
import math


class StandOnRoute:
    def __init__(self, clock, frame, max_age=10., goal_tolerance=1.5):
        self.clock, self.frame = clock, frame
        self.max_age, self.goal_tolerance = max_age, goal_tolerance
        if not math.isfinite(max_age) or max_age <= 0.:
            raise ValueError('stand_on_path_max_age must be finite and positive')
        self.cached = None
        self.frozen = None

    @staticmethod
    def key(task):
        if not task or task['spec']['mode'] != 'NAVIGATION':
            return None
        goals = task['spec'].get('goals', [])
        via = task['spec'].get('policy') == 'VIA'
        index = len(goals) - 1 if via else task['index']
        if not 0 <= index < len(goals):
            return None
        goal = goals[index]
        return (task['id'], task.get('lap', 0), 'VIA' if via else index,
                goal['frame'], tuple(goal['position']), tuple(goal['orientation']))

    def valid_path(self, path, key):
        if key is None or path.header.frame_id != self.frame or len(path.poses) < 2:
            return False
        for pose in path.poses:
            p, q = pose.pose.position, pose.pose.orientation
            if (pose.header.frame_id not in ('', self.frame)
                    or not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                    or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) > .02):
                return False
        end = path.poses[-1].pose.position
        return (key[3] == self.frame
                and math.hypot(end.x - key[4][0], end.y - key[4][1]) <= self.goal_tolerance)

    def observe(self, path, task, execution):
        key = self.key(task)
        if not execution or not self.valid_path(path, key):
            return False
        self.cached = (key, execution, self.clock(), copy.deepcopy(path))
        return True

    def enter(self, task, execution, target):
        key = self.key(task)
        target = bytes(target)
        if self.frozen and self.frozen[:2] == (key, target):
            return True  # Same encounter, including a safety stop/retry.
        self.frozen = None
        if (len(target) != 16 or not any(target) or not self.cached or self.cached[0] != key
                or self.cached[1] != execution
                or not 0. <= self.clock() - self.cached[2] <= self.max_age):
            return False
        self.frozen = (key, target, copy.deepcopy(self.cached[3]))
        return True

    def get(self, task, position=None, target=None):
        if (not self.frozen or self.frozen[0] != self.key(task)
                or (target is not None and bytes(target) != self.frozen[1])):
            return None
        path = copy.deepcopy(self.frozen[2])
        if position is not None:
            closest = min(range(len(path.poses)), key=lambda i:
                math.hypot(path.poses[i].pose.position.x - position[0],
                           path.poses[i].pose.position.y - position[1]))
            # Trim only a traversed prefix; never create a new segment/reroute.
            path.poses = path.poses[max(0, min(closest - 1, len(path.poses) - 2)):]
        return path

    def clear(self):
        self.frozen = None
