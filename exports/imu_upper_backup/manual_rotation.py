"""Human-paced rotation capture: quiet baseline, explicit finish, quiet tail."""
from collections import deque
import math
import statistics

from evaluation import percentile, rpy, valid, wrap


class ManualRotation:
    def __init__(self, warmup_s=5.0, settle_s=2.0):
        self.warmup_s = warmup_s
        self.settle_s = settle_s
        self.phase = 'preparing'
        self.window = deque()
        self.baseline_start_s = None
        self.reference = None
        self.last_yaw = None
        self.unwrapped_yaw = 0.0
        self.progress_deg = 0.0
        self.last_elapsed = 0.0
        self.finish_request_s = None

    def request_finish(self):
        if self.phase != 'turning':
            return False
        self.phase = 'settling'
        self.finish_request_s = self.last_elapsed
        self.window.clear()
        return True

    def update(self, row, elapsed):
        self.last_elapsed = elapsed
        if not valid(row):
            self.window.clear()
            return None
        yaw = rpy(row)[2]
        if self.last_yaw is None:
            self.unwrapped_yaw = yaw
        else:
            self.unwrapped_yaw += wrap(yaw-self.last_yaw)
        self.last_yaw = yaw
        gyro = math.degrees(math.hypot(*(row[k] for k in ('gx', 'gy', 'gz'))))
        self.window.append((elapsed, self.unwrapped_yaw, gyro))
        while self.window and elapsed-self.window[0][0] > self.settle_s:
            self.window.popleft()
        quiet = (len(self.window) >= 20 and
                 self.window[-1][0]-self.window[0][0] >= .95*self.settle_s and
                 all(0 < b[0]-a[0] <= .1 for a, b in zip(self.window, list(self.window)[1:])) and
                 statistics.stdev(value[1] for value in self.window) < .5 and
                 max(value[2] for value in self.window) < 3)
        if self.phase == 'preparing' and elapsed >= self.warmup_s+self.settle_s and quiet:
            self.baseline_start_s = self.window[0][0]
            self.reference = statistics.mean(value[1] for value in self.window)
            self.phase = 'turning'
            return 'ready'
        if self.reference is not None:
            self.progress_deg = self.unwrapped_yaw-self.reference
        if self.phase == 'settling' and quiet and elapsed-self.finish_request_s >= self.settle_s:
            self.phase = 'done'
            return 'done'
        return None
