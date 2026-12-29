"""Single-use, expiring authorization for the MINIMAL bootstrap.

Owned by the Bringup Manager (one ROS executor). Boot arming is admitted separately.
"""
import time
import uuid


class BootstrapGate:
    def __init__(self, clock=time.monotonic, ttl_s=120.0):
        self.clock, self.ttl_s = clock, ttl_s
        self.state, self.arm_id, self.deadline = "DISARMED", "none", None
        self.origin = "NONE"

    def snapshot(self):
        if self.state == "ARMED" and self.clock() >= self.deadline:
            self.state = "EXPIRED"
        return self.state, self.arm_id

    def arm(self, idle, *, origin="OPERATOR", ttl_s=None):
        self.snapshot()
        if not idle or self.state == "ARMED":
            return False
        self.state, self.arm_id = "ARMED", uuid.uuid4().hex
        self.origin = origin
        self.deadline = self.clock() + (self.ttl_s if ttl_s is None else ttl_s)
        return True

    def cancel(self):
        self.snapshot()
        if self.state == "ARMED":
            self.state = "CANCELED"

    def consume(self, arm_id, idle):
        self.snapshot()
        if self.state != "ARMED" or self.arm_id != arm_id:
            return False
        # Consume BEFORE starting any process, including if start later fails.
        self.state = "CONSUMED" if idle else "CANCELED"
        return bool(idle)
