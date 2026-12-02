"""Software model of a Robotiq gripper's register behaviour, for tests without hardware.

Position byte: 0 = fully open, 255 = fully closed. status() advances the simulation by the real time elapsed.
Conservative model of what is NOT verified on the real device: after the link was down for more than 1 s the gripper
latches fault 9 until it is reset and activated again (the real device may clear it by itself).
"""
import time

from dsr_robotiq2f.driver import Status


class FakeHandE:
    def __init__(self, counts_per_s=500.0, object_at=None, activated=True):
        self.counts_per_s = counts_per_s
        self.object_at = object_at       # raw position where an object stops the fingers while closing (None = no object)
        self.link_up = True
        self.act, self.sta = (1, 3) if activated else (0, 0)
        self.gto, self.fault, self.obj = 0, 0, 3
        self.pos, self.pos_req, self.target, self.current = 3.0, 3, 3, 0
        self.writes, self.reconnects, self.stops = [], 0, 0
        self._t = time.monotonic()
        self._down_since = None
        self._activating_until = 0.0

    # --- driver interface -------------------------------------------------
    def connect(self):
        return self.link_up

    def close(self):
        pass

    def reconnect(self):
        self.reconnects += 1
        return self.link_up

    def status(self):
        now = time.monotonic()
        if not self.link_up:
            if self._down_since is None:
                self._down_since = now
            self._t = now
            raise IOError('Modbus read failed: no response (fake link down)')
        if self._down_since is not None and now - self._down_since > 1.0:
            self.fault = 9
        self._down_since = None
        self._advance(now)
        return Status(act=self.act, gto=self.gto, sta=self.sta, obj=self.obj, fault=self.fault,
                      pos_req=self.pos_req, pos=int(round(self.pos)), current=self.current)

    def reset(self):
        self._guard()
        self.act, self.sta, self.gto, self.fault = 0, 0, 0, 0
        self.writes.append(('reset',))

    def request_activate(self):
        self._guard()
        self.act, self.gto = 1, 0
        self.sta, self._activating_until = 1, time.monotonic() + 0.3
        self.target, self.pos_req = 3, 0
        self.writes.append(('activate',))

    def move(self, pos, speed, force):
        self._guard()
        self.target, self.pos_req, self.gto, self.obj, self.current = int(pos), int(pos), 1, 0, 0
        self.writes.append(('move', int(pos), int(speed), int(force)))

    def stop(self):
        self._guard()
        self.gto = 0
        self.stops += 1
        self.writes.append(('stop',))

    # --- model ---------------------------------------------------------------
    def _guard(self):
        if not self.link_up:
            raise IOError('Modbus write failed (fake link down)')

    def _advance(self, now):
        dt, self._t = now - self._t, now
        if self.sta == 1 and now >= self._activating_until:
            self.sta = 3
        if self.sta != 3 or self.gto != 1:
            return
        step = self.counts_per_s * dt
        closing = self.target > self.pos
        if abs(self.target - self.pos) <= step:
            self.pos = float(self.target)
        else:
            self.pos += step if closing else -step
        if closing and self.object_at is not None and self.pos >= self.object_at and self.target > self.object_at:
            self.pos, self.obj, self.current = float(self.object_at), 2, 40  # stopped by contact while closing
        elif self.pos == self.target:
            self.obj, self.current = 3, 0
