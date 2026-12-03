"""Gripper node behaviour against a simulated Hand-E: units, completion, contact, cancel, stop, link loss and recovery.
Needs rclpy (source ROS first); skipped otherwise."""
import os
import threading
import time
import types

import pytest

rclpy = pytest.importorskip('rclpy')
from diagnostic_msgs.msg import DiagnosticStatus  # noqa: E402
from rclpy.action import GoalResponse  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from dsr_robotiq2f.gripper_node import GripperNode  # noqa: E402
from fake_hande import FakeHandE  # noqa: E402

HANDE = dict(max_opening=0.05, raw_open=3, raw_closed=249, max_force=120, max_effort_n=185.0, default_force=60,
             default_speed=100, poll_rate_hz=50.0, status_timeout_s=0.5, goal_timeout_s=4.0, reconnect_period_s=0.1,
             joint_name='hande_finger_width', device_name='robotiq_hande')


@pytest.fixture(scope='module', autouse=True)
def ros():
    # Own ROS domain: the test node advertises the same gripper/... names as a real gripper node and must never share its graph.
    os.environ['ROS_DOMAIN_ID'] = '97'
    rclpy.init()
    assert rclpy.get_default_context().get_domain_id() == 97
    yield
    rclpy.try_shutdown()


class Recorder:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


class Goal:
    def __init__(self, position, max_effort=0.0):
        self.request = types.SimpleNamespace(command=types.SimpleNamespace(position=position, max_effort=max_effort))
        self.is_cancel_requested = False
        self.state, self.feedback = None, []

    def succeed(self): self.state = 'succeeded'
    def abort(self): self.state = 'aborted'
    def canceled(self): self.state = 'canceled'
    def publish_feedback(self, fb): self.feedback.append(fb)


class Rig:
    """Node + fake gripper + a thread that polls like the executor's timer does."""
    def __init__(self, **fake_kw):
        self.fake = FakeHandE(**fake_kw)
        self.node = GripperNode(driver=self.fake, parameter_overrides=[Parameter(k, value=v) for k, v in HANDE.items()])
        self.node.pub_cmd, self.node.pub_diag, self.node.pub_js = Recorder(), Recorder(), Recorder()
        self.alive = True
        self.t = threading.Thread(target=self._pump, daemon=True)
        self.t.start()
        time.sleep(0.15)

    def _pump(self):
        while self.alive:
            self.node._poll()
            time.sleep(0.02)

    def run(self, goal):
        assert self.node._on_goal(goal) == GoalResponse.ACCEPT
        res = self.node._execute(goal)
        return goal, res

    def close(self):
        self.alive = False
        self.t.join(1)
        self.node.destroy_node()


@pytest.fixture
def rig():
    r = Rig()
    yield r
    r.close()


def test_width_raw_conversions(rig):
    n = rig.node
    assert n.raw_to_width(3) == pytest.approx(0.050) and n.raw_to_width(249) == pytest.approx(0.0)
    assert n.width_to_raw(0.050) == 3 and n.width_to_raw(0.0) == 249
    assert n.width_to_raw(0.2) == 3 and n.width_to_raw(-1.0) == 249           # clamped
    for w in (0.0, 0.01, 0.025, 0.04, 0.05):
        assert abs(n.raw_to_width(n.width_to_raw(w)) - w) <= 0.0004            # one count = 0.2 mm
    # linear model vs the manufacturer's nominal 0.2 mm per count over the 50 mm stroke (author-reported): within 1.3 mm
    for raw in range(3, 250, 7):
        assert abs(n.raw_to_width(raw) - 0.05 * (1 - raw / 255.0)) < 0.0013


def test_commanded_opening_matches_reported_opening(rig):
    for w in (0.040, 0.020, 0.030, 0.010, 0.045):
        goal, res = rig.run(Goal(w))
        assert goal.state == 'succeeded' and res.reached_goal and not res.stalled
        assert res.position == pytest.approx(w, abs=0.0005)


def test_object_detected_while_closing_is_a_stall_not_a_reach():
    r = Rig(object_at=150)                                       # an object stops the fingers at raw 150 (~30 mm)
    try:
        goal, res = r.run(Goal(0.0))
        assert goal.state == 'succeeded'                          # contact ends the goal successfully ...
        assert res.stalled and not res.reached_goal               # ... but reports stalled, not reached
        assert res.position == pytest.approx(r.node.raw_to_width(150), abs=0.0005)
        assert res.effort > 0                                     # motor current rose (raw units, not newtons)
    finally:
        r.close()


def test_cancel_stops_the_gripper_and_status_does_not_claim_motion(rig):
    goal = Goal(0.0)
    assert rig.node._on_goal(goal) == GoalResponse.ACCEPT
    threading.Timer(0.3, lambda: setattr(goal, 'is_cancel_requested', True)).start()
    rig.node._execute(goal)
    assert goal.state == 'canceled' and rig.fake.stops >= 1
    time.sleep(0.2)
    diag = {k.key: k.value for k in rig.node.pub_diag.msgs[-1].values}
    assert diag['gto'] == '0' and diag['moving'] == 'False' and diag['stopped_short_of_request'] == 'True'


def test_stop_service_during_motion_aborts_the_goal_without_waiting_for_the_timeout(rig):
    goal = Goal(0.0)
    assert rig.node._on_goal(goal) == GoalResponse.ACCEPT
    threading.Timer(0.3, lambda: rig.node._srv_stop(None, types.SimpleNamespace())).start()
    t0 = time.time()
    rig.node._execute(goal)
    assert goal.state == 'aborted' and time.time() - t0 < 2.0


def test_second_goal_is_rejected_while_one_runs(rig):
    first = Goal(0.0)
    assert rig.node._on_goal(first) == GoalResponse.ACCEPT
    assert rig.node._on_goal(Goal(0.05)) == GoalResponse.REJECT
    rig.node._execute(first)
    assert rig.node._on_goal(Goal(0.05)) == GoalResponse.ACCEPT      # free again afterwards
    rig.node._busy = False


def test_goals_rejected_when_not_activated_or_faulted():
    r = Rig(activated=False)
    try:
        assert r.node._on_goal(Goal(0.02)) == GoalResponse.REJECT
        r.fake.act, r.fake.sta, r.fake.fault = 1, 3, 12
        time.sleep(0.15)
        assert r.node._on_goal(Goal(0.02)) == GoalResponse.REJECT
    finally:
        r.close()


def test_activation_service():
    r = Rig(activated=False)
    try:
        res = types.SimpleNamespace()
        r.node._srv_activate(None, res)
        assert res.success and res.message == 'activated'
        assert r.node._on_goal(Goal(0.02)) == GoalResponse.ACCEPT
        r.node._busy = False
    finally:
        r.close()


def test_command_echo_records_what_was_written(rig):
    rig.run(Goal(0.020, max_effort=50.0))
    m = rig.node.pub_cmd.msgs[-1]
    write = [w for w in rig.fake.writes if w[0] == 'move'][-1]
    assert m.name == ['hande_finger_width'] and m.position[0] == pytest.approx(rig.node.raw_to_width(write[1]))
    assert m.velocity[0] == write[2] and m.effort[0] == write[3] and m.header.stamp.sec > 0


def test_force_conversion_is_capped_and_defaulted(rig):
    f = rig.node.force_from_effort
    assert f(0.0) == 60 and f(-3.0) == 60                         # no request -> default_force (raw)
    assert f(1000.0) == 120                                       # nominal 255, capped by max_force (the real limit)
    assert f(40.0) == int(255 * 40 / 185)                         # the unverified linear guess, documented as such


def test_effort_fields_are_motor_current_in_raw_units():
    r = Rig(object_at=150)
    try:
        goal, res = r.run(Goal(0.0))
        assert goal.feedback and any(fb.effort == 40.0 for fb in goal.feedback) or res.effort == 40.0
        assert r.node.pub_js.msgs[-1].effort[0] == 40.0
        assert {k.key: k.value for k in r.node.pub_diag.msgs[-1].values}['current_a'] == '0.40'   # 40 x 10 mA
    finally:
        r.close()


def test_communication_loss_mid_goal_aborts_and_recovery_requires_reset_and_activation():
    r = Rig()
    try:
        goal = Goal(0.0)
        assert r.node._on_goal(goal) == GoalResponse.ACCEPT
        threading.Timer(0.2, lambda: setattr(r.fake, 'link_up', False)).start()
        threading.Timer(1.6, lambda: setattr(r.fake, 'link_up', True)).start()    # down for 1.4 s (> the gripper's 1 s watchdog)
        r.node._execute(goal)
        assert goal.state == 'aborted'
        assert r.node.status is None or not r.node._fresh() or r.fake.link_up      # never judged on a stale status
        time.sleep(1.2)                                                             # link back, reconnect attempts happened
        assert r.fake.reconnects >= 1
        assert r.node._comm_ok and r.node.status.fault == 9                         # conservative model: fault 9 latched
        assert r.node._on_goal(Goal(0.02)) == GoalResponse.REJECT                   # refuses commands while faulted
        res = types.SimpleNamespace()
        r.node._srv_activate(None, res)                                             # reset + activate
        assert res.success
        assert r.node._on_goal(Goal(0.02)) == GoalResponse.ACCEPT
        r.node._busy = False
    finally:
        r.close()


def test_goal_is_rejected_when_status_is_stale():
    r = Rig()
    try:
        r.fake.link_up = False
        time.sleep(0.8)
        assert r.node.status is None
        assert r.node._on_goal(Goal(0.02)) == GoalResponse.REJECT
        diag = r.node.pub_diag.msgs[-1]
        assert diag.level == DiagnosticStatus.ERROR and diag.message == 'no communication'
    finally:
        r.close()


def test_speed_and_force_parameters_apply_to_the_next_goal(rig):
    node, fake = rig.node, rig.fake
    node.set_parameters([Parameter('default_speed', value=20), Parameter('default_force', value=15)])
    rig.run(Goal(0.02))
    move = [w for w in fake.writes if w[0] == 'move'][-1]
    assert move[2] == 20 and move[3] == 15


def test_shutdown_stops_fingers_that_are_moving():
    fake = FakeHandE(counts_per_s=5.0)
    node = GripperNode(driver=fake, parameter_overrides=[Parameter(k, value=v) for k, v in HANDE.items()])
    fake.move(200, 10, 10)
    node.status = fake.status()
    node.shutdown()
    assert fake.stops == 1
    node.destroy_node()


def test_urdf_finger_stroke_matches_the_node_opening():
    """The URDF has two fingers (0 .. 0.025 m each); the node speaks total opening width (0 .. max_opening)."""
    import pathlib
    import re

    import yaml
    root = pathlib.Path(__file__).resolve().parents[1]
    cfg = yaml.safe_load((root / 'config' / 'hande.yaml').read_text())['gripper']['ros__parameters']
    xacro = (root.parent / 'dsr_description2' / 'gripper' / 'hande_tool.xacro').read_text()
    upper = float(re.search(r'<limit lower="0.0" upper="([0-9.]+)"', xacro).group(1))
    assert 2 * upper == pytest.approx(cfg['max_opening'])


def test_activation_is_refused_during_a_goal_and_goals_during_activation(rig):
    rig.node._busy = True
    res = rig.node._srv_activate(None, types.SimpleNamespace(success=None, message=''))
    assert res.success is False and not [w for w in rig.fake.writes if w[0] in ('reset', 'activate')]
    rig.node._busy = False
    rig.node._activating.set()
    assert rig.node._on_goal(Goal(0.02)) == GoalResponse.REJECT
    rig.node._activating.clear()


def test_a_single_missed_reply_is_retried_but_two_in_a_row_are_a_loss():
    r = Rig()
    r.alive = False
    r.t.join(1)                      # poll by hand
    real, fail = r.fake.status, [1]

    def flaky():
        if fail[0] > 0:
            fail[0] -= 1
            raise IOError('no response')
        return real()

    r.fake.status = flaky
    r.node._poll()
    assert r.node.status is not None and r.node.missed_reads == 1 and r.fake.reconnects == 0
    fail[0] = 2
    r.node._poll()
    assert r.node.status is None and r.node.missed_reads == 1
    r.node.destroy_node()
