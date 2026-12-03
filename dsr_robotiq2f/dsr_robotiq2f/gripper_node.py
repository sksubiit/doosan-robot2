"""ROS 2 node for a Robotiq 2F-85 / Hand-E over Modbus RTU. See ../README.md for the full contract and units.

Interface (namespace-relative):
  action  gripper/gripper_cmd   control_msgs/GripperCommand   position = finger gap [m]; max_effort see README (UNVERIFIED N mapping)
  topic   gripper/joint_states  sensor_msgs/JointState        position = gap [m]; effort = finger MOTOR CURRENT in raw units (~10 mA), not force
  topic   gripper/status        diagnostic_msgs/DiagnosticStatus
  topic   gripper/command       sensor_msgs/JointState        one message per write: position = requested gap [m], velocity = speed raw 0-255,
                                                              effort = force raw 0-255 (for rosbag recording of commanded values)
  srv     gripper/activate | reset | stop   std_srvs/Trigger
"""
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from control_msgs.action import GripperCommand
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from dsr_robotiq2f.driver import FAULTS, OBJ, Robotiq2F

CURRENT_A_PER_COUNT = 0.01  # manual: finger current ~ 10 mA x register value


class GripperNode(Node):
    def __init__(self, driver=None, parameter_overrides=None):
        super().__init__('gripper', parameter_overrides=parameter_overrides)
        d = self.declare_parameter
        self.port = d('port', '/dev/ttyUSB0').value
        self.slave = d('slave_id', 9).value
        self.baud = d('baudrate', 115200).value
        self.rate = d('poll_rate_hz', 50.0).value
        self.joint = d('joint_name', 'robotiq_85_left_knuckle_joint').value
        self.device_name = d('device_name', 'robotiq_2f_85').value
        self.max_open = d('max_opening', 0.085).value
        self.raw_open = d('raw_open', 3).value
        self.raw_closed = d('raw_closed', 228).value
        self.def_speed = d('default_speed', 100).value
        self.def_force = d('default_force', 60).value
        self.max_speed = d('max_speed', 255).value
        self.max_force = d('max_force', 150).value
        self.max_effort_n = d('max_effort_n', 235.0).value
        self.status_timeout = d('status_timeout_s', 0.5).value    # status older than this is treated as lost
        self.goal_timeout = d('goal_timeout_s', 8.0).value
        self.reconnect_period = d('reconnect_period_s', 1.0).value
        auto = d('auto_activate', False).value

        self.drv = driver if driver is not None else Robotiq2F(self.port, self.slave, self.baud)
        if driver is None and not self.drv.connect():
            raise RuntimeError(f'cannot open {self.port} (dialout group? port in use?)')
        self.status = None            # last GOOD status; set to None the moment a read fails
        self._status_time = 0.0       # monotonic time of that status
        self._comm_ok = True
        self._last_reconnect = 0.0
        self.missed_reads = 0         # single missed replies recovered by the immediate retry (long cable / noisy link)
        self._busy = False
        self._lock = threading.Lock()
        self._warned_effort = False
        self._activating = threading.Event()

        poll_cg = MutuallyExclusiveCallbackGroup()
        self.srv_cg = ReentrantCallbackGroup()
        self.pub_js = self.create_publisher(JointState, 'gripper/joint_states', 10)
        self.pub_diag = self.create_publisher(DiagnosticStatus, 'gripper/status', 10)
        self.pub_cmd = self.create_publisher(JointState, 'gripper/command', 10)
        self.create_timer(1.0 / self.rate, self._poll, callback_group=poll_cg)
        self.create_service(Trigger, 'gripper/activate', self._srv_activate, callback_group=self.srv_cg)
        self.create_service(Trigger, 'gripper/reset', self._srv_reset, callback_group=self.srv_cg)
        self.create_service(Trigger, 'gripper/stop', self._srv_stop, callback_group=self.srv_cg)
        self._action = ActionServer(
            self, GripperCommand, 'gripper/gripper_cmd', self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=self.srv_cg)
        self.get_logger().info(f'{self.device_name} on {self.port} slave {self.slave} @ {self.rate} Hz')
        if auto:
            threading.Thread(target=self._activate, daemon=True).start()

    # -- conversions ---------------------------------------------------
    def raw_to_width(self, raw):
        f = (raw - self.raw_open) / float(self.raw_closed - self.raw_open)
        return self.max_open * (1.0 - max(0.0, min(1.0, f)))

    def width_to_raw(self, w):
        f = 1.0 - max(0.0, min(self.max_open, w)) / self.max_open
        return int(round(self.raw_open + f * (self.raw_closed - self.raw_open)))

    def force_from_effort(self, max_effort):
        """Raw force byte for a GripperCommand.max_effort. <= 0 means 'use default_force'.
        The newton -> raw mapping is a LINEAR GUESS (255 at max_effort_n); the manual gives only the range 20-185 N and does
        not state the mapping. max_force is the real, raw limit."""
        if max_effort > 0.0:
            if not self._warned_effort:
                self.get_logger().warn('max_effort (N) -> raw force is an UNVERIFIED linear guess; max_force (raw) is the real cap')
                self._warned_effort = True
            force = int(255 * min(max_effort, self.max_effort_n) / self.max_effort_n)
        else:
            force = self.def_force
        return max(0, min(force, self.max_force))

    # -- status ---------------------------------------------------------
    def _fresh(self):
        return self.status is not None and (time.monotonic() - self._status_time) <= self.status_timeout

    def _read_status(self):
        """One immediate retry: an isolated missed reply must not count as lost communication. Two failures in a row do."""
        try:
            return self.drv.status()
        except Exception as e:  # noqa: BLE001
            if not self._comm_ok:
                raise
            s = self.drv.status()
            self.missed_reads += 1
            self.get_logger().warn(f'missed one status reply, retry succeeded ({self.missed_reads} so far): {e}')
            return s

    def _poll(self):
        try:
            s = self._read_status()
        except Exception as e:  # noqa: BLE001
            self.status = None  # never leave an old status behind: goals must not be judged on stale data
            if self._comm_ok:
                self.get_logger().error(f'communication lost: {e}')
            self._comm_ok = False
            self._publish_diag(None)
            now = time.monotonic()
            if now - self._last_reconnect >= self.reconnect_period:
                self._last_reconnect = now
                try:
                    if self.drv.reconnect():
                        self.get_logger().info('serial port reopened, waiting for the gripper to answer')
                except Exception as e2:  # noqa: BLE001
                    self.get_logger().debug(f'reconnect failed: {e2}')
            return
        if not self._comm_ok:
            self.get_logger().info('communication restored')
        self._comm_ok = True
        self.status, self._status_time = s, time.monotonic()
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.joint]
        js.position = [self.raw_to_width(s.pos)]
        js.effort = [float(s.current)]  # motor current, raw units of ~10 mA. NOT force.
        self.pub_js.publish(js)
        self._publish_diag(s)

    def _publish_diag(self, s):
        m = DiagnosticStatus(name=self.device_name, hardware_id=self.port)
        if s is None:
            m.level, m.message = DiagnosticStatus.ERROR, 'no communication'
        else:
            lvl = DiagnosticStatus.OK
            if not s.activated:
                lvl = DiagnosticStatus.WARN
            if s.fault not in (0, 15):
                lvl = DiagnosticStatus.ERROR
            m.level = lvl
            m.message = FAULTS.get(s.fault, f'fault {s.fault}')
            stopped = s.gto == 0 and s.act == 1 and s.pos != s.pos_req
            m.values = [KeyValue(key=k, value=str(v)) for k, v in (
                ('activated', s.activated), ('object', OBJ[s.obj]), ('fault', s.fault),
                ('gto', s.gto), ('moving', s.moving), ('stopped_short_of_request', stopped),
                ('pos_raw', s.pos), ('pos_req_raw', s.pos_req), ('current_raw', s.current),
                ('current_a', f'{s.current * CURRENT_A_PER_COUNT:.2f}'),
                ('width_m', f'{self.raw_to_width(s.pos):.4f}'))]
        self.pub_diag.publish(m)

    def _publish_command(self, width, speed, force):
        c = JointState()
        c.header.stamp = self.get_clock().now().to_msg()
        c.name, c.position, c.velocity, c.effort = [self.joint], [float(width)], [float(speed)], [float(force)]
        self.pub_cmd.publish(c)

    # -- activation / services ------------------------------------------
    def _activate(self, timeout=15.0):
        """Reset, then activate. Moves the fingers through their full range once."""
        self._activating.set()
        try:
            self.drv.reset()
            time.sleep(0.3)
            self.drv.request_activate()
            t0 = time.time()
            while time.time() - t0 < timeout:
                time.sleep(0.2)
                st = self.status
                if self._fresh() and st is not None and st.activated and st.fault == 0:
                    return True, 'activated'
            return False, f'activation timeout, status={self.status}'
        except Exception as e:  # noqa: BLE001
            return False, str(e)
        finally:
            self._activating.clear()

    def _srv_activate(self, req, res):
        if self._busy or self._activating.is_set():  # activation resets and sweeps the full range: never during another motion
            res.success, res.message = False, 'refused: a goal or an activation is already running'
            return res
        res.success, res.message = self._activate()
        return res

    def _srv_reset(self, req, res):
        try:
            self.drv.reset()
            res.success, res.message = True, 'reset sent (gripper now needs activation)'
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, str(e)
        return res

    def _srv_stop(self, req, res):
        try:
            self.drv.stop()
            res.success, res.message = True, 'stopped'
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, str(e)
        return res

    # -- GripperCommand action --------------------------------------------
    def _ready(self):
        """(ok, reason): may a new command be sent right now?"""
        if not self._fresh():
            return False, 'no fresh gripper status (communication lost?)'
        s = self.status
        if not s.activated:
            return False, 'gripper not activated'
        if s.fault != 0:
            return False, f'gripper fault {s.fault}: {FAULTS.get(s.fault, "")}'
        return True, ''

    def _on_goal(self, goal):
        with self._lock:
            if self._activating.is_set():
                self.get_logger().warn('goal rejected: activation is running')
                return GoalResponse.REJECT
            if self._busy:
                self.get_logger().warn('goal rejected: another goal is still running')
                return GoalResponse.REJECT
            ok, why = self._ready()
            if not ok:
                self.get_logger().warn(f'goal rejected: {why}')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        try:
            return self._run_goal(goal_handle)
        finally:
            with self._lock:
                self._busy = False

    def _run_goal(self, goal_handle):
        cmd = goal_handle.request.command
        result = GripperCommand.Result()
        ok, why = self._ready()
        if not ok:
            goal_handle.abort()
            self.get_logger().warn(f'goal aborted: {why}')
            return self._fill(result, False)
        raw = self.width_to_raw(cmd.position)
        # read at every goal so `ros2 param set /gripper default_speed|default_force N` takes effect (caps stay in force)
        self.def_speed = self.get_parameter('default_speed').value
        self.def_force = self.get_parameter('default_force').value
        force = self.force_from_effort(cmd.max_effort)
        speed = max(0, min(int(self.def_speed), self.max_speed))
        try:
            self.drv.move(raw, speed, force)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(str(e))
            goal_handle.abort()
            return self._fill(result, False)
        self._publish_command(self.raw_to_width(raw), speed, force)
        t0 = time.time()
        acknowledged = False  # the gripper has echoed the new 'go to' (gto = 1) at least once
        while time.time() - t0 < self.goal_timeout:
            if goal_handle.is_cancel_requested:
                self._stop_quietly()
                goal_handle.canceled()
                return self._fill(result, False)
            time.sleep(0.05)
            if not self._fresh():
                if time.monotonic() - self._status_time > self.status_timeout + 0.2:
                    self.get_logger().error('goal aborted: status lost during motion')
                    self._stop_quietly()
                    goal_handle.abort()
                    return self._fill(result, False)
                continue
            s = self.status
            if s.fault != 0:
                self.get_logger().error(f'goal aborted: fault {s.fault}')
                self._stop_quietly()
                goal_handle.abort()
                return self._fill(result, False)
            if s.gto == 1:
                acknowledged = True
            elif acknowledged:  # was going, now not: someone called stop (the first status after a write may still be the old one)
                self.get_logger().warn('goal aborted: the gripper was stopped by request')
                goal_handle.abort()
                return self._fill(result, False)
            elif time.time() - t0 > 1.0:
                self.get_logger().error('goal aborted: the gripper never acknowledged the command')
                self._stop_quietly()
                goal_handle.abort()
                return self._fill(result, False)
            fb = GripperCommand.Feedback()
            fb.position, fb.effort = self.raw_to_width(s.pos), float(s.current)
            fb.stalled, fb.reached_goal = s.object_detected, s.obj == 3
            goal_handle.publish_feedback(fb)
            if s.obj != 0 and s.pos_req == raw:
                # reached (obj 3) or stopped by contact (obj 1/2: stalled=True, reached_goal=False) - both end the goal successfully
                goal_handle.succeed()
                return self._fill(result, s.obj == 3)
        self._stop_quietly()
        goal_handle.abort()
        return self._fill(result, False)

    def _stop_quietly(self):
        try:
            self.drv.stop()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'stop failed: {e}')

    def _fill(self, result, reached):
        s = self.status
        if s:
            result.position = self.raw_to_width(s.pos)
            result.effort = float(s.current)
            result.stalled = s.object_detected
        result.reached_goal = reached
        return result

    def shutdown(self):
        s = self.status
        if self._busy or (s is not None and s.moving):
            self._stop_quietly()  # do not leave the fingers travelling when the node goes away
        try:
            self.drv.close()
        except Exception:  # noqa: BLE001
            pass


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
