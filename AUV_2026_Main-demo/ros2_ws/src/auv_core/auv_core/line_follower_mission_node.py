#!/usr/bin/env python3
"""
Line Follower Mission Node — explicit state machine driven by perception.

Consumes discrete movement commands from the line detection node on
`/perception/line_command` (std_msgs/String) and turns them into the same
`/control/target_*` commands the Waypoint Tracker already understands.

Motion is strictly sequential: a turn drives forward force to zero and holds
until the heading has settled before any new command is accepted. The vehicle
never turns and translates at the same time.

States
    SEARCHING_LINE   no line yet (or lost) — hover / creep, waiting for a command
    FOLLOWING_LINE   supervisory state, dispatches into the motion sub-states
    GO_STRAIGHT      hold locked heading, apply forward force
    TURN_LEFT        yaw step to port, zero forward force
    TURN_RIGHT       yaw step to starboard, zero forward force
    PIPE_DETECTED    hold position, wait for the operator to release the miniROV
    STOP             zero thrust (optionally disarm) — terminal until resumed
    MANUAL_OVERRIDE  the pilot has the vehicle; publish nothing at all
"""

import math
from enum import Enum

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String

from nav_msgs.msg import Odometry


# ---------------------------------------------------------------------------
#  Utility
# ---------------------------------------------------------------------------

def angle_diff(a: float, b: float) -> float:
    """Signed shortest-path difference (a − b) wrapped to (−π, π]."""
    d = a - b
    return (d + math.pi) % (2.0 * math.pi) - math.pi


def wrap_angle(a: float) -> float:
    """Normalize an angle to (−π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
#  States and perception contract
# ---------------------------------------------------------------------------

class State(Enum):
    SEARCHING_LINE = 'SEARCHING_LINE'
    FOLLOWING_LINE = 'FOLLOWING_LINE'
    GO_STRAIGHT = 'GO_STRAIGHT'
    TURN_LEFT = 'TURN_LEFT'
    TURN_RIGHT = 'TURN_RIGHT'
    STOP = 'STOP'
    PIPE_DETECTED = 'PIPE_DETECTED'
    MANUAL_OVERRIDE = 'MANUAL_OVERRIDE'


# Commands the line detection node is allowed to publish. Anything else is
# logged once and ignored — perception must never be able to invent a state.
VALID_COMMANDS = (
    'GO_STRAIGHT',
    'TURN_LEFT',
    'TURN_RIGHT',
    'STOP',
    'LINE_LOST',
    'PIPE_DETECTED',
)

# Commands that mean "I can see the line", i.e. they feed the failsafe timer.
LINE_ALIVE_COMMANDS = ('GO_STRAIGHT', 'TURN_LEFT', 'TURN_RIGHT', 'PIPE_DETECTED')

MODE_AUTO = 'AUTO'
MODE_MANUAL = 'MANUAL'


# ---------------------------------------------------------------------------
#  Node
# ---------------------------------------------------------------------------

class LineFollowerMissionNode(Node):

    def __init__(self):
        super().__init__('line_follower_mission')

        # ------ Parameters (all tunable from auv_system.yaml) ------
        self.declare_parameter('loop_rate_hz', 20.0)
        self.declare_parameter('line_command_topic', '/perception/line_command')

        self.declare_parameter('forward_force', 0.30)
        self.declare_parameter('search_forward_force', 0.0)
        self.declare_parameter('vertical_force', 0.0)

        self.declare_parameter('turn_step_deg', 30.0)
        self.declare_parameter('turn_yaw_threshold_rad', 0.15)
        self.declare_parameter('turn_settle_sec', 1.0)
        self.declare_parameter('turn_timeout_sec', 20.0)
        self.declare_parameter('straight_min_hold_sec', 0.5)

        self.declare_parameter('line_timeout_sec', 2.0)
        self.declare_parameter('line_lost_abort_sec', 15.0)
        self.declare_parameter('stop_disarms', False)

        self.declare_parameter('post_release_hold_sec', 5.0)
        self.declare_parameter('resume_after_release', True)

        self.declare_parameter('start_armed', True)
        self.declare_parameter('state_log_period_sec', 1.0)

        loop_rate_hz = float(self.get_parameter('loop_rate_hz').value)
        self._dt = 1.0 / max(1.0, loop_rate_hz)

        # ------ Vehicle state ------
        self.curr_yaw: float = 0.0
        self.odom_received: bool = False

        # Heading the vehicle is trying to hold. Kept across states so a chain
        # of turns accumulates from the intended heading, not the measured one
        # (which would let steady-state PID error compound turn after turn).
        self.target_yaw: float | None = None

        # ------ State machine ------
        self.state: State = State.SEARCHING_LINE
        self._state_entered_at = self.get_clock().now()
        self._pending_command: str | None = None

        # Turn bookkeeping
        self._turn_target_yaw: float = 0.0
        self._turn_settle_start: float = -1.0

        # Perception / operator bookkeeping
        self._last_line_cmd_time = self.get_clock().now()
        self._got_first_command = False
        self._mode: str = MODE_AUTO
        self._state_before_manual: State | None = None
        self._release_done_at = None
        self._warned_commands: set[str] = set()

        # ------ Subscribers ------
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(
            String,
            self.get_parameter('line_command_topic').value,
            self._line_cmd_cb,
            10,
        )
        self.create_subscription(String, '/control/mode', self._mode_cb, 10)
        self.create_subscription(Bool, '/mission/resume', self._resume_cb, 10)
        # Fires when the operator actually released the miniROV, so
        # PIPE_DETECTED knows it may move on.
        self.create_subscription(Bool, '/control/solenoid', self._solenoid_cb, 10)

        # ------ Publishers ------
        self.target_vertical_force_pub = self.create_publisher(
            Float64, '/control/target_vertical_force', 10)
        self.target_yaw_pub = self.create_publisher(Float64, '/control/target_yaw', 10)
        self.target_yaw_rate_pub = self.create_publisher(
            Float64, '/control/target_yaw_rate', 10)
        self.target_force_pub = self.create_publisher(
            Float64, '/control/target_forward_force', 10)
        # Arm intent goes to the mux, not straight to the hardware bridge —
        # the mux is the single owner of /control/arm.
        self.arm_pub = self.create_publisher(Bool, '/control/arm_auto', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)

        self._log_accum = 0.0
        self.timer = self.create_timer(self._dt, self._loop)

        self.get_logger().info(
            f'Line Follower Mission started in {self.state.value} at {loop_rate_hz:.0f} Hz. '
            f"Listening on '{self.get_parameter('line_command_topic').value}'."
        )

    # ------------------------------------------------------------------ subs

    def _odom_cb(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.curr_yaw = math.atan2(siny_cosp, cosy_cosp)

        if not self.odom_received:
            self.odom_received = True
            if self.target_yaw is None:
                self.target_yaw = self.curr_yaw
                self.get_logger().info(
                    f'Odometry acquired. Holding heading '
                    f'{math.degrees(self.target_yaw):.1f}°.'
                )

    def _line_cmd_cb(self, msg: String) -> None:
        command = msg.data.strip().upper()

        if command not in VALID_COMMANDS:
            if command not in self._warned_commands:
                self._warned_commands.add(command)
                self.get_logger().warn(
                    f"Ignoring unknown line command '{msg.data}'. "
                    f'Expected one of {VALID_COMMANDS}.'
                )
            return

        # LINE_LOST is an explicit "I cannot see it" report, so it must not
        # feed the watchdog — otherwise a detector that keeps shouting
        # LINE_LOST would hold the failsafe off forever.
        if command in LINE_ALIVE_COMMANDS:
            self._last_line_cmd_time = self.get_clock().now()
            self._got_first_command = True

        self._pending_command = command

    def _mode_cb(self, msg: String) -> None:
        mode = msg.data.strip().upper()
        if mode not in (MODE_AUTO, MODE_MANUAL) or mode == self._mode:
            return

        self._mode = mode
        if mode == MODE_MANUAL:
            self._state_before_manual = self.state
            self.get_logger().warn(
                f'MANUAL OVERRIDE engaged (was {self.state.value}). '
                f'Mission has released the vehicle.'
            )
            self._enter(State.MANUAL_OVERRIDE)
        else:
            # Never resume a half-finished turn: re-acquire from scratch.
            self.get_logger().info(
                'Returning to AUTO. Re-acquiring the line from SEARCHING_LINE.'
            )
            self.target_yaw = self.curr_yaw
            self._pending_command = None
            self._last_line_cmd_time = self.get_clock().now()
            self._enter(State.SEARCHING_LINE)

    def _resume_cb(self, msg: Bool) -> None:
        if msg.data and self.state is State.STOP:
            self.get_logger().info('Resume requested. Leaving STOP.')
            self.target_yaw = self.curr_yaw
            self._last_line_cmd_time = self.get_clock().now()
            self._enter(State.SEARCHING_LINE)

    def _solenoid_cb(self, msg: Bool) -> None:
        if msg.data and self.state is State.PIPE_DETECTED and self._release_done_at is None:
            self._release_done_at = self.get_clock().now()
            self.get_logger().info('MiniROV release confirmed. Holding station.')

    # -------------------------------------------------------------- helpers

    def _enter(self, new_state: State) -> None:
        if new_state is self.state:
            return
        self.get_logger().info(f'{self.state.value} → {new_state.value}')
        self.state = new_state
        self._state_entered_at = self.get_clock().now()
        self._turn_settle_start = -1.0
        if new_state is not State.PIPE_DETECTED:
            self._release_done_at = None

    def _elapsed(self) -> float:
        return (self.get_clock().now() - self._state_entered_at).nanoseconds / 1e9

    def _since_last_line_cmd(self) -> float:
        return (self.get_clock().now() - self._last_line_cmd_time).nanoseconds / 1e9

    def _publish_targets(self, forward_force: float, yaw: float, arm: bool = True) -> None:
        self.target_vertical_force_pub.publish(
            Float64(data=float(self.get_parameter('vertical_force').value)))
        self.target_yaw_pub.publish(Float64(data=float(yaw)))
        self.target_yaw_rate_pub.publish(Float64(data=0.0))
        self.target_force_pub.publish(Float64(data=float(forward_force)))
        self.arm_pub.publish(Bool(data=bool(arm)))

    def _hold_position(self, arm: bool = True) -> None:
        """Zero forward thrust, keep the heading we already had."""
        self._publish_targets(0.0, self.target_yaw or self.curr_yaw, arm)

    def _take_command(self) -> str | None:
        cmd, self._pending_command = self._pending_command, None
        return cmd

    def _start_turn(self, direction: int) -> None:
        """direction: +1 = left (port, CCW), -1 = right (starboard, CW)."""
        step = math.radians(float(self.get_parameter('turn_step_deg').value))
        base = self.target_yaw if self.target_yaw is not None else self.curr_yaw
        self._turn_target_yaw = wrap_angle(base + direction * step)
        self.target_yaw = self._turn_target_yaw
        self._turn_settle_start = -1.0
        self.get_logger().info(
            f"Turning {'LEFT' if direction > 0 else 'RIGHT'} "
            f'{math.degrees(step):.0f}° → target {math.degrees(self._turn_target_yaw):.1f}°'
        )

    def _turn_complete(self) -> bool:
        """TurnTask's settle check: inside threshold, continuously, long enough."""
        if self._elapsed() >= float(self.get_parameter('turn_timeout_sec').value):
            err = abs(angle_diff(self.curr_yaw, self._turn_target_yaw))
            self.get_logger().warn(
                f'Turn TIMEOUT with {math.degrees(err):.1f}° of error remaining. '
                f'Accepting and moving on.'
            )
            return True

        err = abs(angle_diff(self.curr_yaw, self._turn_target_yaw))
        if err < float(self.get_parameter('turn_yaw_threshold_rad').value):
            if self._turn_settle_start < 0.0:
                self._turn_settle_start = self._elapsed()
            elif (self._elapsed() - self._turn_settle_start) >= float(
                    self.get_parameter('turn_settle_sec').value):
                return True
        else:
            self._turn_settle_start = -1.0
        return False

    # ------------------------------------------------------------ main loop

    def _loop(self) -> None:
        # Manual override outranks everything, including the failsafe: while
        # the pilot is flying we publish nothing at all, so the mux has only
        # one source of truth.
        if self.state is State.MANUAL_OVERRIDE:
            self._publish_state()
            return

        if not self.odom_received:
            # No attitude yet — do not command a heading we cannot verify.
            self._publish_state()
            return

        if self.target_yaw is None:
            self.target_yaw = self.curr_yaw

        if self._check_failsafe():
            self._publish_state()
            return

        handler = {
            State.SEARCHING_LINE: self._run_searching,
            State.FOLLOWING_LINE: self._run_following,
            State.GO_STRAIGHT: self._run_go_straight,
            State.TURN_LEFT: self._run_turn,
            State.TURN_RIGHT: self._run_turn,
            State.PIPE_DETECTED: self._run_pipe_detected,
            State.STOP: self._run_stop,
        }[self.state]
        handler()

        self._publish_state()
        self._log_throttled()

    # ----------------------------------------------------------- failsafe

    def _check_failsafe(self) -> bool:
        """
        Returns True when the failsafe has taken over this tick.

        Only states that are actively following the line are policed:

        - STOP / PIPE_DETECTED / SEARCHING_LINE are already stationary and
          holding on purpose.
        - TURN_LEFT / TURN_RIGHT are a committed maneuver. Perception routinely
          loses the line *because* the vehicle is rotating, so policing a turn
          with the line watchdog would abort every turn that takes longer than
          line_timeout_sec. Turns have their own bound: turn_timeout_sec.
        """
        if self.state in (State.STOP, State.PIPE_DETECTED, State.SEARCHING_LINE,
                          State.TURN_LEFT, State.TURN_RIGHT):
            return False
        if not self._got_first_command:
            return False

        silence = self._since_last_line_cmd()
        if silence < float(self.get_parameter('line_timeout_sec').value):
            return False

        if silence >= float(self.get_parameter('line_lost_abort_sec').value):
            self.get_logger().error(
                f'Line lost for {silence:.1f}s — aborting to STOP.'
            )
            self._enter(State.STOP)
            self._run_stop()
            return True

        self.get_logger().warn(
            f'No line command for {silence:.1f}s — stopping and hovering.',
            throttle_duration_sec=2.0,
        )
        self._pending_command = None
        self._enter(State.SEARCHING_LINE)
        self._hold_position()
        return True

    # ------------------------------------------------------------- states

    def _run_searching(self):
        cmd = self._take_command()

        if cmd in ('GO_STRAIGHT', 'TURN_LEFT', 'TURN_RIGHT', 'PIPE_DETECTED'):
            self.get_logger().info(f'Line acquired ({cmd}).')
            self._pending_command = cmd
            self._enter(State.FOLLOWING_LINE)
            return
        if cmd == 'STOP':
            self._enter(State.STOP)
            return

        # LINE_LOST, or nothing at all: hover (or creep, if configured).
        if self._since_last_line_cmd() >= float(
                self.get_parameter('line_lost_abort_sec').value) and self._got_first_command:
            self.get_logger().error('Line never re-acquired — aborting to STOP.')
            self._enter(State.STOP)
            return

        self._publish_targets(
            float(self.get_parameter('search_forward_force').value),
            self.target_yaw,
        )

    def _run_following(self):
        """Supervisory state: dispatch one command into one motion sub-state."""
        cmd = self._take_command()

        if cmd == 'GO_STRAIGHT':
            self._enter(State.GO_STRAIGHT)
        elif cmd == 'TURN_LEFT':
            self._enter(State.TURN_LEFT)
            self._start_turn(+1)
        elif cmd == 'TURN_RIGHT':
            self._enter(State.TURN_RIGHT)
            self._start_turn(-1)
        elif cmd == 'PIPE_DETECTED':
            self.get_logger().info(
                'PIPE DETECTED — holding station, awaiting miniROV release from GCS.')
            self._enter(State.PIPE_DETECTED)
        elif cmd == 'STOP':
            self._enter(State.STOP)
        elif cmd == 'LINE_LOST':
            self._enter(State.SEARCHING_LINE)
        else:
            # No new command this tick: hold what we were doing.
            self._hold_position()

    def _run_go_straight(self):
        self._publish_targets(
            float(self.get_parameter('forward_force').value),
            self.target_yaw,
        )

        # A minimum hold keeps a chattering detector from stuttering the
        # vehicle, but a STOP or PIPE report is always honoured immediately.
        urgent = self._pending_command in ('STOP', 'PIPE_DETECTED')
        if urgent or self._elapsed() >= float(
                self.get_parameter('straight_min_hold_sec').value):
            self._enter(State.FOLLOWING_LINE)

    def _run_turn(self):
        # Zero forward force for the whole turn: no compound motion.
        self._publish_targets(0.0, self._turn_target_yaw)

        if self._turn_complete():
            self.target_yaw = self._turn_target_yaw
            # Give perception a fresh line_timeout_sec to report on the new
            # heading. Without this, a turn longer than the timeout would hand
            # FOLLOWING_LINE an already-expired watchdog and trip the failsafe
            # before the detector ever got a look at the line.
            self._last_line_cmd_time = self.get_clock().now()
            self._enter(State.FOLLOWING_LINE)

    def _run_pipe_detected(self):
        self._hold_position()

        if self._release_done_at is None:
            return

        held = (self.get_clock().now() - self._release_done_at).nanoseconds / 1e9
        if held < float(self.get_parameter('post_release_hold_sec').value):
            return

        if bool(self.get_parameter('resume_after_release').value):
            self.get_logger().info('Post-release hold complete. Resuming the line.')
            self._enter(State.SEARCHING_LINE)
        else:
            self.get_logger().info('Post-release hold complete. Mission stopping.')
            self._enter(State.STOP)

    def _run_stop(self):
        armed = not bool(self.get_parameter('stop_disarms').value)
        self._publish_targets(0.0, self.target_yaw or self.curr_yaw, arm=armed)

    # ------------------------------------------------------------ reporting

    def _publish_state(self) -> None:
        self.state_pub.publish(String(data=self.state.value))

    def _log_throttled(self) -> None:
        self._log_accum += self._dt
        period = float(self.get_parameter('state_log_period_sec').value)
        if period <= 0.0 or self._log_accum < period:
            return
        self._log_accum = 0.0
        self.get_logger().info(
            f'{self.state.value}  yaw={math.degrees(self.curr_yaw):.1f}° '
            f'target={math.degrees(self.target_yaw or 0.0):.1f}° '
            f'elapsed={self._elapsed():.1f}s '
            f'line_age={self._since_last_line_cmd():.1f}s'
        )


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
