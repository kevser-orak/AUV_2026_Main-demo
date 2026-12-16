#!/usr/bin/env python3
"""
Mission Planner Node — task-based architecture with YAML configuration.

Reads a YAML mission file and executes a queue of MissionTask objects
(GoStraight, Turn, Circle, Stop) sequentially. Communicates with the
Waypoint Tracker exclusively through /control/target_* ROS topics.
"""

import math
import os
from abc import ABC, abstractmethod

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Bool, Float64, String
from nav_msgs.msg import Odometry

import yaml


# ---------------------------------------------------------------------------
#  Utility
# ---------------------------------------------------------------------------

def angle_diff(a: float, b: float) -> float:
    """Signed shortest-path difference (a − b) wrapped to (−π, π]."""
    d = a - b
    return (d + math.pi) % (2.0 * math.pi) - math.pi


# ---------------------------------------------------------------------------
#  Mission Task base class
# ---------------------------------------------------------------------------

class MissionTask(ABC):
    """Interface every mission maneuver must implement."""

    def __init__(self, vertical_force: float = 0.0):
        self.vertical_force = vertical_force
        self._start_time = None

    # ------ life-cycle hooks ------

    def start(self, node: 'MissionPlannerNode') -> None:
        """Called once when this task becomes the active task."""
        self._start_time = node.get_clock().now()

    @abstractmethod
    def execute(self, node: 'MissionPlannerNode', dt: float) -> None:
        """Called every planner tick.  Publish target commands here."""

    @abstractmethod
    def is_done(self, node: 'MissionPlannerNode') -> bool:
        """Return True when this task's completion condition is met."""

    @abstractmethod
    def label(self) -> str:
        """Human-readable label for logging / state topic."""

    # ------ helpers ------

    def elapsed(self, node: 'MissionPlannerNode') -> float:
        if self._start_time is None:
            return 0.0
        return (node.get_clock().now() - self._start_time).nanoseconds / 1e9


# ---------------------------------------------------------------------------
#  Concrete tasks
# ---------------------------------------------------------------------------

class GoStraightTask(MissionTask):
    """Drive forward at a constant force for *duration* seconds."""

    def __init__(self, duration: float, force: float, vertical_force: float = 0.0):
        super().__init__(vertical_force)
        self.duration = duration
        self.force = force
        self._hold_yaw: float = 0.0

    def start(self, node: 'MissionPlannerNode') -> None:
        super().start(node)
        # Lock the intended heading so the vehicle drives straight
        if node.target_yaw is None:
            node.target_yaw = node.curr_yaw
        self._hold_yaw = node.target_yaw
        node.get_logger().info(
            f"[GoStraight] Driving at force={self.force:.2f} for "
            f"{self.duration:.1f}s  (hold yaw={math.degrees(self._hold_yaw):.1f}°)"
        )

    def execute(self, node: 'MissionPlannerNode', dt: float) -> None:
        node.publish_targets(
            vertical_force=self.vertical_force,
            yaw=self._hold_yaw,
            force=self.force,
            arm=True,
        )

    def is_done(self, node: 'MissionPlannerNode') -> bool:
        return self.elapsed(node) >= self.duration

    def label(self) -> str:
        return f"STRAIGHT ({self.duration:.0f}s)"


class TurnTask(MissionTask):
    """
    Rotate by *relative_yaw_rad* from the heading at task-start.

    The Waypoint Tracker's PID controller handles the physical turn;
    we simply set the target yaw and wait for convergence.
    """

    YAW_THRESHOLD = 0.15          # radians (~8.6°)
    MIN_SETTLE_TIME = 2.0         # seconds to stay within threshold before completion
    MAX_TURN_TIMEOUT = 30.0       # seconds — safety cap to prevent hanging

    def __init__(self, relative_yaw_rad: float, vertical_force: float = 0.0):
        super().__init__(vertical_force)
        self.relative_yaw_rad = relative_yaw_rad
        self._target_yaw: float = 0.0
        self._settle_start_time: float = -1.0

    def start(self, node: 'MissionPlannerNode') -> None:
        super().start(node)
        # Compute absolute target from intended heading + relative delta
        if node.target_yaw is None:
            node.target_yaw = node.curr_yaw
        raw = node.target_yaw + self.relative_yaw_rad
        self._target_yaw = math.atan2(math.sin(raw), math.cos(raw))
        node.target_yaw = self._target_yaw  # Update persistent target
        self._settle_start_time = -1.0
        node.get_logger().info(
            f"[Turn] Turning {math.degrees(self.relative_yaw_rad):.1f}° "
            f"→ target yaw={math.degrees(self._target_yaw):.1f}°"
        )

    def execute(self, node: 'MissionPlannerNode', dt: float) -> None:
        node.publish_targets(
            vertical_force=self.vertical_force,
            yaw=self._target_yaw,
            force=0.0,
            arm=True,
        )

    def is_done(self, node: 'MissionPlannerNode') -> bool:
        if self.elapsed(node) >= self.MAX_TURN_TIMEOUT:
            node.get_logger().warn(
                f"[Turn] TIMEOUT after {self.MAX_TURN_TIMEOUT}s! "
                f"Yaw error={abs(angle_diff(node.curr_yaw, self._target_yaw)):.2f} rad. Advancing."
            )
            return True
            
        err = abs(angle_diff(node.curr_yaw, self._target_yaw))
        if err < self.YAW_THRESHOLD:
            if self._settle_start_time < 0.0:
                self._settle_start_time = self.elapsed(node)
            elif (self.elapsed(node) - self._settle_start_time) >= self.MIN_SETTLE_TIME:
                return True
        else:
            self._settle_start_time = -1.0
            
        return False

    def label(self) -> str:
        return f"TURN ({math.degrees(self.relative_yaw_rad):.0f}°)"


class CircleTask(MissionTask):
    """
    Execute a full 360° circle over *duration* seconds.

    After the sweep duration elapses, the task verifies that the AUV's
    heading has returned to the starting yaw (within 2 % of a full
    rotation) before advancing to the next mission task — mirroring
    the proven settle-check used in TurnTask.
    """

    # 2 % of a full rotation → ~7.2°
    ROTATION_TOLERANCE = 0.02 * (2.0 * math.pi)
    MIN_SETTLE_TIME = 2.0           # seconds within tolerance before done
    MAX_VERIFY_TIMEOUT = 15.0       # seconds after duration to wait for convergence

    def __init__(
        self,
        duration: float = 25.0,
        force: float = 0.4,
        direction: str = "cw",
        vertical_force: float = 0.0,
    ):
        super().__init__(vertical_force)
        self.duration = duration
        self.force = force
        self._sign = -1.0 if direction.lower() == "cw" else 1.0
        self._yaw_rate: float = 0.0
        self._current_target_yaw: float = 0.0
        self._start_yaw: float = 0.0          # heading when the circle began
        self._verifying: bool = False          # True once duration has elapsed
        self._verify_start_time: float = -1.0  # elapsed() when verification began
        self._settle_start_time: float = -1.0  # elapsed() when yaw first entered tolerance

    def start(self, node: 'MissionPlannerNode') -> None:
        super().start(node)
        if node.target_yaw is None:
            node.target_yaw = node.curr_yaw
        self._yaw_rate = self._sign * (2.0 * math.pi) / self.duration
        self._current_target_yaw = node.target_yaw
        self._start_yaw = node.target_yaw      # remember where we started
        self._verifying = False
        self._verify_start_time = -1.0
        self._settle_start_time = -1.0
        node.get_logger().info(
            f"[Circle] Starting 360° {'CW' if self._sign < 0 else 'CCW'} circle "
            f"over {self.duration:.1f}s at force={self.force:.2f}  "
            f"(yaw rate={math.degrees(self._yaw_rate):.2f}°/s, "
            f"start yaw={math.degrees(self._start_yaw):.1f}°)"
        )

    def execute(self, node: 'MissionPlannerNode', dt: float) -> None:
        if not self._verifying:
            # Smoothly advance the target yaw each tick
            self._current_target_yaw += self._yaw_rate * dt
            # Normalize to (−π, π]
            self._current_target_yaw = math.atan2(
                math.sin(self._current_target_yaw),
                math.cos(self._current_target_yaw),
            )
        else:
            # During verification, hold the starting yaw as the target
            self._current_target_yaw = self._start_yaw

        node.publish_targets(
            vertical_force=self.vertical_force,
            yaw=self._current_target_yaw,
            force=self.force if not self._verifying else 0.0,
            arm=True,
            yaw_rate=self._yaw_rate if not self._verifying else 0.0,
        )

    def is_done(self, node: 'MissionPlannerNode') -> bool:
        elapsed = self.elapsed(node)

        # Phase 1: sweeping — wait for the duration to finish
        if not self._verifying:
            if elapsed < self.duration:
                return False
            # Duration elapsed → enter verification phase
            self._verifying = True
            self._verify_start_time = elapsed
            node.target_yaw = self._start_yaw   # snap persistent target back
            node.get_logger().info(
                f"[Circle] Sweep complete. Verifying full rotation — "
                f"target yaw={math.degrees(self._start_yaw):.1f}°, "
                f"current yaw={math.degrees(node.curr_yaw):.1f}°"
            )

        # Phase 2: verification — same pattern as TurnTask
        verify_elapsed = elapsed - self._verify_start_time

        # Safety timeout
        if verify_elapsed >= self.MAX_VERIFY_TIMEOUT:
            err = abs(angle_diff(node.curr_yaw, self._start_yaw))
            node.get_logger().warn(
                f"[Circle] Verify TIMEOUT after {self.MAX_VERIFY_TIMEOUT}s! "
                f"Yaw error={math.degrees(err):.2f}°. Advancing anyway."
            )
            return True

        err = abs(angle_diff(node.curr_yaw, self._start_yaw))
        if err < self.ROTATION_TOLERANCE:
            if self._settle_start_time < 0.0:
                self._settle_start_time = elapsed
                node.get_logger().info(
                    f"[Circle] Yaw within tolerance ({math.degrees(err):.2f}° < "
                    f"{math.degrees(self.ROTATION_TOLERANCE):.2f}°). Settling…"
                )
            elif (elapsed - self._settle_start_time) >= self.MIN_SETTLE_TIME:
                node.get_logger().info(
                    f"[Circle] Full rotation verified ✓  "
                    f"(yaw error={math.degrees(err):.2f}°, "
                    f"settled for {self.MIN_SETTLE_TIME}s)"
                )
                return True
        else:
            if self._settle_start_time >= 0.0:
                node.get_logger().info(
                    f"[Circle] Yaw drifted out of tolerance "
                    f"({math.degrees(err):.2f}°). Resetting settle timer."
                )
            self._settle_start_time = -1.0

        return False

    def label(self) -> str:
        d = "CW" if self._sign < 0 else "CCW"
        return f"CIRCLE ({d}, {self.duration:.0f}s)"


class WaitTask(MissionTask):
    """Wait in place for *duration* seconds, maintaining current heading with zero forward force."""

    def __init__(self, duration: float, vertical_force: float = 0.0):
        super().__init__(vertical_force)
        self.duration = duration
        self._hold_yaw: float = 0.0

    def start(self, node: 'MissionPlannerNode') -> None:
        super().start(node)
        if node.target_yaw is None:
            node.target_yaw = node.curr_yaw
        self._hold_yaw = node.target_yaw
        node.get_logger().info(
            f"[Wait] Waiting for {self.duration:.1f}s (hold yaw={math.degrees(self._hold_yaw):.1f}°)"
        )

    def execute(self, node: 'MissionPlannerNode', dt: float) -> None:
        node.publish_targets(
            vertical_force=self.vertical_force,
            yaw=self._hold_yaw,
            force=0.0,
            arm=True,
        )

    def is_done(self, node: 'MissionPlannerNode') -> bool:
        return self.elapsed(node) >= self.duration

    def label(self) -> str:
        return f"WAIT ({self.duration:.0f}s)"


class StopTask(MissionTask):
    """Disarm and zero all thrust — terminal task."""

    HOLD_DURATION = 2.0  # Publish stop for 2 seconds then halt the timer

    def __init__(self, vertical_force: float = 0.0):
        super().__init__(vertical_force)
        self._timer_cancelled = False

    def start(self, node: 'MissionPlannerNode') -> None:
        super().start(node)
        node.get_logger().info("[Stop] Disarming and zeroing thrust.")

    def execute(self, node: 'MissionPlannerNode', dt: float) -> None:
        node.publish_targets(vertical_force=0.0, yaw=0.0, force=0.0, arm=False)
        if not self._timer_cancelled and self.elapsed(node) >= self.HOLD_DURATION:
            node.get_logger().info("\U0001f3c1 Mission Complete. Planner stopped.")
            node.planner_timer.cancel()
            self._timer_cancelled = True

    def is_done(self, _node: 'MissionPlannerNode') -> bool:
        # Terminal — never auto-advances
        return False

    def label(self) -> str:
        return "STOP"


# ---------------------------------------------------------------------------
#  YAML mission loader
# ---------------------------------------------------------------------------

_TASK_FACTORIES = {
    "straight": lambda cfg, vertical_force: GoStraightTask(
        duration=float(cfg.get("duration", 10.0)),
        force=float(cfg.get("force", 0.3)),
        vertical_force=vertical_force,
    ),
    "turn": lambda cfg, vertical_force: TurnTask(
        relative_yaw_rad=math.radians(float(cfg.get("relative_yaw_deg", -90.0))),
        vertical_force=vertical_force,
    ),
    "circle": lambda cfg, vertical_force: CircleTask(
        duration=float(cfg.get("duration", 25.0)),
        force=float(cfg.get("force", 0.4)),
        direction=str(cfg.get("direction", "cw")),
        vertical_force=vertical_force,
    ),
    "wait": lambda cfg, vertical_force: WaitTask(
        duration=float(cfg.get("duration", 5.0)),
        vertical_force=vertical_force,
    ),
    "stop": lambda cfg, vertical_force: StopTask(vertical_force=0.0),
}


def load_mission_from_yaml(filepath: str) -> tuple:
    """
    Parse a YAML mission file and return (task_list, loop_rate_hz).
    """
    with open(filepath, "r") as fh:
        data = yaml.safe_load(fh)

    global_cfg = data.get("global", {})
    vertical_force = float(global_cfg.get("vertical_force", 0.0))
    loop_rate_hz = int(global_cfg.get("loop_rate_hz", 10))

    tasks: list[MissionTask] = []
    for entry in data.get("mission", []):
        task_type = entry.get("type", "").lower()
        factory = _TASK_FACTORIES.get(task_type)
        if factory is None:
            raise ValueError(f"Unknown mission task type: '{task_type}'")
        tasks.append(factory(entry, vertical_force))

    if not tasks:
        raise ValueError("Mission YAML contains no tasks.")

    return tasks, loop_rate_hz


# ---------------------------------------------------------------------------
#  ROS 2 Node
# ---------------------------------------------------------------------------

class MissionPlannerNode(Node):
    """
    Executes a queue of MissionTask objects loaded from a YAML config,
    publishing target commands to the Waypoint Tracker via /control/* topics.
    """

    def __init__(self):
        super().__init__('mission_planner_node')

        # ------ Declare ROS parameter for the config path ------
        self.declare_parameter(
            'mission_config',
            ''  # empty → fall back to default
        )

        # ------ Resolve mission config path ------
        config_path = self.get_parameter('mission_config').get_parameter_value().string_value
        if not config_path:
            # Default: <package_share>/config/mission_config.yaml
            pkg_share = get_package_share_directory('auv_core')
            config_path = os.path.join(pkg_share, 'config', 'mission_config.yaml')
        self.get_logger().info(f"Loading mission from: {config_path}")

        # ------ Load mission ------
        self.mission_queue, loop_rate_hz = load_mission_from_yaml(config_path)
        self.current_task_index: int = 0

        self.get_logger().info(
            f"Mission loaded: {len(self.mission_queue)} task(s) at {loop_rate_hz} Hz"
        )
        for i, t in enumerate(self.mission_queue):
            self.get_logger().info(f"  [{i}] {t.label()}")

        # ------ Odometry state ------
        self.curr_x: float = 0.0
        self.curr_y: float = 0.0
        self.curr_z: float = 0.0
        self.curr_yaw: float = 0.0
        
        # Persistent intended yaw across tasks (prevents error accumulation)
        self.target_yaw = None

        # ------ Subscribers ------
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self._odom_cb, 10
        )

        # ------ Publishers ------
        self.target_vertical_force_pub = self.create_publisher(Float64, '/control/target_vertical_force', 10)
        self.target_yaw_pub = self.create_publisher(Float64, '/control/target_yaw', 10)
        self.target_yaw_rate_pub = self.create_publisher(Float64, '/control/target_yaw_rate', 10)
        self.target_force_pub = self.create_publisher(Float64, '/control/target_forward_force', 10)
        self.arm_pub = self.create_publisher(Bool, '/control/arm', 10)
        self.state_pub = self.create_publisher(String, '/control/mission_state', 10)

        # ------ Logging throttle ------
        self._log_counter: int = 0

        # ------ Planner timer ------
        self._dt = 1.0 / loop_rate_hz
        self._task_started = False
        self.planner_timer = self.create_timer(self._dt, self._planner_loop)

        self.get_logger().info("Mission Planner Node initialized. Starting mission…")

    # ------------------------------------------------------------------ odom
    def _odom_cb(self, msg: Odometry) -> None:
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        self.curr_z = -msg.pose.pose.position.z  # depth is positive-Z-down

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.curr_yaw = math.atan2(siny_cosp, cosy_cosp)

    # ------------------------------------------------------------- publisher
    def publish_targets(self, vertical_force: float, yaw: float, force: float, arm: bool = True, yaw_rate: float = 0.0) -> None:
        """Convenience wrapper to publish all control targets."""
        vf = Float64(); vf.data = float(vertical_force)
        y = Float64(); y.data = float(yaw)
        yr = Float64(); yr.data = float(yaw_rate)
        f = Float64(); f.data = float(force)
        a = Bool();    a.data = bool(arm)

        self.target_vertical_force_pub.publish(vf)
        self.target_yaw_pub.publish(y)
        self.target_yaw_rate_pub.publish(yr)
        self.target_force_pub.publish(f)
        self.arm_pub.publish(a)

    # ---------------------------------------------------------- planner loop
    def _planner_loop(self) -> None:
        if self.current_task_index >= len(self.mission_queue):
            return  # mission exhausted (should not happen with StopTask)

        task = self.mission_queue[self.current_task_index]

        # --- First-time start for this task ---
        if not self._task_started:
            task.start(self)
            self._task_started = True

        # --- Execute ---
        task.execute(self, self._dt)

        # --- Publish state label ---
        state_msg = String()
        state_msg.data = task.label()
        self.state_pub.publish(state_msg)

        # --- Throttled logging (once per second) ---
        self._log_counter += 1
        if self._log_counter >= int(1.0 / self._dt):
            self.get_logger().info(
                f"Task [{self.current_task_index}/{len(self.mission_queue) - 1}]  "
                f"{task.label()}  elapsed={task.elapsed(self):.1f}s"
            )
            self._log_counter = 0

        # --- Check completion & advance ---
        if task.is_done(self):
            self.get_logger().info(f"Task completed: {task.label()}")
            self.current_task_index += 1
            self._task_started = False

            if self.current_task_index >= len(self.mission_queue):
                self.get_logger().info("🏁 All mission tasks completed!")
                self.planner_timer.cancel()
                return


# ---------------------------------------------------------------------------
#  Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = MissionPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
