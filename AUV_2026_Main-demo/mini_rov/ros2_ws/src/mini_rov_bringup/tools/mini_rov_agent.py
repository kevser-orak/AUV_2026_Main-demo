#!/usr/bin/env python3
# Copyright 2026 Huma AUV
"""
Remote activation agent for the Mini ROV.

Lets the Jetson start, stop and restart the whole stack without anyone SSH-ing
into the Pi.

This node is deliberately tiny and has exactly one job: own the lifecycle of
`mini_rov.service` (the real stack) through systemd. It runs as its own service
so it stays reachable even when the stack it manages is stopped or crashed -
an agent that dies with the thing it supervises is useless.

Services
    ~/activate   std_srvs/SetBool   true = start the stack, false = stop it
    ~/restart    std_srvs/Trigger   stop + start (use after changing params)

Topics
    ~/stack_active   std_msgs/Bool     is the stack running right now
    ~/status         std_msgs/String   JSON: uptime, load, CPU temp, throttling

From the Jetson:

    ros2 service call /mini_rov/agent/activate std_srvs/srv/SetBool '{data: true}'
    ros2 service call /mini_rov/agent/restart  std_srvs/srv/Trigger
    ros2 topic echo   /mini_rov/agent/status

Note that the stack is also enabled at boot, so in normal operation nothing has
to be activated at all - the ROV is ready the moment it has power. These
services exist for the abnormal cases: recovering a wedged node, restarting
after a parameter change, or shutting the thrusters' software down entirely
while someone has their hands in the water.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

# Only these exact systemctl verbs are ever invoked, and the sudoers drop-in
# installed by scripts/install_services.sh whitelists precisely this set.
_ALLOWED_ACTIONS = ('start', 'stop', 'restart', 'is-active')


class MiniRovAgent(Node):

    def __init__(self) -> None:
        super().__init__('agent')

        self._unit = self.declare_parameter('unit', 'mini_rov.service').value
        self._timeout = self.declare_parameter('systemctl_timeout', 20.0).value
        # dry_run lets the agent be tested on a machine with no systemd unit.
        self._dry_run = self.declare_parameter('dry_run', False).value
        status_period = self.declare_parameter('status_period', 2.0).value

        self._dry_run_active = False
        self._systemctl = shutil.which('systemctl')
        if self._systemctl is None and not self._dry_run:
            self.get_logger().error(
                'systemctl not found; the agent cannot control the stack')

        self._active_pub = self.create_publisher(Bool, '~/stack_active', 10)
        self._status_pub = self.create_publisher(String, '~/status', 10)

        self._activate_srv = self.create_service(SetBool, '~/activate', self._on_activate)
        self._restart_srv = self.create_service(Trigger, '~/restart', self._on_restart)

        self._timer = self.create_timer(status_period, self._publish_status)

        self.get_logger().info(
            f"Mini ROV agent up, managing '{self._unit}'"
            f"{' (dry run)' if self._dry_run else ''}")

    # ------------------------------------------------------------------ #
    # systemd

    def _systemctl_run(self, action: str) -> tuple[bool, str]:
        if action not in _ALLOWED_ACTIONS:
            return False, f'refusing unknown action {action!r}'

        if self._dry_run:
            if action == 'is-active':
                return self._dry_run_active, 'active' if self._dry_run_active else 'inactive'
            if action in ('start', 'restart'):
                self._dry_run_active = True
            elif action == 'stop':
                self._dry_run_active = False
            return True, f'dry run: {action}'

        if self._systemctl is None:
            return False, 'systemctl unavailable'

        # `sudo -n` so a missing sudoers rule fails immediately and loudly
        # rather than hanging forever on a password prompt no one can answer.
        command = ['sudo', '-n', self._systemctl, action, self._unit]
        try:
            result = subprocess.run(
                command,
                capture_output=True,
                text=True,
                timeout=self._timeout,
                check=False,
            )
        except subprocess.TimeoutExpired:
            return False, f'systemctl {action} timed out after {self._timeout}s'
        except OSError as exc:
            return False, f'could not run systemctl: {exc}'

        output = (result.stdout + result.stderr).strip()
        return result.returncode == 0, output or f'exit {result.returncode}'

    def _is_active(self) -> bool:
        active, _ = self._systemctl_run('is-active')
        return active

    # ------------------------------------------------------------------ #
    # services

    def _on_activate(self, request: SetBool.Request, response: SetBool.Response):
        action = 'start' if request.data else 'stop'
        self.get_logger().warning(f'Jetson requested: {action} {self._unit}')

        ok, output = self._systemctl_run(action)
        if ok:
            # systemctl returns as soon as the unit is queued; give it a moment
            # so the reply reflects reality rather than intent.
            time.sleep(1.0)
            reached = self._is_active() == request.data
            response.success = reached
            response.message = (
                f'{self._unit} is now {"active" if request.data else "inactive"}'
                if reached else
                f'{action} accepted but the unit did not reach the expected state'
            )
        else:
            response.success = False
            response.message = f'{action} failed: {output}'

        self.get_logger().info(response.message)
        self._publish_status()
        return response

    def _on_restart(self, request: Trigger.Request, response: Trigger.Response):
        self.get_logger().warning(f'Jetson requested: restart {self._unit}')
        ok, output = self._systemctl_run('restart')
        if ok:
            time.sleep(2.0)
            ok = self._is_active()
        response.success = ok
        response.message = (
            f'{self._unit} restarted' if ok else f'restart failed: {output}')
        self.get_logger().info(response.message)
        self._publish_status()
        return response

    # ------------------------------------------------------------------ #
    # health

    @staticmethod
    def _read_first_line(path: str) -> str | None:
        try:
            with open(path, 'r') as handle:
                return handle.readline().strip()
        except OSError:
            return None

    def _health(self) -> dict:
        health: dict = {}

        uptime = self._read_first_line('/proc/uptime')
        if uptime:
            health['uptime_s'] = round(float(uptime.split()[0]), 1)

        loadavg = self._read_first_line('/proc/loadavg')
        if loadavg:
            health['load'] = [float(v) for v in loadavg.split()[:3]]

        # Thermal throttling is the usual reason a Pi Zero 2W starts missing
        # control deadlines, so it is worth having on the surface.
        temp = self._read_first_line('/sys/class/thermal/thermal_zone0/temp')
        if temp and temp.lstrip('-').isdigit():
            health['cpu_temp_c'] = round(int(temp) / 1000.0, 1)

        meminfo = {}
        try:
            with open('/proc/meminfo', 'r') as handle:
                for line in handle:
                    key, _, value = line.partition(':')
                    if key in ('MemTotal', 'MemAvailable'):
                        meminfo[key] = int(value.strip().split()[0])
        except OSError:
            pass
        if 'MemAvailable' in meminfo and 'MemTotal' in meminfo:
            health['mem_available_mb'] = round(meminfo['MemAvailable'] / 1024.0)
            health['mem_total_mb'] = round(meminfo['MemTotal'] / 1024.0)

        return health

    def _publish_status(self) -> None:
        active = self._is_active()
        self._active_pub.publish(Bool(data=active))

        status = {'unit': self._unit, 'stack_active': active}
        status.update(self._health())
        self._status_pub.publish(String(data=json.dumps(status, sort_keys=True)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MiniRovAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
