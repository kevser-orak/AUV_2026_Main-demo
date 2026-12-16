# Copyright 2026 Huma AUV
"""
Tests for the remote activation agent.

The agent runs `sudo systemctl ...` on the real Pi, so these tests drive it in
`dry_run` mode and stub the subprocess layer. What matters here is the command
construction and the guard rails - an agent that is reachable over the tether
must never be able to run an arbitrary systemctl verb.
"""

import os
import sys

import pytest
import rclpy
from std_srvs.srv import SetBool, Trigger

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))

from mini_rov_agent import _ALLOWED_ACTIONS, MiniRovAgent  # noqa: E402,I100

# Keep the agent off any real DDS traffic on this machine.
os.environ.setdefault('ROS_DOMAIN_ID', str(1 + os.getpid() % 100))


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def agent(ros):
    node = MiniRovAgent()
    node.set_parameters([rclpy.parameter.Parameter('dry_run', value=True)])
    node._dry_run = True
    yield node
    node.destroy_node()


def test_only_whitelisted_actions_exist():
    # The sudoers drop-in grants exactly these four verbs on one unit. If this
    # list ever grows, /etc/sudoers.d/mini_rov-agent must grow with it.
    assert set(_ALLOWED_ACTIONS) == {'start', 'stop', 'restart', 'is-active'}


def test_unknown_action_is_refused(agent):
    ok, message = agent._systemctl_run('poweroff')
    assert ok is False
    assert 'refusing' in message


@pytest.mark.parametrize('action', ['poweroff', 'reboot', 'disable', 'mask', '', 'start;rm'])
def test_dangerous_actions_are_refused(agent, action):
    ok, _ = agent._systemctl_run(action)
    assert ok is False


def test_activate_starts_and_stops_the_stack(agent):
    assert agent._is_active() is False

    response = agent._on_activate(SetBool.Request(data=True), SetBool.Response())
    assert response.success is True
    assert agent._is_active() is True

    response = agent._on_activate(SetBool.Request(data=False), SetBool.Response())
    assert response.success is True
    assert agent._is_active() is False


def test_restart_leaves_the_stack_running(agent):
    response = agent._on_restart(Trigger.Request(), Trigger.Response())
    assert response.success is True
    assert agent._is_active() is True


def test_health_reports_usable_numbers(agent):
    health = agent._health()
    # /proc/uptime and /proc/loadavg exist on every Linux host, including CI.
    assert health['uptime_s'] > 0
    assert len(health['load']) == 3
    if 'mem_total_mb' in health:
        assert health['mem_total_mb'] > 0
        assert health['mem_available_mb'] <= health['mem_total_mb']


def test_status_publishes_valid_json(agent):
    import json

    received = []
    sub = agent.create_subscription(
        __import__('std_msgs.msg', fromlist=['String']).String,
        '/mini_rov/agent/status' if agent.get_namespace() == '/mini_rov'
        else f'{agent.get_name()}/status',
        received.append, 10)
    try:
        agent._publish_status()
        for _ in range(20):
            rclpy.spin_once(agent, timeout_sec=0.05)
            if received:
                break
    finally:
        agent.destroy_subscription(sub)

    assert received, 'agent never published a status message'
    payload = json.loads(received[-1].data)
    assert payload['unit'] == 'mini_rov.service'
    assert isinstance(payload['stack_active'], bool)


def test_default_unit_matches_the_installed_service_name(agent):
    # If these drift apart the agent silently manages a unit that does not
    # exist, and every activate call fails with an unhelpful message.
    assert agent._unit == 'mini_rov.service'

    units = os.path.join(os.path.dirname(__file__), '..', 'systemd', 'mini_rov.service')
    assert os.path.exists(units), 'mini_rov.service unit file is missing'


def test_sudoers_template_covers_every_allowed_action():
    sudoers = os.path.join(
        os.path.dirname(__file__), '..', 'systemd', 'mini_rov-agent.sudoers')
    with open(sudoers, 'r') as handle:
        content = handle.read()

    for action in _ALLOWED_ACTIONS:
        assert f'systemctl {action} mini_rov.service' in content, (
            f"sudoers rule is missing '{action}'; the agent would fail at runtime")

    # And must not hand out a blanket grant.
    assert 'ALL=(root) NOPASSWD: ALL' not in content
    assert '/usr/bin/systemctl *' not in content
