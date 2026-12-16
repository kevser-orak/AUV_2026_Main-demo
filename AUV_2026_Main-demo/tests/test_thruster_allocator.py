"""
Numerical tests for the thruster allocator.

These check the maths directly against the TAM in auv_system.yaml rather than
spinning the node, because what matters is whether a commanded wrench comes out
of the six motors as the wrench that was asked for.
"""
import numpy as np
import pytest
import yaml
import os

CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      'ros2_ws', 'src', 'auv_core', 'config', 'auv_system.yaml')


@pytest.fixture(scope='module')
def tam():
    with open(CONFIG) as fh:
        cfg = yaml.safe_load(fh)
    flat = cfg['/**/thruster_allocator_node']['ros__parameters']['tam']
    return np.array(flat, dtype=float).reshape(6, 6)


def allocate(tam, tau, max_force=30.0, min_force=-30.0):
    """Reproduces ThrusterAllocatorNode.apply_wrench."""
    forces = np.linalg.pinv(tam).dot(np.asarray(tau, dtype=float))

    max_ratio = 1.0
    for f in forces:
        if f > 0 and max_force > 0:
            max_ratio = max(max_ratio, f / max_force)
        elif f < 0 and min_force < 0:
            max_ratio = max(max_ratio, f / min_force)

    scaled = np.clip(forces / max_ratio, min_force, max_force)
    return np.array([f / max_force if f >= 0 else f / abs(min_force) for f in scaled])


def test_tam_is_well_conditioned(tam):
    """A near-singular TAM makes the pseudo-inverse produce enormous commands."""
    cond = np.linalg.cond(tam)
    assert cond < 100.0, f'TAM condition number is {cond:.1f} — allocation is ill-posed'


def test_tam_has_six_independent_rows(tam):
    rank = np.linalg.matrix_rank(tam)
    assert rank == 6, f'TAM rank is {rank}, so some DOF cannot be commanded at all'


@pytest.mark.parametrize('dof,name', [
    (0, 'surge'), (1, 'sway'), (2, 'heave'),
    (3, 'roll'), (4, 'pitch'), (5, 'yaw'),
])
def test_each_dof_is_reproduced(tam, dof, name):
    """Allocating a unit wrench and pushing it back through T must return it."""
    tau = np.zeros(6)
    tau[dof] = 5.0
    forces = np.linalg.pinv(tam).dot(tau)
    achieved = tam.dot(forces)
    assert achieved[dof] == pytest.approx(5.0, rel=1e-6), (
        f'{name} demand of 5.0 achieved {achieved[dof]:.3f}')


def test_pure_yaw_does_not_leak_into_surge(tam):
    """The visual servo commands surge and yaw together; leakage would fight it."""
    forces = np.linalg.pinv(tam).dot(np.array([0., 0., 0., 0., 0., 4.0]))
    achieved = tam.dot(forces)
    assert abs(achieved[0]) < 1e-6, f'pure yaw produced {achieved[0]:.3f} N of surge'
    assert abs(achieved[1]) < 1e-6, f'pure yaw produced {achieved[1]:.3f} N of sway'


def test_visual_servo_wrench_allocates_sanely(tam):
    """The exact wrench shape the visual servo emits: surge + yaw."""
    cmds = allocate(tam, [8.0, 0.0, 0.0, 0.0, 0.0, -4.0])
    assert len(cmds) == 6
    assert np.all(np.abs(cmds) <= 1.0 + 1e-9), f'commands out of range: {cmds}'
    assert np.any(np.abs(cmds) > 0.01), 'the allocator produced essentially nothing'


def test_saturation_scales_proportionally_and_preserves_direction(tam):
    """
    Over-demand must scale all six motors together, not clip them individually
    — clipping changes the *direction* of the resulting wrench.
    """
    modest = allocate(tam, [10.0, 0.0, 0.0, 0.0, 0.0, 2.0])
    huge = allocate(tam, [1000.0, 0.0, 0.0, 0.0, 0.0, 200.0])

    assert np.all(np.abs(huge) <= 1.0 + 1e-9), f'saturated output escaped range: {huge}'

    # Same direction, just longer: the unit vectors must match.
    a = modest / np.linalg.norm(modest)
    b = huge / np.linalg.norm(huge)
    assert np.allclose(a, b, atol=1e-6), (
        'saturation distorted the wrench direction')


def test_zero_wrench_gives_zero_thrust(tam):
    assert np.allclose(allocate(tam, np.zeros(6)), 0.0)


def test_commands_stay_normalised_across_random_wrenches(tam):
    rng = np.random.default_rng(20260818)
    for _ in range(500):
        tau = rng.uniform(-40, 40, size=6)
        cmds = allocate(tam, tau)
        assert np.all(np.isfinite(cmds))
        assert np.all(np.abs(cmds) <= 1.0 + 1e-9), f'{tau} -> {cmds}'
