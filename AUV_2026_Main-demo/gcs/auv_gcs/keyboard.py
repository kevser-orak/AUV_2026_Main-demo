"""
Keyboard pilot for the Mini ROV.

Deliberately the same key map as `mini_rov_bringup/tools/keyboard_teleop.py`,
so anyone who has flown the ROV on the bench already knows this. The keyboard
drives ONLY the Mini ROV — the 8BitDo keeps the main AUV at the same time, and
the two are independent fields of one control packet.

    w / s      surge forward / back        i / k    heave up / down
    a / d      yaw left / right
    space      all axes to zero            r        ARM
    f          DISARM                      x        EMERGENCY STOP
    - / =      decrease / increase gain

There is no sway key: the vehicle cannot physically strafe. See AXIS_KEYS.

This class holds no Qt types; the window feeds it key press and release events
so it can be unit-reasoned about and reused from any front end.
"""

from __future__ import annotations

from auv_gcs.protocol import Button

# key -> (axis, sign).
#
# NO SWAY. The Mini ROV's four thrusters are two horizontal (surge + yaw) and
# two vertical (heave + roll); nothing pushes it sideways, which is why the Fy
# row of its thruster allocation matrix is all zeros. Offering the pilot a sway
# key would send a demand the allocator silently discards — a control that
# looks live and does nothing is worse than no control at all.
#
# Pitch is likewise unreachable with this layout (the My row is zero too). If a
# thruster is ever added for it, add the axis here and give it j/l, which are
# deliberately left free.
AXIS_KEYS = {
    'w': ('surge', 1.0),
    's': ('surge', -1.0),
    'i': ('heave', 1.0),
    'k': ('heave', -1.0),
    'a': ('yaw', 1.0),
    'd': ('yaw', -1.0),
}

HELP_TEXT = (
    'Mini ROV — w/s surge · a/d yaw · i/k heave · '
    'space zero · r arm · f disarm · x e-stop · -/= gain'
)


class KeyboardPilot:
    """Tracks which movement keys are held and turns them into ROV axes."""

    def __init__(self, gain: float = 0.5, gain_step: float = 0.1):
        self._held: set[str] = set()
        self._gain = gain
        self._gain_step = gain_step
        self._pending_buttons = 0
        self._messages: list[str] = []

    # ------------------------------------------------------------------ #

    @property
    def gain(self) -> float:
        return self._gain

    def press(self, key: str) -> None:
        key = key.lower()

        if key in AXIS_KEYS:
            self._held.add(key)
            return

        if key == ' ':
            self._held.clear()
            self._messages.append('Mini ROV axes zeroed')
        elif key == 'r':
            self._pending_buttons |= Button.MINIROV_ARM
            self._messages.append('Mini ROV ARM requested')
        elif key == 'f':
            self._held.clear()
            self._pending_buttons |= Button.MINIROV_DISARM
            self._messages.append('Mini ROV DISARM requested')
        elif key == 'x':
            self._held.clear()
            self._pending_buttons |= Button.MINIROV_ESTOP
            self._messages.append('Mini ROV EMERGENCY STOP')
        elif key in ('=', '+'):
            self._gain = min(1.0, round(self._gain + self._gain_step, 2))
            self._messages.append(f'Mini ROV gain {self._gain:.1f}')
        elif key == '-':
            self._gain = max(0.1, round(self._gain - self._gain_step, 2))
            self._messages.append(f'Mini ROV gain {self._gain:.1f}')

    def release(self, key: str) -> None:
        self._held.discard(key.lower())

    def release_all(self) -> None:
        """Called when the window loses focus — never leave a thruster latched."""
        self._held.clear()

    # ------------------------------------------------------------------ #

    def poll(self) -> dict:
        """Current ROV axes plus any one-shot button requests."""
        # 'sway' is absent by design — see AXIS_KEYS.
        axes = {'surge': 0.0, 'heave': 0.0, 'yaw': 0.0}
        for key in self._held:
            axis, sign = AXIS_KEYS[key]
            axes[axis] += sign * self._gain

        for axis in axes:
            axes[axis] = max(-1.0, min(1.0, axes[axis]))

        buttons, self._pending_buttons = self._pending_buttons, 0
        axes['buttons'] = buttons
        return axes

    def drain_messages(self) -> list[str]:
        messages, self._messages = self._messages, []
        return messages
