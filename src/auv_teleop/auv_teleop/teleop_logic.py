"""Teleop logic with no ROS imports, so plain pytest can test it."""

AXES = ('surge', 'sway', 'heave', 'yaw')

# key -> (axis index, sign). ROS body frame: x forward, y left, z up.
KEYMAP = {
    'w': (0, 1.0), 's': (0, -1.0),  # surge: forward / back
    'q': (1, 1.0), 'e': (1, -1.0),  # sway: strafe left / right
    'r': (2, 1.0), 'f': (2, -1.0),  # heave: up / down
    'a': (3, 1.0), 'd': (3, -1.0),  # yaw: turn left / turn right
}


class KeyTracker:
    """
    Work out which movement keys are being held down.

    A terminal only sends key presses, never releases. While a key is held,
    the OS repeats it ~30 times a second, after a first delay of ~0.5 s.
    So a key counts as held until its repeats stop for a short time.
    """

    def __init__(self, first_press_timeout=0.7, repeat_timeout=0.15):
        self.first_press_timeout = first_press_timeout
        self.repeat_timeout = repeat_timeout
        self._held = {}  # key -> (time last seen, repeating?)

    def _alive(self, key, now):
        last, repeating = self._held[key]
        timeout = self.repeat_timeout if repeating else self.first_press_timeout
        return now - last <= timeout

    def press(self, key, now):
        if key not in KEYMAP:
            return
        axis = KEYMAP[key][0]
        # A new key on the same axis replaces the old one (s cancels w).
        for other in list(self._held):
            if other != key and KEYMAP[other][0] == axis:
                del self._held[other]
        repeating = key in self._held and self._alive(key, now)
        self._held[key] = (now, repeating)

    def clear(self):
        self._held.clear()

    def effort(self, now):
        """Return [surge, sway, heave, yaw], each -1.0, 0.0 or +1.0."""
        for key in list(self._held):
            if not self._alive(key, now):
                del self._held[key]
        effort = [0.0] * len(AXES)
        for key in self._held:
            axis, sign = KEYMAP[key]
            effort[axis] = sign
        return effort


def parse_matrix(flat, num_thrusters):
    """Turn the flat mixing_matrix parameter into one row per thruster."""
    n = len(AXES)
    if len(flat) != num_thrusters * n:
        raise ValueError(
            f'mixing_matrix needs {num_thrusters * n} numbers '
            f'({num_thrusters} thrusters x {n} axes), got {len(flat)}')
    return [[float(v) for v in flat[i * n:(i + 1) * n]] for i in range(num_thrusters)]


def mix(effort, matrix):
    """
    Body effort [surge, sway, heave, yaw] -> one command per thruster.

    If any command is above 1, all are scaled down together, so the robot
    still moves in the asked direction, just slower.
    """
    cmds = [sum(row[j] * effort[j] for j in range(len(effort))) + 0.0 for row in matrix]
    peak = max((abs(c) for c in cmds), default=0.0)
    if peak > 1.0:
        cmds = [c / peak for c in cmds]
    return cmds
