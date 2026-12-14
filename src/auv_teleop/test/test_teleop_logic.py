from auv_teleop.teleop_logic import KeyTracker, mix, parse_matrix
import pytest

FLAT = [
    1.0, -1.0, 0.0, -1.0,
    1.0, 1.0, 0.0, 1.0,
    1.0, 1.0, 0.0, -1.0,
    1.0, -1.0, 0.0, 1.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
]
M = parse_matrix(FLAT, 6)


def test_no_effort_gives_all_zero():
    assert mix([0.0, 0.0, 0.0, 0.0], M) == [0.0] * 6


def test_forward_uses_only_horizontal_thrusters():
    assert mix([0.3, 0.0, 0.0, 0.0], M) == pytest.approx([0.3, 0.3, 0.3, 0.3, 0.0, 0.0])


def test_outputs_never_above_one():
    for effort in ([1, 1, 1, 1], [1, -1, 1, -1], [-1, -1, -1, -1]):
        assert all(abs(c) <= 1.0 for c in mix(effort, M))


def test_wrong_matrix_size_is_rejected():
    with pytest.raises(ValueError):
        parse_matrix(FLAT[:-1], 6)


def test_tap_held_and_release():
    k = KeyTracker(first_press_timeout=0.7, repeat_timeout=0.15)
    k.press('w', 0.0)
    assert k.effort(0.5) == [1.0, 0.0, 0.0, 0.0]   # waiting for key repeat
    for t in (0.55, 0.58, 0.61, 0.64):              # OS key repeat
        k.press('w', t)
    assert k.effort(0.70) == [1.0, 0.0, 0.0, 0.0]   # still held
    assert k.effort(0.80) == [0.0, 0.0, 0.0, 0.0]   # let go -> zero fast


def test_opposite_key_replaces():
    k = KeyTracker()
    k.press('w', 0.0)
    k.press('s', 0.1)
    assert k.effort(0.2) == [-1.0, 0.0, 0.0, 0.0]


def test_space_clears():
    k = KeyTracker()
    k.press('a', 0.0)
    k.clear()
    assert k.effort(0.01) == [0.0, 0.0, 0.0, 0.0]
