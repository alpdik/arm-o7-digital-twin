import math

from arm_o7_spin.joystick import AxisNormalizer, axis_to_thumb_curl, parse_numbers


def test_parse_formats():
    assert parse_numbers("2048,1890,1") == [2048, 1890, 1]
    assert parse_numbers("X: 2048 Y: 1890 SW: 1") == [2048, 1890, 1]
    assert parse_numbers("y=-0.5") == [-0.5]
    assert parse_numbers("boot ok") == []


def feed(n, values):
    out = None
    for v in values:
        out = n.update(v)
    return out


def test_center_and_full_travel():
    n = AxisNormalizer()
    assert feed(n, [1900] * 9) is None  # still capturing the center
    assert feed(n, [1900]) == 0.0
    assert feed(n, [4095]) == 1.0  # fully up
    assert feed(n, [0]) == -1.0  # fully down
    assert feed(n, [1910]) == 0.0  # deadzone near center
    mid_up = feed(n, [1900 + (4095 - 1900) * 0.5])
    assert 0.4 < mid_up < 0.5


def test_adc_that_never_reaches_the_rails():
    n = AxisNormalizer()
    feed(n, [2000] * 10)
    feed(n, [3500, 600])  # one full push each way on an ADC that tops out early
    assert feed(n, [3500]) == 1.0 and feed(n, [600]) == -1.0


def test_invert():
    n = AxisNormalizer(invert=True)
    feed(n, [2000] * 10)
    assert feed(n, [4095]) == -1.0


def test_thumb_mapping():
    assert axis_to_thumb_curl(1.0) == 0.0  # stick up: thumb open / up
    assert axis_to_thumb_curl(0.0) == 0.5  # center: middle
    assert axis_to_thumb_curl(-1.0) == 1.0  # stick down: thumb folded down


def test_state_words():
    from arm_o7_spin.joystick import parse_state_word
    assert parse_state_word("UP\r") == 1.0
    assert parse_state_word("CENTER") == 0.0
    assert parse_state_word("DOWN") == -1.0
    assert parse_state_word("Push UP and hold for half a second.") is None
    assert axis_to_thumb_curl(parse_state_word("UP")) == 0.0
    assert axis_to_thumb_curl(parse_state_word("DOWN")) == 1.0
