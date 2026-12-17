"""ESP32 joystick serial lines -> one normalized axis.

The ESP32 prints text lines with numbers in them, for example "2048,1890,1" or
"X: 2048 Y: 1890 SW: 1". parse_numbers() pulls out the numbers, and axis_index
picks the joystick's up/down axis.

AxisNormalizer maps the raw value to -1 (fully down) .. 0 (center) .. +1 (fully up):
the center is the stick's rest value (captured from the first samples), and each
side is scaled by the farthest value seen on that side, so one full push up and
down calibrates it whatever the ADC actually reaches. A small deadzone around the
center reads exactly 0, so a resting stick keeps the thumb exactly in the middle.
"""

import re
from typing import List, Optional

_NUMBER = re.compile(r"-?\d+(?:\.\d+)?")
# The lab ESP32 firmware prints only these words, and only when the state changes.
STATE_WORDS = {"UP": 1.0, "CENTER": 0.0, "MIDDLE": 0.0, "DOWN": -1.0}


def parse_state_word(line: str):
    """'UP' / 'CENTER' / 'DOWN' (whole line) -> +1 / 0 / -1, else None."""
    return STATE_WORDS.get(line.strip().upper())


def parse_numbers(line: str) -> List[float]:
    return [float(v) for v in _NUMBER.findall(line)]


class AxisNormalizer:
    def __init__(self, deadzone: float = 0.08, min_span: float = 300.0,
                 center_samples: int = 10, invert: bool = False,
                 center: Optional[float] = None) -> None:
        self.deadzone = deadzone
        self.min_span = min_span  # raw units a side must cover before it counts as calibrated
        self.center_samples = center_samples
        self.invert = invert
        self.center = center
        self._center_buffer: List[float] = []
        self.high: Optional[float] = None  # farthest raw value seen above center
        self.low: Optional[float] = None  # farthest raw value seen below center

    @property
    def ready(self) -> bool:
        return self.center is not None

    def recenter(self) -> None:
        self.center = None
        self._center_buffer = []
        self.high = self.low = None

    def update(self, raw: float) -> Optional[float]:
        if self.center is None:
            self._center_buffer.append(raw)
            if len(self._center_buffer) < self.center_samples:
                return None
            ordered = sorted(self._center_buffer)
            self.center = ordered[len(ordered) // 2]
        c = self.center
        self.high = max(self.high if self.high is not None else c + self.min_span, raw)
        self.low = min(self.low if self.low is not None else c - self.min_span, raw)
        if raw >= c:
            value = (raw - c) / (self.high - c)
        else:
            value = -(c - raw) / (c - self.low)
        value = max(-1.0, min(1.0, value))
        if abs(value) < self.deadzone:
            value = 0.0
        else:  # rescale so the output still reaches +-1 at the ends
            sign = 1.0 if value > 0 else -1.0
            value = sign * (abs(value) - self.deadzone) / (1.0 - self.deadzone)
        return -value if self.invert else value


def axis_to_thumb_curl(axis: float) -> float:
    """+1 (stick up) -> 0 (thumb open/up), 0 -> 0.5, -1 (stick down) -> 1 (thumb folded)."""
    return max(0.0, min(1.0, 0.5 - 0.5 * axis))
