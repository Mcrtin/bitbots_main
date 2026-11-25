# Everything the pages (pages.py) show, in one object, plus what can be derived from it.
#   - display.py (the node) passes on what it receives from other nodes (set_game_controller),
#   - hardware_interfaces.py provides the computer's values, the network and the battery,
#   - update() derives what follows from receive times and keeps the battery history.
# The pages only read the public fields; default values mean "nothing received yet" (None = unknown).
# Everything runs in the node's executor, so there are neither threads nor locks.

import time
from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum, IntEnum

from . import hardware_interfaces as hw

GC_TIMEOUT_S = 3.0  # the game controller counts as connected for this long after the last diagnostics
HW_POLL_S = 1.0
BATTERY_SAMPLE_S = 30.0  # one battery value per 30 s ...
BATTERY_HISTORY = 120  # ... for one hour


# Values of the teaching mode service (bitbots_msgs/srv/SetTeachingMode.srv)
class TeachMode(IntEnum):
    OFF = 0
    HOLD = 1
    TEACH = 2


# The two buttons on the teach page
class TeachButton(Enum):
    TEACH = "teach"
    CHEER = "cheer"


def _round(value: float | None) -> int | None:
    return None if value is None else round(value)


@dataclass
class RobotState:
    clock: Callable[[], float] = field(default=time.monotonic, repr=False)  # time source in seconds
    gc_connected: bool = False

    # Behaviour
    role: str = "-"

    teach_mode: TeachMode = TeachMode.OFF
    teach_button: TeachButton = TeachButton.TEACH  # the selected button on the teach page
    cheering: bool = False  # the cheering animation is playing

    # Battery and its history: one percentage per BATTERY_SAMPLE_S, oldest first
    battery: hw.Battery = field(default_factory=hw.Battery)
    battery_history: list[int] = field(default_factory=list)

    # Computer
    cpu_percent: int | None = None
    cpu_temp_c: int | None = None
    ram_percent: int | None = None
    gpu_percent: int | None = None
    gpu_temp_c: int | None = None
    lan: hw.Link | None = None
    wlan: hw.Wlan | None = None

    def __post_init__(self) -> None:
        self._cpu = hw.CpuMeter()
        self._game_controller = ""  # message of the diagnostic ".../Game Controller", e.g. "Connected"
        self._diagnostics_at: float | None = None  # receive time of the last diagnostics
        self._next_hw_poll = 0.0
        self._last_battery_sample: float | None = None

    # ------------------------------------------------------------- View for the pages

    # IP address for the header: Wi-Fi first, then the wired connection
    @property
    def ip(self) -> str:
        return next((link.ip for link in (self.wlan, self.lan) if link and link.ip), "-")

    # ------------------------------------------------------------- Inputs from the node

    # Diagnostics have arrived; game_controller is the message of the game controller entry ("" if there is none)
    def set_game_controller(self, game_controller: str) -> None:
        self._game_controller = game_controller
        self._diagnostics_at = self.clock()

    # ------------------------------------------------------------- Derived values

    # Once per frame
    def update(self) -> None:
        now = self.clock()
        # The diagnostics of the GC client count as long as diagnostics keep arriving
        fresh = self._diagnostics_at is not None and now - self._diagnostics_at < GC_TIMEOUT_S
        self.gc_connected = self._game_controller == "Connected" and fresh
        if now >= self._next_hw_poll:
            self._next_hw_poll = now + HW_POLL_S
            self._poll_hardware()
            self._sample_battery(now)

    def _sample_battery(self, now: float) -> None:
        percent = self.battery.percent
        if percent is None:
            return
        if self._last_battery_sample is not None and now - self._last_battery_sample < BATTERY_SAMPLE_S:
            return
        self._last_battery_sample = now
        self.battery_history.append(percent)
        del self.battery_history[:-BATTERY_HISTORY]

    def _poll_hardware(self) -> None:
        self.cpu_percent = _round(self._cpu.percent())
        self.ram_percent = _round(hw.ram_percent())
        self.cpu_temp_c = _round(hw.cpu_temperature())
        gpu = hw.gpu()
        self.gpu_percent, self.gpu_temp_c = gpu.percent, _round(gpu.temp_c)
        self.lan, self.wlan = hw.network()
        self.battery = hw.battery()
