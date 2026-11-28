# Everything the pages (pages.py) show, in one object, plus what can be derived from it.
#   - display.py (the node) passes on what it receives from other nodes (set_game_controller, set_battery_*),
#   - hardware_interfaces.py provides the computer's values and the network,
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
BATTERY_TIMEOUT_S = 5.0  # no battery message for this long: voltage, current and temperature are unknown again
BATTERY_SAMPLE_S = 30.0  # one battery voltage per 30 s ...
BATTERY_HISTORY = 120  # ... for one hour
LOW_BATTERY_VOLTAGE = 18.0  # [V] same threshold as battery.voltage_threshold in bitbots_hcm/config/hcm_piplus.yaml
# For the estimate of the remaining time: the voltage counts as a linear scale from LOW_BATTERY_VOLTAGE (empty) to
# BATTERY_FULL_V (full), and the energy in between is BATTERY_CAPACITY_WH, spent at the averaged power draw.
BATTERY_FULL_V = 25.2  # [V] a fully charged 6S Li-ion pack, 4.2 V per cell. ASSUMPTION: adjust to the real pack
BATTERY_CAPACITY_WH = (
    97.0  # [Wh] specification of the Mini Pi+ battery (vendor documentation)
)
POWER_AVERAGE_S = 120.0  # time constant of the averaged power draw
MIN_POWER_FOR_ESTIMATE_W = 5.0  # below this (standing idle) there is no useful estimate


# Values of the teaching mode service (bitbots_msgs/srv/SetTeachingMode.srv)
class TeachMode(IntEnum):
    OFF = 0
    HOLD = 1
    ON = 2


# The two buttons on the teach page
class TeachButton(Enum):
    TEACH = "teach"
    CHEER = "cheer"


# Battery as reported by the BMS over CAN (power_node publishes it as topics); None = unknown
@dataclass
class Battery:
    voltage_v: float | None = None
    current_a: float | None = None  # magnitude, direction does not matter
    temp_c: float | None = None
    bms_error: int | None = None  # 0 = no error

    @property
    def power_w(self) -> float | None:
        return (
            None
            if self.voltage_v is None or self.current_a is None
            else self.voltage_v * self.current_a
        )


def _round(value: float | None) -> int | None:
    return None if value is None else round(value)


@dataclass
class RobotState:
    clock: Callable[[], float] = field(
        default=time.monotonic, repr=False
    )  # time source in seconds
    gc_connected: bool = False

    # Behaviour
    role: str = "-"

    teach_mode: TeachMode = TeachMode.OFF
    teach_button: TeachButton = (
        TeachButton.TEACH
    )  # the selected button on the teach page
    cheering: bool = False  # the cheering animation is playing

    # Battery and the history of its voltage [V]: one value per BATTERY_SAMPLE_S, oldest first
    battery: Battery = field(default_factory=Battery)
    voltage_history: list[float] = field(default_factory=list)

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
        self._game_controller = (
            ""  # message of the diagnostic ".../Game Controller", e.g. "Connected"
        )
        self._diagnostics_at: float | None = (
            None  # receive time of the last diagnostics
        )
        self._next_hw_poll = 0.0
        self._battery_at: float | None = (
            None  # receive time of the last battery voltage
        )
        self._power_avg: float | None = (
            None  # power draw [W], smoothed over about POWER_AVERAGE_S
        )
        self._power_avg_at: float | None = None
        self._last_battery_sample: float | None = None

    # ------------------------------------------------------------- View for the pages

    # IP address for the header: Wi-Fi first, then the wired connection
    @property
    def ip(self) -> str:
        return next(
            (link.ip for link in (self.wlan, self.lan) if link and link.ip), "-"
        )

    # Estimated time until the battery is empty (LOW_BATTERY_VOLTAGE) in seconds at the recent average power draw;
    # None while the voltage or the power is unknown or the robot is nearly idle. Only a rough guess: the voltage of a
    # Li-ion pack is not linear in its charge and sags under load.
    @property
    def battery_time_left_s(self) -> float | None:
        voltage, power = self.battery.voltage_v, self._power_avg
        if voltage is None or power is None or power < MIN_POWER_FOR_ESTIMATE_W:
            return None
        charge = (voltage - LOW_BATTERY_VOLTAGE) / (
            BATTERY_FULL_V - LOW_BATTERY_VOLTAGE
        )
        return min(1.0, max(0.0, charge)) * BATTERY_CAPACITY_WH / power * 3600

    # ------------------------------------------------------------- Inputs from the node

    # Diagnostics have arrived; game_controller is the message of the game controller entry ("" if there is none)
    def set_game_controller(self, game_controller: str) -> None:
        self._game_controller = game_controller
        self._diagnostics_at = self.clock()

    # Messages of the BMS (topics battery_voltage, battery_current, battery_temperature, bms_error). The voltage is
    # the one that counts as "the BMS is talking".
    def set_battery_voltage(self, volts: float) -> None:
        self.battery.voltage_v = volts
        self._battery_at = self.clock()

    def set_battery_current(self, amps: float) -> None:
        self.battery.current_a = abs(amps)

    def set_battery_temperature(self, celsius: float) -> None:
        self.battery.temp_c = celsius

    def set_bms_error(self, code: int) -> None:
        self.battery.bms_error = code

    # ------------------------------------------------------------- Derived values

    # Once per frame
    def update(self) -> None:
        now = self.clock()
        # The diagnostics of the GC client count as long as diagnostics keep arriving
        fresh = (
            self._diagnostics_at is not None
            and now - self._diagnostics_at < GC_TIMEOUT_S
        )
        self.gc_connected = self._game_controller == "Connected" and fresh
        if now >= self._next_hw_poll:
            self._next_hw_poll = now + HW_POLL_S
            self._poll_hardware()
        if self._battery_at is None or now - self._battery_at > BATTERY_TIMEOUT_S:
            self.battery.voltage_v = self.battery.current_a = self.battery.temp_c = (
                None  # the BMS error stays
            )
        self._sample_battery(now)
        self._average_power(now)

    def _average_power(self, now: float) -> None:
        power = self.battery.power_w
        if power is None:
            self._power_avg = self._power_avg_at = None
            return
        if self._power_avg is None or self._power_avg_at is None:
            self._power_avg = power
        else:
            self._power_avg += min(
                1.0, (now - self._power_avg_at) / POWER_AVERAGE_S
            ) * (power - self._power_avg)
        self._power_avg_at = now

    def _sample_battery(self, now: float) -> None:
        voltage = self.battery.voltage_v
        if voltage is None:
            return
        if (
            self._last_battery_sample is not None
            and now - self._last_battery_sample < BATTERY_SAMPLE_S
        ):
            return
        self._last_battery_sample = now
        self.voltage_history.append(voltage)
        del self.voltage_history[:-BATTERY_HISTORY]

    def _poll_hardware(self) -> None:
        self.cpu_percent = _round(self._cpu.percent())
        self.ram_percent = _round(hw.ram_percent())
        self.cpu_temp_c = _round(hw.cpu_temperature())
        gpu = hw.gpu()
        self.gpu_percent, self.gpu_temp_c = gpu.percent, _round(gpu.temp_c)
        self.lan, self.wlan = hw.network()
