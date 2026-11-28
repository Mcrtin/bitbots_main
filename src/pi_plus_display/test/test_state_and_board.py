# Tests for the pages and RobotState; run without ROS and without the board

import pytest

from pi_plus_display import pages
from pi_plus_display.hardware_interfaces import Gpu, Link, Wlan
from pi_plus_display.pages import HOME_PAGE, STATUS_PAGES, render_status, wifi_level
from pi_plus_display.state import (
    BATTERY_CAPACITY_WH,
    BATTERY_FULL_V,
    BATTERY_HISTORY,
    BATTERY_SAMPLE_S,
    BATTERY_TIMEOUT_S,
    LOW_BATTERY_VOLTAGE,
    POWER_AVERAGE_S,
    Battery,
    RobotState,
    TeachButton,
    TeachMode,
)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _full_state():
    s = RobotState(gc_connected=True, role="STRIKER")
    s.battery = Battery(23.4, 3.2, 31.0, 0)
    s.voltage_history = [25.2 - i * 0.015 for i in range(120)]
    s.cpu_percent, s.cpu_temp_c, s.ram_percent, s.gpu_percent, s.gpu_temp_c = 63, 71, 48, 35, 55
    s.lan = Link("eth0", True, "192.168.100.23")
    s.wlan = Wlan("wlan0", True, "172.20.1.13", "HULKs-Robots-5G", -58)
    return s


def _page(page, state):
    return render_status(state, STATUS_PAGES.index(page)).tobytes()


# ------------------------------------------------------------- Pages


def test_all_status_pages_render_empty_and_full():
    for state in (RobotState(), _full_state()):
        for i in range(len(STATUS_PAGES)):
            img = render_status(state, i)
            assert img.size == (128, 64) and img.mode == "1"
            assert img.getbbox() is not None


def test_status_page_is_in_the_middle_with_two_pages_on_each_side():
    assert len(STATUS_PAGES) == 5
    assert STATUS_PAGES[2] is pages.page_behavior and HOME_PAGE == 2
    assert STATUS_PAGES[0] is pages.page_teach  # the teach page is the first one


def test_removed_pages_are_gone():
    names = {page.__name__ for page in STATUS_PAGES}
    assert names.isdisjoint({"page_field", "page_motors", "page_load", "page_load_history"})


def test_status_page_shows_role_gc_icon_and_ip():
    s = _full_state()
    base = _page(pages.page_behavior, s)
    s.gc_connected = False
    assert _page(pages.page_behavior, s) != base  # check mark vs cross
    s.gc_connected = True
    s.role = "GOALIE"
    assert _page(pages.page_behavior, s) != base
    s.role = "STRIKER"
    s.wlan = Wlan("wlan0", True, "10.0.0.2", "X", -50)
    assert _page(pages.page_behavior, s) != base


def test_status_page_ip_is_big_when_it_fits_and_smaller_when_not():
    from pi_plus_display.widgets import BIG, W

    short, long = "172.20.1.13", "255.255.255.255"
    assert BIG.width(short) <= W < BIG.width(long)
    s = _full_state()
    for ip in (short, long, "-"):
        s.wlan = Wlan("wlan0", True, ip, "X", -50)
        assert render_status(s, HOME_PAGE).getbbox() is not None


def test_longest_role_does_not_touch_the_gc_icon():
    from pi_plus_display.widgets import BIG, W

    longest = max(BIG.width(role) for role in ("UNDEFINED", "IDLING", "OTHER", "STRIKER", "SUPPORTER", "DEFENDER", "GOALIE"))
    assert longest < W - 14


def test_ip_comes_from_wlan_then_lan():
    assert RobotState().ip == "-"
    s = _full_state()
    assert s.ip == "172.20.1.13"
    s.wlan = Wlan("wlan0", False)
    assert s.ip == "192.168.100.23"
    s.lan = None
    assert s.ip == "-"


def test_wifi_level_from_signal_strength():
    assert [wifi_level(v) for v in (None, -95, -81, -80, -71, -70, -61, -60, -30)] == [0, 0, 0, 1, 1, 2, 2, 3, 3]


def test_network_page_shows_signal_name_and_connection_state():
    base = _full_state()
    shown = {}
    for name, wlan in {
        "strong": Wlan("wlan0", True, "1.2.3.4", "Net", -50),
        "weak": Wlan("wlan0", True, "1.2.3.4", "Net", -85),
        "other_name": Wlan("wlan0", True, "1.2.3.4", "Other", -50),
        "disconnected": Wlan("wlan0", False),
        "none": None,
    }.items():
        base.wlan = wlan
        shown[name] = _page(pages.page_network, base)
    assert len(set(shown.values())) == len(shown)  # every case looks different
    base.wlan = Wlan("wlan0", True, "1.2.3.4", None, None)  # up, but no network name: the same as disconnected
    assert _page(pages.page_network, base) == shown["disconnected"]
    lan_down = _full_state()
    lan_down.lan = Link("eth0", False)
    assert _page(pages.page_network, lan_down) != _page(pages.page_network, _full_state())


def test_long_network_names_are_shortened_to_fit():
    from pi_plus_display.widgets import NORMAL, W

    assert NORMAL.width(pages._fit(NORMAL, "A very long network name 5GHz", W - 18)) <= W - 18
    assert pages._fit(NORMAL, "short", W - 18) == "short"
    s = _full_state()
    s.wlan = Wlan("wlan0", True, "1.2.3.4", "A very long network name 5GHz and more", -50)
    assert render_status(s, STATUS_PAGES.index(pages.page_network)).getbbox() is not None


def test_system_page_shows_gpu_values():
    s = _full_state()
    base = _page(pages.page_system, s)
    s.gpu_percent, s.gpu_temp_c = 90, 80
    assert _page(pages.page_system, s) != base
    s.gpu_percent = s.gpu_temp_c = None  # unknown renders too
    assert _page(pages.page_system, s) != base


def test_system_page_no_longer_shows_battery_stats():
    s = _full_state()
    base = _page(pages.page_system, s)
    s.battery = Battery(s.battery.voltage_v, 9.9, 50.0, 0)  # same voltage (the header shows it), other stats
    assert _page(pages.page_system, s) == base


def test_header_shows_the_battery_voltage():
    s = _full_state()
    base = _page(pages.page_behavior, s)
    s.battery.voltage_v = 21.7
    assert _page(pages.page_behavior, s) != base
    s.battery.voltage_v = None  # no BMS message: "--"
    assert _page(pages.page_behavior, s) != base


def test_battery_page_shows_history_stats_and_bms_error():
    s = _full_state()
    base = _page(pages.page_battery, s)
    s.voltage_history = [24.0] * 10
    assert _page(pages.page_battery, s) != base  # history changes the graph
    s.voltage_history = []
    empty = _page(pages.page_battery, s)  # "NO DATA"
    s.battery = Battery(s.battery.voltage_v, 9.9, 50.0, 0)  # other stats
    assert _page(pages.page_battery, s) != empty
    shown = _page(pages.page_battery, s)
    s.battery.bms_error = 3
    assert _page(pages.page_battery, s) != shown


def _graph_top(img, x):  # y of the highest lit pixel in a column of the graph
    return next(y for y in range(12, 39) if img.getpixel((x, y)))


def test_battery_graph_is_right_aligned_higher_voltage_is_higher_and_the_scale_follows_the_data():
    s = _full_state()
    index = STATUS_PAGES.index(pages.page_battery)
    s.voltage_history = [20.0] * 60 + [24.0] * 60  # the older half is lower
    img = render_status(s, index)
    assert _graph_top(img, 127) < _graph_top(img, 40)  # the newest value is at the right edge, higher is higher
    s.voltage_history = [20.0] * 60 + [30.0] * 60  # far above the usual range: the scale grows with the data
    assert 12 <= _graph_top(render_status(s, index), 127) <= 38
    s.voltage_history = [24.0]
    one = _page(pages.page_battery, s)
    s.voltage_history = [24.0, 24.0]
    assert _page(pages.page_battery, s) != one  # a line instead of a point


def test_battery_page_shows_the_time_left_and_unknown_as_dashes(hardware):
    with_time = _full_state()
    with_time.set_battery_voltage(24.0)  # a received message, so update() keeps the values
    with_time.update()
    assert with_time.battery_time_left_s is not None
    without = _full_state()
    without.set_battery_voltage(24.0)
    without.battery.current_a = None  # no current: no power and no estimate
    without.update()
    assert without.battery_time_left_s is None
    assert _page(pages.page_battery, without) != _page(pages.page_battery, with_time)


def test_duration_text():
    assert pages._duration(0) == "0M"
    assert pages._duration(42 * 60) == "42M"
    assert pages._duration(59 * 60 + 40) == "1H00M"  # rounds to whole minutes first
    assert pages._duration(95 * 60) == "1H35M"
    assert pages._duration(9 * 3600 + 59 * 60) == "9H59M"
    assert pages._duration(10 * 3600) == ">9H"


def test_the_low_battery_threshold_is_drawn_as_a_dashed_line():
    s = _full_state()
    s.voltage_history = [24.0]
    img = render_status(s, STATUS_PAGES.index(pages.page_battery))
    dashed_rows = [y for y in range(12, 38) if sum(img.getpixel((x, y)) for x in range(18, 128)) in range(30, 45)]
    assert len(dashed_rows) == 1  # the line at 18 V: one lit pixel in three


def test_teach_page_shows_mode_selection_cheering_and_the_lock():
    s = _full_state()
    s.gc_connected = False
    seen = {}
    for name, change in {
        "base": {},
        **{f"mode {mode.name}": {"teach_mode": mode} for mode in TeachMode if mode != TeachMode.OFF},
        "cheer selected": {"teach_button": TeachButton.CHEER},
        "cheering": {"teach_button": TeachButton.CHEER, "cheering": True},
        "locked": {"gc_connected": True},
        "locked, cheer selected": {"gc_connected": True, "teach_button": TeachButton.CHEER},
    }.items():
        state = _full_state()
        state.gc_connected = False
        for field, value in change.items():
            setattr(state, field, value)
        seen[name] = _page(pages.page_teach, state)
    assert len(set(seen.values())) == len(seen)  # every state looks different


# ------------------------------------------------------------- RobotState (derived values)

def test_gc_connected_follows_the_diagnostic_and_needs_fresh_diagnostics():
    clock = Clock()
    src = RobotState(clock=clock)
    src.update()
    assert not src.gc_connected  # nothing received
    src.set_game_controller("Connected")
    src.update()
    assert src.gc_connected
    src.set_game_controller("Lost connection to game controller for 7 sec")
    src.update()
    assert not src.gc_connected
    src.set_game_controller("")  # the entry is missing from the diagnostics
    src.update()
    assert not src.gc_connected
    src.set_game_controller("Connected")
    clock.t += 5  # no diagnostics any more
    src.update()
    assert not src.gc_connected


@pytest.fixture
def hardware(monkeypatch):
    from pi_plus_display import hardware_interfaces as hw

    monkeypatch.setattr(hw, "ram_percent", lambda: 47.6)
    monkeypatch.setattr(hw, "cpu_temperature", lambda: 70.4)
    monkeypatch.setattr(hw, "gpu", lambda: Gpu(36, 55.4))
    monkeypatch.setattr(hw, "network", lambda: (Link("eth0", True, "10.0.0.1"), Wlan("wlan0", True, "10.0.0.2", "Net", -60)))
    monkeypatch.setattr(hw.CpuMeter, "percent", lambda self: 12.5)


def test_poll_hardware_fills_the_state(hardware):
    src = RobotState(clock=Clock())
    src.update()
    assert (src.cpu_percent, src.ram_percent, src.cpu_temp_c) == (12, 48, 70)
    assert (src.gpu_percent, src.gpu_temp_c) == (36, 55)
    assert src.lan == Link("eth0", True, "10.0.0.1") and src.wlan is not None and src.wlan.ssid == "Net"


def test_hardware_polled_once_per_second(hardware):
    clock = Clock()
    src = RobotState(clock=clock)
    calls = []
    src._poll_hardware = lambda: calls.append(clock.t)
    src.update()
    src.update()
    clock.t += 1.1
    src.update()
    assert len(calls) == 2


# ------------------------------------------------------------- Battery (messages of the BMS)


def test_battery_setters_and_power(hardware):
    src = RobotState(clock=Clock())
    assert src.battery == Battery() and src.battery.power_w is None
    src.set_battery_voltage(24.0)
    src.set_battery_current(-2.5)  # only the magnitude counts
    src.set_battery_temperature(31.0)
    src.set_bms_error(0)
    src.update()
    assert src.battery == Battery(24.0, 2.5, 31.0, 0) and src.battery.power_w == 60.0


def test_battery_values_become_unknown_when_the_bms_goes_quiet_but_the_error_stays(hardware):
    clock = Clock()
    src = RobotState(clock=clock)
    src.set_battery_voltage(24.0)
    src.set_battery_current(2.0)
    src.set_battery_temperature(30.0)
    src.set_bms_error(4)
    clock.t += BATTERY_TIMEOUT_S - 0.1
    src.update()
    assert src.battery.voltage_v == 24.0
    clock.t += 0.2
    src.update()
    assert (src.battery.voltage_v, src.battery.current_a, src.battery.temp_c) == (None, None, None)
    assert src.battery.bms_error == 4
    src.set_battery_voltage(23.9)  # and it comes back with the next message
    src.update()
    assert src.battery.voltage_v == 23.9


def test_voltage_history_samples_every_30_seconds(hardware):
    clock = Clock()
    src = RobotState(clock=clock)
    src.update()
    assert src.voltage_history == []  # no message yet
    src.set_battery_voltage(24.0)
    src.update()
    assert src.voltage_history == [24.0]
    for _ in range(10):  # 10 s later: nothing new
        clock.t += 1.0
        src.set_battery_voltage(23.9)
        src.update()
    assert src.voltage_history == [24.0]
    clock.t += BATTERY_SAMPLE_S
    src.set_battery_voltage(23.5)  # (a message arrives every few seconds, values older than the timeout are unknown)
    src.update()
    assert src.voltage_history == [24.0, 23.5]


def test_voltage_history_keeps_one_hour_and_skips_quiet_periods(hardware):
    clock = Clock()
    src = RobotState(clock=clock)
    for i in range(BATTERY_HISTORY + 30):
        clock.t += BATTERY_SAMPLE_S
        src.set_battery_voltage(20.0 + i / 100)
        src.update()
    assert len(src.voltage_history) == BATTERY_HISTORY
    assert src.voltage_history[-1] == 20.0 + (BATTERY_HISTORY + 29) / 100
    clock.t += BATTERY_SAMPLE_S * 3  # the BMS is silent: no new samples
    src.update()
    assert src.voltage_history[-1] == 20.0 + (BATTERY_HISTORY + 29) / 100


def test_low_battery_voltage_is_the_one_of_the_hcm():
    assert LOW_BATTERY_VOLTAGE == 18.0  # battery.voltage_threshold in hcm_piplus.yaml


# ------------------------------------------------------------- Time left


def _drawing(volts, amps, clock):
    src = RobotState(clock=clock)
    src.set_battery_voltage(volts)
    src.set_battery_current(amps)
    src.update()
    return src


def test_time_left_is_the_remaining_energy_over_the_power(hardware):
    # full pack: 97 Wh at 50 W
    src = _drawing(BATTERY_FULL_V, 50 / BATTERY_FULL_V, Clock())
    assert src.battery_time_left_s == pytest.approx(BATTERY_CAPACITY_WH / 50 * 3600)
    # half way between empty (18 V) and full: half the energy
    half = (BATTERY_FULL_V + LOW_BATTERY_VOLTAGE) / 2
    assert _drawing(half, 50 / half, Clock()).battery_time_left_s == pytest.approx(BATTERY_CAPACITY_WH / 50 * 1800)


def test_time_left_is_clamped_and_unknown_without_data_or_load(hardware):
    assert _drawing(LOW_BATTERY_VOLTAGE - 1, 5.0, Clock()).battery_time_left_s == 0.0  # below empty
    full = _drawing(BATTERY_FULL_V + 1, 5.0, Clock()).battery_time_left_s
    assert full == pytest.approx(BATTERY_CAPACITY_WH / (5.0 * (BATTERY_FULL_V + 1)) * 3600)  # not more than full
    assert RobotState(clock=Clock()).battery_time_left_s is None
    assert _drawing(24.0, 0.1, Clock()).battery_time_left_s is None  # idle: 2.4 W is below the minimum
    src = RobotState(clock=Clock())
    src.set_battery_voltage(24.0)  # no current message
    src.update()
    assert src.battery_time_left_s is None


def test_the_power_is_averaged_over_a_couple_of_minutes(hardware):
    clock = Clock()
    src = _drawing(24.0, 2.0, clock)  # 48 W
    first = src.battery_time_left_s
    for _ in range(20):  # a short burst of high load barely moves the estimate
        clock.t += 0.1
        src.set_battery_voltage(24.0)
        src.set_battery_current(10.0)
        src.update()
    assert src.battery_time_left_s == pytest.approx(first, rel=0.15)
    for _ in range(int(POWER_AVERAGE_S * 5)):  # a long steady load takes over
        clock.t += 1.0
        src.set_battery_voltage(24.0)
        src.set_battery_current(10.0)
        src.update()
    steady = BATTERY_CAPACITY_WH * (24.0 - LOW_BATTERY_VOLTAGE) / (BATTERY_FULL_V - LOW_BATTERY_VOLTAGE) / 240 * 3600
    assert src.battery_time_left_s == pytest.approx(steady, rel=0.02)


def test_the_average_starts_over_when_the_bms_goes_quiet(hardware):
    clock = Clock()
    src = _drawing(24.0, 2.0, clock)
    clock.t += BATTERY_TIMEOUT_S + 1
    src.update()
    assert src.battery_time_left_s is None
    src.set_battery_voltage(24.0)
    src.set_battery_current(5.0)
    src.update()
    assert src.battery_time_left_s == pytest.approx(
        BATTERY_CAPACITY_WH * (24.0 - LOW_BATTERY_VOLTAGE) / (BATTERY_FULL_V - LOW_BATTERY_VOLTAGE) / 120 * 3600
    )
