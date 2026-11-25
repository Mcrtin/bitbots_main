# Tests for the pages and RobotState; run without ROS and without the board

import pytest

from pi_plus_display import pages
from pi_plus_display.hardware_interfaces import Battery, Gpu, Link, Wlan
from pi_plus_display.pages import HOME_PAGE, STATUS_PAGES, render_status, wifi_level
from pi_plus_display.state import BATTERY_HISTORY, BATTERY_SAMPLE_S, RobotState, TeachButton, TeachMode


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _full_state():
    s = RobotState(gc_connected=True, role="STRIKER")
    s.battery = Battery(23.4, 72, 3.2, 31.0)
    s.battery_history = [100 - i // 4 for i in range(120)]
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
    assert STATUS_PAGES[HOME_PAGE - 1] is pages.page_teach  # the teach page stays right next to STATUS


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
        "no_ssid": Wlan("wlan0", True, "1.2.3.4", None, None),
        "none": None,
    }.items():
        base.wlan = wlan
        shown[name] = _page(pages.page_network, base)
    assert len(set(shown.values())) == len(shown)  # every case looks different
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


def test_system_page_no_longer_shows_battery_values():
    s = _full_state()
    base = _page(pages.page_system, s)
    s.battery = Battery(20.0, 10, 9.9, 50.0)
    s.battery.percent = _full_state().battery.percent  # the header shows the percentage, keep it equal
    assert _page(pages.page_system, s) == base


def test_battery_page_shows_history_and_stats():
    s = _full_state()
    base = _page(pages.page_battery, s)
    s.battery_history = [50] * 10
    assert _page(pages.page_battery, s) != base  # history changes the graph
    s.battery_history = []
    empty = _page(pages.page_battery, s)  # "NO DATA"
    s.battery = Battery(20.0, 72, 9.9, 50.0)  # same percentage, other stats
    assert _page(pages.page_battery, s) != empty


def test_battery_graph_is_right_aligned_and_scaled_to_the_last_hour():
    s = _full_state()
    s.battery_history = [100]
    one = render_status(s, STATUS_PAGES.index(pages.page_battery))
    assert one.getpixel((127, 12)) == 1  # the newest value is at the right edge, 100 % at the top
    s.battery_history = [0]
    zero = render_status(s, STATUS_PAGES.index(pages.page_battery))
    assert zero.getpixel((127, 12)) == 0 and zero.getpixel((127, 38)) == 1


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

    values = {"battery": Battery(23.4, 72, 3.2, 31.0)}
    monkeypatch.setattr(hw, "ram_percent", lambda: 47.6)
    monkeypatch.setattr(hw, "cpu_temperature", lambda: 70.4)
    monkeypatch.setattr(hw, "gpu", lambda: Gpu(36, 55.4))
    monkeypatch.setattr(hw, "network", lambda: (Link("eth0", True, "10.0.0.1"), Wlan("wlan0", True, "10.0.0.2", "Net", -60)))
    monkeypatch.setattr(hw, "battery", lambda: values["battery"])
    monkeypatch.setattr(hw.CpuMeter, "percent", lambda self: 12.5)
    return values


def test_poll_hardware_fills_the_state(hardware):
    src = RobotState(clock=Clock())
    src.update()
    assert (src.cpu_percent, src.ram_percent, src.cpu_temp_c) == (12, 48, 70)
    assert (src.gpu_percent, src.gpu_temp_c) == (36, 55)
    assert src.lan == Link("eth0", True, "10.0.0.1") and src.wlan is not None and src.wlan.ssid == "Net"
    assert src.battery == Battery(23.4, 72, 3.2, 31.0)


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


def test_battery_history_samples_every_30_seconds(hardware):
    clock = Clock()
    src = RobotState(clock=clock)
    src.update()
    assert src.battery_history == [72]
    for _ in range(10):  # 10 s later: nothing new
        clock.t += 1.0
        src.update()
    assert src.battery_history == [72]
    hardware["battery"] = Battery(23.0, 71, 3.2, 31.0)
    clock.t += BATTERY_SAMPLE_S
    src.update()
    assert src.battery_history == [72, 71]


def test_battery_history_keeps_one_hour_and_skips_unknown_values(hardware):
    clock = Clock()
    src = RobotState(clock=clock)
    hardware["battery"] = Battery()  # battery does not report a percentage
    src.update()
    assert src.battery_history == []
    hardware["battery"] = Battery(23.0, 50, None, None)
    for i in range(BATTERY_HISTORY + 30):
        clock.t += BATTERY_SAMPLE_S
        hardware["battery"] = Battery(23.0, i % 100, None, None)
        src.update()
    assert len(src.battery_history) == BATTERY_HISTORY
    assert src.battery_history[-1] == (BATTERY_HISTORY + 29) % 100
