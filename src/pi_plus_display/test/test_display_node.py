# Tests for the node's callbacks (display.py); without a running ROS, see conftest.py

import os
import sys
import types
from types import SimpleNamespace as NS

import pytest

from pi_plus_display import display
from pi_plus_display.pages import HOME_PAGE, STATUS_PAGES, page_teach
from pi_plus_display.state import RobotState, TeachButton, TeachMode


@pytest.fixture
def node():
    n = object.__new__(display.DisplayNode)  # without the rclpy constructor
    n.state = RobotState()
    n.page, n.alarm, n._failed, n._battery_low = HOME_PAGE, None, None, False
    n._low_since, n._last_bms_error = None, 0
    return n


def test_strategy_gives_the_role_named_like_the_message_constant(node):
    node.on_strategy(NS(role=3, action=2))  # the action is not used
    assert node.state.role == "STRIKER"
    for number, name in ((0, "UNDEFINED"), (1, "IDLING"), (4, "SUPPORTER"), (5, "DEFENDER"), (6, "GOALIE")):
        node.on_strategy(NS(role=number, action=0))
        assert node.state.role == name
    node.on_strategy(NS(role=99, action=99))
    assert node.state.role == "?"


def _diag(name, level, message="OK"):
    return NS(name=name, level=bytes([level]), message=message)


GC_ENTRY = "/Robot/Other/Game Controller"


def test_gc_status_comes_from_the_game_controller_diagnostic(node):
    def gc(message):
        return NS(status=[_diag("/Robot", 0), _diag("/Robot/Other", 0), _diag(GC_ENTRY, 0, message)])

    node.on_diagnostics(gc("Connected"))
    node.state.update()
    assert node.state.gc_connected
    node.on_diagnostics(gc("Lost connection to game controller for 7 sec"))
    node.state.update()
    assert not node.state.gc_connected
    node.on_diagnostics(NS(status=[_diag("/Robot", 0)]))  # no game controller entry at all
    node.state.update()
    assert not node.state.gc_connected


def test_empty_diagnostics_change_nothing(node):
    node.on_diagnostics(NS(status=[_diag(GC_ENTRY, 0, "Connected")]))
    node.on_diagnostics(NS(status=[]))
    node.state.update()
    assert node.state.gc_connected


def test_diagnostics_level_may_be_an_int(node):
    node.on_diagnostics(NS(status=[NS(name="/A/B", level=0, message="ok"), NS(name="/A/C", level=0, message="ok")]))
    node.on_diagnostics(NS(status=[NS(name="/A/B", level=2, message="x"), NS(name="/A/C", level=0, message="ok")]))
    assert node.alarm[:3] == ("ERROR", "B", "x")


def _statuses(**levels):
    return NS(status=[_diag("/Robot", max(levels.values(), default=0))] + [
        _diag(f"/Robot/{name}", lvl, "broken") for name, lvl in levels.items()
    ])


def test_no_alarm_for_failures_present_at_first_message(node):
    node.on_diagnostics(_statuses(Camera=2))
    node.on_diagnostics(_statuses(Camera=2))
    assert node.alarm is None


def test_alarm_on_new_error_or_stale_leaf(node):
    node.on_diagnostics(_statuses(Camera=0, Battery=0))
    node.on_diagnostics(_statuses(Camera=2, Battery=0))
    assert node.alarm[:3] == ("ERROR", "Camera", "broken")
    node.joystick("center")
    node.on_diagnostics(_statuses(Camera=2, Battery=3))  # Camera persists, Battery is new
    assert node.alarm[:3] == ("STALE", "Battery", "broken")
    node.joystick("center")
    node.on_diagnostics(_statuses(Camera=2, Battery=3))
    assert node.alarm is None  # nothing new


def test_warn_and_group_do_not_alarm(node):
    node.on_diagnostics(_statuses(Camera=0))
    node.on_diagnostics(_statuses(Camera=1))  # WARN
    assert node.alarm is None
    # only the leaf reports, not the group "/Robot/Servos" above it
    leaf = lambda lvl: NS(status=[_diag("/Robot/Servos", lvl), _diag("/Robot/Servos/ l_calf_joint", lvl, "No CAN data")])  # noqa: E731
    node.on_diagnostics(leaf(0))
    node.on_diagnostics(leaf(2))
    assert node.alarm[:3] == ("ERROR", "l_calf_joint", "No CAN data")


def test_alarm_again_after_recovery(node):
    node.on_diagnostics(_statuses(Camera=0))
    node.on_diagnostics(_statuses(Camera=2))
    node.joystick("center")
    node.on_diagnostics(_statuses(Camera=0))
    node.on_diagnostics(_statuses(Camera=2))
    assert node.alarm is not None


# ------------------------------------------------------------- Joystick, alarm, rendering


def test_joystick_pages_wrap_and_clear_alarm(node):
    node.page = len(STATUS_PAGES) - 1  # the last page
    node.raise_alarm("X", "a", "b")
    node.joystick("right")
    assert node.page == 0 and node.alarm is None  # wraps to the first page, which is the teach page
    node.page = 1
    node.joystick("center")  # no effect outside the teach page
    node.joystick("up")
    assert node.page == 1


def test_left_from_the_first_page_wraps_to_the_last(teach):
    assert teach.page == 0 and STATUS_PAGES[0] is page_teach
    teach.joystick("left")
    assert teach.page == len(STATUS_PAGES) - 1


def test_node_starts_on_the_status_page():
    assert STATUS_PAGES[HOME_PAGE].__name__ == "page_behavior"


def test_render_always_returns_an_image(node, monkeypatch):
    monkeypatch.setattr(display.time, "monotonic", lambda: 0.0)
    node.raise_alarm("ERROR", "a" * 40, "b", seconds=1)
    assert len(node.alarm[1]) == 21  # fits on one line
    for now in (0.0, 0.5, 10.0):  # alarm on, alarm off, expired
        monkeypatch.setattr(display.time, "monotonic", lambda now=now: now)
        assert node.render().size == (128, 64)
    assert node.alarm is None


def test_alarm_blinks_between_alarm_and_status(node, monkeypatch):
    monkeypatch.setattr(display.time, "monotonic", lambda: 0.0)
    node.raise_alarm("NODE", "vision", "down")
    on = node.render()
    monkeypatch.setattr(display.time, "monotonic", lambda: 0.5)
    assert on.tobytes() != node.render().tobytes()


def test_on_frame_handles_keys_and_sends_image(node):
    class Board:
        def __init__(self):
            self.sent = []

        def read_keys(self):
            return ["right"]

        def send_image(self, img):
            self.sent.append(img)

    node.uart = Board()
    node._on_frame()
    assert node.page == HOME_PAGE + 1 and len(node.uart.sent) == 1


def test_uart_errors_are_fatal(node):
    class Broken:
        def __init__(self, fail_on):
            self.fail_on = fail_on

        def read_keys(self):
            if self.fail_on == "read":
                raise OSError("gone")
            return []

        def send_image(self, img):
            if self.fail_on == "write":
                raise OSError("gone")

    for fail_on, text in (("read", "Reading"), ("write", "Sending")):
        node.uart = Broken(fail_on)
        with pytest.raises(display.FatalError, match=text):
            node._on_frame()


# ------------------------------------------------------------- Battery (topics of power_node)


def test_battery_callbacks_fill_the_state(node):
    node.on_battery_voltage(NS(data=24.3))
    node.on_battery_current(NS(data=-3.1))
    node.on_battery_temperature(NS(data=33.5))
    node.on_bms_error(NS(data=0))
    node.state.update()
    b = node.state.battery
    assert (b.voltage_v, b.current_a, b.temp_c, b.bms_error) == (pytest.approx(24.3), pytest.approx(3.1), 33.5, 0)


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(display.time, "monotonic", lambda: now[0])
    return now


def test_low_battery_alarm_after_the_debounce_once_and_again_after_recovery(node, clock):
    node.state.battery.voltage_v = None
    node._alarm_on_low_battery()
    assert node.alarm is None  # unknown is not an alarm
    node.state.battery.voltage_v = 18.5
    node._alarm_on_low_battery()
    assert node.alarm is None  # above the threshold
    node.state.battery.voltage_v = 17.8
    node._alarm_on_low_battery()
    clock[0] += display.LOW_BATTERY_DEBOUNCE_S - 0.1
    node._alarm_on_low_battery()
    assert node.alarm is None  # a short dip, like the HCM it waits
    clock[0] += 0.2
    node._alarm_on_low_battery()
    assert node.alarm[:3] == ("BATTERY", "17.8 V", "please power off")
    node.joystick("center")
    clock[0] += 10
    node.state.battery.voltage_v = 17.5
    node._alarm_on_low_battery()
    assert node.alarm is None  # stays low: only once
    node.state.battery.voltage_v = 23.0  # recovered
    node._alarm_on_low_battery()
    node.state.battery.voltage_v = 17.0
    node._alarm_on_low_battery()
    clock[0] += display.LOW_BATTERY_DEBOUNCE_S
    node._alarm_on_low_battery()
    assert node.alarm is not None


def test_a_dip_that_recovers_within_the_debounce_never_alarms(node, clock):
    node.state.battery.voltage_v = 17.5
    node._alarm_on_low_battery()
    clock[0] += display.LOW_BATTERY_DEBOUNCE_S - 1
    node.state.battery.voltage_v = 19.0
    node._alarm_on_low_battery()
    clock[0] += 2
    node.state.battery.voltage_v = 17.5  # low again: the timer starts over
    node._alarm_on_low_battery()
    clock[0] += display.LOW_BATTERY_DEBOUNCE_S - 1
    node._alarm_on_low_battery()
    assert node.alarm is None


def test_bms_error_raises_an_alarm_when_it_appears_or_changes(node):
    node.state.battery.bms_error = None
    node._alarm_on_bms_error()
    node.state.battery.bms_error = 0
    node._alarm_on_bms_error()
    assert node.alarm is None
    node.state.battery.bms_error = 4
    node._alarm_on_bms_error()
    assert node.alarm[:3] == ("BATTERY", "BMS error 4", "check the battery")
    node.joystick("center")
    node._alarm_on_bms_error()
    assert node.alarm is None  # same code: once
    node.state.battery.bms_error = 8
    node._alarm_on_bms_error()
    assert node.alarm[1] == "BMS error 8"
    node.state.battery.bms_error = 0  # cleared, and the same error would alarm again
    node._alarm_on_bms_error()
    node.joystick("center")
    node.state.battery.bms_error = 8
    node._alarm_on_bms_error()
    assert node.alarm is not None


# ------------------------------------------------------------- Node and protocol together


def test_node_and_board_talk_through_the_protocol(node):
    from pi_plus_display.board import StatusBoardUart
    from pi_plus_display.display_demo import LoopbackSerial

    ser = LoopbackSerial()
    node.uart = StatusBoardUart(ser)
    node._on_frame()
    assert ser.image().tobytes() == node.render().convert("1").tobytes()  # the board shows what the node renders
    ser.press("right")  # board key -> key frame -> page change -> new image
    node._on_frame()
    assert node.page == HOME_PAGE + 1
    assert ser.image().tobytes() == node.render().convert("1").tobytes()


# ------------------------------------------------------------- Error cases: better to exit than to half work


def test_open_serial_errors_are_fatal(tmp_path, monkeypatch):
    with pytest.raises(display.FatalError, match="not set"):
        display.open_serial("", 115200)
    with pytest.raises(display.FatalError, match="does not exist.*demo:=true"):
        display.open_serial(str(tmp_path / "ttyX"), 115200)
    port = tmp_path / "ttyS"
    port.write_text("")
    port.chmod(0o000)
    if os.geteuid() != 0:  # as root there are no permission problems
        with pytest.raises(display.FatalError, match="dialout"):
            display.open_serial(str(port), 115200)
    port.chmod(0o600)

    monkeypatch.setitem(sys.modules, "serial", None)  # not installed
    with pytest.raises(display.FatalError, match="pyserial"):
        display.open_serial(str(port), 115200)

    fake = types.ModuleType("serial")
    def boom(*args, **kwargs):
        raise OSError("port busy")
    fake.Serial = boom
    monkeypatch.setitem(sys.modules, "serial", fake)
    with pytest.raises(display.FatalError, match="cannot be opened.*port busy"):
        display.open_serial(str(port), 115200)

    opened = []
    fake.Serial = lambda *args, **kwargs: opened.append((args, kwargs)) or "port"
    assert display.open_serial(str(port), 9600) == "port"
    assert opened == [((str(port), 9600), {"timeout": 0, "write_timeout": 0.1})]


def _run_main(monkeypatch, capsys, *, node_factory, spin):
    fake_rclpy = types.SimpleNamespace(init=lambda args=None: None, spin=spin, try_shutdown=lambda: None)
    monkeypatch.setattr(display, "rclpy", fake_rclpy)
    monkeypatch.setattr(display, "DisplayNode", node_factory)
    with pytest.raises(SystemExit) as exit_info:
        display.main()
    return exit_info.value.code, capsys.readouterr().err


class _FakeNode:
    fatal_error = None
    destroyed = False

    def destroy_node(self):
        self.destroyed = True


def test_main_prints_the_error_and_exits_with_1(monkeypatch, capsys):
    def factory():
        raise display.FatalError("port gone")

    code, err = _run_main(monkeypatch, capsys, node_factory=factory, spin=lambda node: None)
    assert code == 1 and "FATAL: port gone" in err

    node = _FakeNode()

    def spin(n):
        raise display.FatalError("UART broken")

    code, err = _run_main(monkeypatch, capsys, node_factory=lambda: node, spin=spin)
    assert code == 1 and "FATAL: UART broken" in err and node.destroyed


def test_main_reports_errors_from_the_demo_window_thread(monkeypatch, capsys):
    node = _FakeNode()

    def spin(n):
        n.fatal_error = "Demo window: no screen"
        raise KeyboardInterrupt  # this is how the window interrupts the main thread

    code, err = _run_main(monkeypatch, capsys, node_factory=lambda: node, spin=spin)
    assert code == 1 and "no screen" in err


def test_main_exits_quietly_on_ctrl_c(monkeypatch, capsys):
    node = _FakeNode()

    def spin(n):
        raise KeyboardInterrupt

    monkeypatch.setattr(display, "rclpy", types.SimpleNamespace(init=lambda args=None: None, spin=spin, try_shutdown=lambda: None))
    monkeypatch.setattr(display, "DisplayNode", lambda: node)
    display.main()  # no SystemExit
    assert capsys.readouterr().err == "" and node.destroyed


# ------------------------------------------------------------- Teach mode


class _Future:
    def __init__(self):
        self.callbacks = []

    def add_done_callback(self, callback):
        self.callbacks.append(callback)

    def finish(self, result=None, error=None):
        self._result, self._error = result, error
        for callback in self.callbacks:
            callback(self)

    def result(self):
        if self._error:
            raise self._error
        return self._result


class _TeachClient:
    def __init__(self, ready=True):
        self.ready, self.requests, self.futures = ready, [], []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request.state)
        self.futures.append(_Future())
        return self.futures[-1]


class _AnimationClient:
    def __init__(self, ready=True):
        self.ready, self.goals, self.futures = ready, [], []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        self.goals.append((goal.animation, goal.hcm))
        self.futures.append(_Future())
        return self.futures[-1]


def _goal_handle(accepted=True):
    result = _Future()
    return NS(accepted=accepted, get_result_async=lambda: result), result


@pytest.fixture
def teach(node, monkeypatch):
    # the ROS types are not importable here: stand-ins with plain request and goal objects
    monkeypatch.setattr(display, "SetTeachingMode", types.SimpleNamespace(Request=lambda: NS(state=None)))
    monkeypatch.setattr(display, "PlayAnimation", types.SimpleNamespace(Goal=lambda: NS(animation=None, hcm=None)))
    node._teach_client = _TeachClient()
    node._animation_client = _AnimationClient()
    node.page = STATUS_PAGES.index(page_teach)
    return node


def test_center_on_the_teach_page_cycles_off_teach_hold_teach(teach):
    modes = []
    for _ in range(3):
        teach.joystick("center")
        modes.append(teach._teach_client.requests[-1])
        teach._teach_client.futures[-1].finish(NS(success=True))
    assert modes == [TeachMode.TEACH, TeachMode.HOLD, TeachMode.TEACH]  # TEACH -> HOLD -> TEACH
    assert teach.state.teach_mode == TeachMode.TEACH


def test_teach_mode_is_only_updated_when_the_service_agrees(teach):
    teach.joystick("center")
    teach._teach_client.futures[-1].finish(NS(success=False))
    assert teach.state.teach_mode == TeachMode.OFF
    assert teach.alarm[:3] == ("TEACH", "Switch rejected", "-> TEACH")
    teach.joystick("center")
    teach._teach_client.futures[-1].finish(error=RuntimeError("service died"))
    assert teach.state.teach_mode == TeachMode.OFF and teach.alarm[1] == "Service error"


def test_teach_mode_service_not_ready_raises_an_alarm_and_sends_nothing(teach):
    teach._teach_client.ready = False
    teach.joystick("center")
    assert teach._teach_client.requests == []
    assert teach.alarm[:3] == ("TEACH", "HCM service", "not ready")


def test_leaving_the_teach_page_switches_the_mode_off(teach):
    teach.state.teach_mode = TeachMode.TEACH
    teach.joystick("right")
    assert teach._teach_client.requests == [TeachMode.OFF]
    assert STATUS_PAGES[teach.page].__name__ == "page_network"  # the page right of the teach page
    teach._teach_client.futures[-1].finish(NS(success=True))
    assert teach.state.teach_mode == TeachMode.OFF


def test_leaving_the_teach_page_when_off_sends_nothing_and_center_elsewhere_does_nothing(teach):
    teach.joystick("left")
    assert teach._teach_client.requests == []
    teach.page = HOME_PAGE
    teach.joystick("center")
    assert teach._teach_client.requests == []


# ------------------------------------------------------------- Cheer button


def test_down_selects_cheer_and_switches_the_teach_mode_off_up_selects_teach_again(teach):
    teach.state.teach_mode = TeachMode.TEACH
    teach.joystick("down")
    assert teach.state.teach_button == TeachButton.CHEER
    assert teach._teach_client.requests == [TeachMode.OFF]
    teach._teach_client.futures[-1].finish(NS(success=True))
    assert teach.state.teach_mode == TeachMode.OFF
    teach.joystick("down")  # already selected: nothing happens
    assert teach._teach_client.requests == [TeachMode.OFF]
    teach.joystick("up")
    assert teach.state.teach_button == TeachButton.TEACH
    teach.joystick("up")
    assert teach.state.teach_button == TeachButton.TEACH
    assert teach._teach_client.requests == [TeachMode.OFF]  # no new request


def test_selecting_cheer_with_the_teach_mode_off_sends_no_request(teach):
    teach.joystick("down")
    assert teach.state.teach_button == TeachButton.CHEER and teach._teach_client.requests == []


def test_center_on_cheer_plays_the_cheering_animation_once(teach):
    teach.joystick("down")
    teach.joystick("center")
    assert teach._animation_client.goals == [("cheering", False)]
    assert teach.state.cheering
    teach.joystick("center")  # while it plays
    assert len(teach._animation_client.goals) == 1
    handle, result = _goal_handle()
    teach._animation_client.futures[-1].finish(handle)
    assert teach.state.cheering  # accepted, still playing
    result.finish(NS(result=NS(successful=True)))
    assert not teach.state.cheering and teach.alarm is None
    teach.joystick("center")  # can be played again
    assert len(teach._animation_client.goals) == 2


def test_cheering_problems_raise_an_alarm_and_free_the_button(teach):
    teach.joystick("down")
    teach._animation_client.ready = False
    teach.joystick("center")
    assert teach._animation_client.goals == [] and not teach.state.cheering
    assert teach.alarm[:3] == ("CHEER", "Animation server", "not ready")
    teach._animation_client.ready = True
    cases = {
        "rejected": (lambda f: f.finish(_goal_handle(accepted=False)[0]), "Cheer rejected"),
        "service error": (lambda f: f.finish(error=RuntimeError("down")), "Animation error"),
    }
    for name, (act, line1) in cases.items():
        teach.joystick("center")
        act(teach._animation_client.futures[-1])
        assert not teach.state.cheering and teach.alarm[1] == line1, name
    teach.joystick("center")  # accepted, but the animation fails
    handle, result = _goal_handle()
    teach._animation_client.futures[-1].finish(handle)
    result.finish(NS(result=NS(successful=False)))
    assert not teach.state.cheering and teach.alarm[1] == "Cheering failed"


def test_nothing_can_be_pressed_while_the_game_controller_is_connected(teach):
    teach.state.gc_connected = True
    teach.joystick("center")  # teach button selected
    assert teach._teach_client.requests == []
    teach.joystick("down")  # selecting still works
    assert teach.state.teach_button == TeachButton.CHEER
    teach.joystick("center")
    assert teach._animation_client.goals == [] and not teach.state.cheering
    teach.state.gc_connected = False  # as soon as it disconnects, the buttons work again
    teach.joystick("center")
    assert teach._animation_client.goals == [("cheering", False)]


def test_leaving_the_teach_page_resets_the_selection(teach):
    teach.joystick("down")
    teach.joystick("right")
    assert teach.state.teach_button == TeachButton.TEACH
    assert STATUS_PAGES[teach.page].__name__ == "page_network"
    teach.joystick("down")  # up and down mean nothing on other pages
    assert teach.state.teach_button == TeachButton.TEACH and STATUS_PAGES[teach.page].__name__ == "page_network"
