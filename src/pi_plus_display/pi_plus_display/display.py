# The node: subscribes to what the display needs and writes it into the RobotState (state.py).
# In a timer it renders the 128x64 image (pages.py) and sends it over UART to the board (board.py);
# the board's joystick controls the pages.
# Parameters (config/display.yaml): demo, serial_port, baudrate, frame_rate.
#   demo:=true   window on the computer instead of the board, serial_port is ignored
#   demo:=false  the board on serial_port must be openable
# Parameters are passed with --ros-args -p: ros2 run pi_plus_display display --ros-args -p demo:=true
# (without --ros-args -p, ROS treats demo:=true as a topic remapping and the node never sees the parameter)
# If the node cannot run sensibly (port missing, UART error, demo window does not open), it exits
# with an error message (FatalError). Other nodes still missing is normal, though: the display then shows
# "no data" and waits.

import os
import sys
import time
from typing import Any, NamedTuple

import rclpy
from bitbots_msgs.action import PlayAnimation
from bitbots_msgs.msg import Strategy
from bitbots_msgs.srv import SetTeachingMode
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from PIL import Image
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Float32, Int8

from .board import Key, SerialPort, StatusBoardUart
from .pages import HOME_PAGE, STATUS_PAGES, page_teach, render_alarm, render_status
from .state import LOW_BATTERY_VOLTAGE, RobotState, TeachButton, TeachMode

# Role names from the message constants (Strategy.ROLE_STRIKER = 3 -> "STRIKER")
ROLES = {getattr(Strategy, name): name.removeprefix("ROLE_") for name in dir(Strategy) if name.startswith("ROLE_")}
LOW_BATTERY_DEBOUNCE_S = 5.0  # the voltage has to stay low this long (as battery.debounce_time of the HCM)
CHEER_ANIMATION = "cheering"  # animation name, see bitbots_body_behavior/config/animations.yaml
ALARM_LINE_CHARS = 21  # characters per line in the alarm
ERROR_LEVEL = 2  # DiagnosticStatus.ERROR; STALE = 3 is worse still, WARN = 1 is ignored


# The node cannot run sensibly like this: print a message and exit (see main)
class FatalError(Exception):
    pass


# Open serial port; FatalError if it is missing, not accessible or cannot be opened
def open_serial(port: str, baudrate: int) -> SerialPort:
    hint = "(without the board: ros2 run pi_plus_display display --ros-args -p demo:=true)"
    if not port:
        raise FatalError(f"serial_port is not set {hint}")
    if not os.path.exists(port):
        raise FatalError(f"serial_port {port} does not exist {hint}")
    if not os.access(port, os.R_OK | os.W_OK):
        raise FatalError(f"no read and write permission on {port} (is the user in the dialout group?)")
    try:
        import serial  # pyserial
    except ModuleNotFoundError as e:
        raise FatalError(f"pyserial is missing ({e}); in bitbots_main: pixi add --feature ros 'pyserial>=3.5,<4'") from e
    try:
        ser: SerialPort = serial.Serial(port, baudrate, timeout=0, write_timeout=0.1)
        return ser
    except (OSError, ValueError) as e:  # serial.SerialException is an OSError
        raise FatalError(f"{port} cannot be opened at {baudrate} baud: {e}") from e


class Alarm(NamedTuple):
    title: str
    line1: str
    line2: str
    end: float  # time.monotonic()


class DisplayNode(Node):
    def __init__(self) -> None:
        super().__init__("display")
        demo = self.declare_parameter("demo", False).value
        serial_port = self.declare_parameter("serial_port", "/dev/ttyS4").value
        baudrate = self.declare_parameter("baudrate", 115200).value
        frame_rate = self.declare_parameter("frame_rate", 10.0).value
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, False)])
        if frame_rate <= 0:
            raise FatalError(f"frame_rate must be greater than 0, is {frame_rate}")

        self.state = RobotState()

        self.page = HOME_PAGE
        self._teach_client = self.create_client(SetTeachingMode, "teaching_mode")
        self._animation_client = ActionClient(self, PlayAnimation, "animation")

        self.alarm: Alarm | None = None
        self.fatal_error: str | None = None  # reported by helper threads (demo window), main() prints it
        self._failed: set[str] | None = None  # failed diagnostics; None = no message received yet
        self._battery_low = False
        self._low_since: float | None = None  # when the voltage dropped below the threshold
        self._last_bms_error = 0

        ser: SerialPort
        if demo:
            from .display_demo import LoopbackSerial, check_window, start_window

            try:
                check_window()
            except RuntimeError as e:
                raise FatalError(str(e)) from e
            loopback = LoopbackSerial()  # the window only sees what comes through the protocol
            start_window(self, loopback)
            ser = loopback
        else:
            ser = open_serial(serial_port, baudrate)
        self.uart = StatusBoardUart(ser)

        # Steady clock: the display should keep running even if use_sim_time is set and no /clock arrives
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / frame_rate, self._on_frame, clock=steady)

        self.create_subscription(DiagnosticArray, "diagnostics_agg", self.on_diagnostics, 1)
        self.create_subscription(Strategy, "strategy", self.on_strategy, 1)
        # Published by power_node (livelybot_power) from the BMS frames on can0; there is no percentage
        self.create_subscription(Float32, "battery_voltage", self.on_battery_voltage, 1)
        self.create_subscription(Float32, "battery_current", self.on_battery_current, 1)
        self.create_subscription(Float32, "battery_temperature", self.on_battery_temperature, 1)
        self.create_subscription(Int8, "bms_error", self.on_bms_error, 1)

    def destroy_node(self) -> None:
        self.uart.close()
        super().destroy_node()

    # ------------------------------------------------------------- Board, rendering, joystick

    def _on_frame(self) -> None:
        try:
            keys = self.uart.read_keys()
        except OSError as e:
            raise FatalError(f"Reading from UART failed: {e}") from e
        for key in keys:
            self.joystick(key)
        self.state.update()
        self._alarm_on_low_battery()
        self._alarm_on_bms_error()
        try:
            self.uart.send_image(self.render())
        except OSError as e:
            raise FatalError(f"Sending over UART failed: {e}") from e

    # key: "up", "down", "left", "right" or "center"; any key acknowledges the alarm
    def joystick(self, key: Key) -> None:
        self.alarm = None
        if STATUS_PAGES[self.page] is page_teach:
            self._joystick_teach_page(key)
        elif key in ("left", "right"):
            self._flip_page(key)

    def _flip_page(self, key: Key) -> None:
        self.page = (self.page + (1 if key == "right" else -1)) % len(STATUS_PAGES)

    # Down selects the cheer button and switches the teach mode off first, up selects the teach button again.
    # Pressing needs the game controller to be disconnected; selecting is always possible. Leaving the page ends
    # the teach mode and resets the selection.
    def _joystick_teach_page(self, key: Key) -> None:
        state = self.state
        match key:
            case "left" | "right":
                if state.teach_mode != TeachMode.OFF:
                    self._request_teach_mode(TeachMode.OFF)
                state.teach_button = TeachButton.TEACH
                self._flip_page(key)
            case "down" if state.teach_button == TeachButton.TEACH:
                state.teach_button = TeachButton.CHEER
                if state.teach_mode != TeachMode.OFF:
                    self._request_teach_mode(TeachMode.OFF)
            case "up" if state.teach_button == TeachButton.CHEER:
                state.teach_button = TeachButton.TEACH
            case "center" if not state.gc_connected:
                if state.teach_button == TeachButton.CHEER:
                    self._play_cheering()
                else:
                    self._request_teach_mode(TeachMode.HOLD if state.teach_mode == TeachMode.TEACH else TeachMode.TEACH)

    # Cheering is an animation of the animation server (action "animation"), not a topic or a message
    def _play_cheering(self) -> None:
        if self.state.cheering:
            return
        if not self._animation_client.server_is_ready():
            self.raise_alarm("CHEER", "Animation server", "not ready", seconds=3)
            return
        goal = PlayAnimation.Goal()
        goal.animation = CHEER_ANIMATION
        goal.hcm = False  # a normal animation, not one of the humanoid control module
        self.state.cheering = True
        self._animation_client.send_goal_async(goal).add_done_callback(self._on_cheer_goal)

    def _on_cheer_goal(self, future: Any) -> None:
        try:
            handle = future.result()
        except Exception as e:
            self._cheering_failed("Animation error", str(e))
            return
        if not handle.accepted:
            self._cheering_failed("Cheer rejected", "by the server")
            return
        handle.get_result_async().add_done_callback(self._on_cheer_result)

    def _on_cheer_result(self, future: Any) -> None:
        try:
            successful = future.result().result.successful
        except Exception as e:
            self._cheering_failed("Animation error", str(e))
            return
        if successful:
            self.state.cheering = False
        else:
            self._cheering_failed("Cheering failed", "animation aborted")

    def _cheering_failed(self, line1: str, line2: str) -> None:
        self.state.cheering = False
        self.raise_alarm("CHEER", line1, line2, seconds=4)

    def _request_teach_mode(self, mode: TeachMode) -> None:
        if not self._teach_client.service_is_ready():
            self.raise_alarm("TEACH", "HCM service", "not ready", seconds=3)
            return
        req = SetTeachingMode.Request()
        req.state = int(mode)
        future = self._teach_client.call_async(req)
        future.add_done_callback(lambda f: self._on_teach_response(mode, f))

    def _on_teach_response(self, requested: TeachMode, future: Any) -> None:
        try:
            resp = future.result()
        except Exception as e:
            self.raise_alarm("TEACH", "Service error", str(e), seconds=4)
            return
        if resp is not None and resp.success:
            self.state.teach_mode = requested
        else:
            # E.g. if the robot is not in a state that allows the teaching mode
            self.raise_alarm("TEACH", "Switch rejected", f"-> {requested.name}", seconds=3)

    # Blinks until acknowledged or until the time has run out
    def raise_alarm(self, title: str, line1: str, line2: str, seconds: float = 30) -> None:
        self.alarm = Alarm(title, line1[:ALARM_LINE_CHARS], line2[:ALARM_LINE_CHARS], time.monotonic() + seconds)

    # Alarm when the voltage has been below LOW_BATTERY_VOLTAGE for LOW_BATTERY_DEBOUNCE_S (like the HCM); again only
    # after the voltage has recovered. Unknown voltage (no BMS message) is not an alarm.
    def _alarm_on_low_battery(self) -> None:
        voltage = self.state.battery.voltage_v
        if voltage is None or voltage >= LOW_BATTERY_VOLTAGE:
            self._low_since, self._battery_low = None, False
            return
        now = time.monotonic()
        if self._low_since is None:
            self._low_since = now
        if not self._battery_low and now - self._low_since >= LOW_BATTERY_DEBOUNCE_S:
            self._battery_low = True
            self.raise_alarm("BATTERY", f"{voltage:.1f} V", "please power off", seconds=300)

    # Alarm when the BMS reports an error code (also when the code changes to another one)
    def _alarm_on_bms_error(self) -> None:
        code = self.state.battery.bms_error or 0
        if code and code != self._last_bms_error:
            self.raise_alarm("BATTERY", f"BMS error {code}", "check the battery", seconds=60)
        self._last_bms_error = code

    def render(self) -> Image.Image:
        now = time.monotonic()
        if self.alarm and now > self.alarm.end:
            self.alarm = None
        if self.alarm and int(now * 2) % 2 == 0:  # blinks at 1 Hz
            return render_alarm(self.alarm.title, self.alarm.line1, self.alarm.line2)
        return render_status(self.state, self.page)

    # ------------------------------------------------------------- Messages

    def on_strategy(self, msg: Strategy) -> None:
        self.state.role = ROLES.get(msg.role, "?")

    def on_battery_voltage(self, msg: Float32) -> None:
        self.state.set_battery_voltage(float(msg.data))

    def on_battery_current(self, msg: Float32) -> None:
        self.state.set_battery_current(float(msg.data))

    def on_battery_temperature(self, msg: Float32) -> None:
        self.state.set_battery_temperature(float(msg.data))

    def on_bms_error(self, msg: Int8) -> None:
        self.state.set_bms_error(int(msg.data))

    # Diagnostics from the aggregator (bitbots_diagnostic), topic diagnostics_agg: a DiagnosticArray with one
    # DiagnosticStatus per entry. Each has name (path like "/Robot/Servos/ l_calf_joint"), level
    # (OK=0, WARN=1, ERROR=2, STALE=3) and message (short text). Groups summarise their children.
    def on_diagnostics(self, msg: DiagnosticArray) -> None:
        if not msg.status:
            return
        self.state.set_game_controller(next((st.message for st in msg.status if st.name.endswith("/Game Controller")), ""))
        self._alarm_on_new_failures(msg.status)

    # Alarm as soon as an entry becomes ERROR or STALE. Only leaf entries without children, otherwise
    # all groups above would report the same thing. Whatever is already failed in the first message raises no alarm.
    def _alarm_on_new_failures(self, statuses: list[DiagnosticStatus]) -> None:
        groups = {st.name.rsplit("/", 1)[0] for st in statuses}
        failed = {st.name: st for st in statuses if _level(st) >= ERROR_LEVEL and st.name not in groups}
        if self._failed is not None:
            for name in sorted(failed.keys() - self._failed):
                st = failed[name]
                title = "ERROR" if _level(st) == ERROR_LEVEL else "STALE"
                self.raise_alarm(title, name.rsplit("/", 1)[-1].strip(), st.message)
        self._failed = set(failed)


# In rclpy, DiagnosticStatus.level is a bytes object of length 1
def _level(status: DiagnosticStatus) -> int:
    lv = status.level
    return lv[0] if isinstance(lv, bytes | bytearray) else int(lv)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: DisplayNode | None = None
    error: str | None = None
    try:
        node = DisplayNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Ctrl+C or demo window closed
    except FatalError as e:
        error = str(e)
    finally:
        if node is not None:
            error = error or node.fatal_error
            node.destroy_node()
        rclpy.try_shutdown()
    if error:
        print(f"[display] FATAL: {error}", file=sys.stderr)
        sys.exit(1)
