# The individual screen pages. Each page is a function (draw, state) -> None and draws
# onto a 128x64 image in mode "1". Which pages appear in which order is defined in STATUS_PAGES.
# Controlled with a 5-way joystick: left/right flips pages; any key acknowledges an alarm.

import math
from collections.abc import Callable

from PIL import Image, ImageDraw

from .state import (
    BATTERY_SAMPLE_S,
    LOW_BATTERY_VOLTAGE,
    RobotState,
    TeachButton,
    TeachMode,
)
from .widgets import (
    BIG,
    NORMAL,
    SMALL,
    WIFI_ICON_W,
    H,
    W,
    Draw,
    Font,
    bar,
    check_icon,
    cross_icon,
    header,
    page_dots,
    text_center,
    text_right,
    wifi_icon,
)

Page = Callable[[Draw, RobotState], None]


# Battery voltage, or "--.-V" if no message has arrived yet
def volt(v: float | None) -> str:
    return "--.-V" if v is None else f"{v:.1f}V"


# Number, or "--" if the value is still unknown; fmt e.g. "{:.1f}"
def _num(v: float | None, fmt: str = "{:.0f}") -> str:
    return "--" if v is None else fmt.format(v)


def _pct(v: float | None) -> str:
    return f"{_num(v)}%"


# Text shortened so that it fits into max_width pixels
def _fit(font: Font, text: str, max_width: int) -> str:
    while len(text) > 1 and font.width(text) > max_width:
        text = text[:-1]
    return text


# Dashed horizontal line
def _dashed(draw: Draw, x0: int, x1: int, y: int, fill: int = 1, step: int = 3) -> None:
    for x in range(x0, x1 + 1, step):
        draw.point((x, y), fill=fill)


# Number of Wi-Fi arcs (0..3) for a signal strength in dBm
def wifi_level(rssi_dbm: int | None) -> int:
    if rssi_dbm is None:
        return 0
    return (
        3 if rssi_dbm >= -60 else 2 if rssi_dbm >= -70 else 1 if rssi_dbm >= -80 else 0
    )


# ---------------------------------------------------------------- Pages


# One button of the teach page: outlined, filled if selected; if locked a dashed outline (and a ">" if selected)
def _button(draw: Draw, y: int, selected: bool, locked: bool, title: str) -> None:
    box = (0, y, W - 1, y + 21)
    fill = 1
    if locked:
        for x in range(0, W, 3):
            draw.point((x, y), fill=1)
            draw.point((x, y + 21), fill=1)
        for yy in range(y, y + 22, 3):
            draw.point((0, yy), fill=1)
            draw.point((W - 1, yy), fill=1)
        title = f"> {title}" if selected else title
    elif selected:
        draw.rectangle(box, fill=1)
        fill = 0
    else:
        draw.rectangle(box, outline=1)
    BIG.draw(draw, (4, y + 3), title, fill)


# Teaching mode and cheering as two buttons (up/down selects, center presses); page left of STATUS.
# While the game controller is connected neither button can be pressed, which the buttons show.
def page_teach(draw: Draw, s: RobotState) -> None:
    header(draw, "ACTION", s)
    locked = s.gc_connected
    _button(
        draw,
        12,
        s.teach_button == TeachButton.TEACH,
        locked,
        f"TEACH: {s.teach_mode.name}",
    )
    _button(
        draw,
        36,
        s.teach_button == TeachButton.CHEER,
        locked,
        "CHEERING..." if s.cheering else "CHEER",
    )


# Role, game controller connection and the IP address, all big; the home page in the middle
def page_behavior(draw: Draw, s: RobotState) -> None:
    header(draw, "STATUS", s)
    BIG.draw(draw, (0, 12), s.role)
    (check_icon if s.gc_connected else cross_icon)(
        draw, W - 14, 13, 12
    )  # right of the longest role (DEFENDER)
    # Long addresses (more than 12 characters) do not fit in the big font
    if BIG.width(s.ip) <= W:
        BIG.draw(draw, (0, 40), s.ip)
    else:
        NORMAL.draw(draw, (0, 44), s.ip)


# Network: the wired connection and the Wi-Fi with its network name and signal strength
def page_network(draw: Draw, s: RobotState) -> None:
    header(draw, "NET", s)
    lan = s.lan
    NORMAL.draw(draw, (0, 15), "LAN")
    NORMAL.draw(
        draw,
        (30, 15),
        "-" if lan is None else (lan.ip or "no IP") if lan.up else "no cable",
    )

    wlan = s.wlan
    connected = wlan is not None and wlan.up and wlan.ssid is not None
    wifi_icon(draw, 0, 31, wifi_level(wlan.rssi_dbm if wlan and connected else None))
    x = WIFI_ICON_W + 5
    if wlan is None:
        NORMAL.draw(draw, (x, 32), "no Wi-Fi")
    elif not connected:
        NORMAL.draw(draw, (x, 32), "not connected")
    else:
        NORMAL.draw(draw, (x, 32), _fit(NORMAL, wlan.ssid or "", W - x))
        NORMAL.draw(draw, (x, 44), wlan.ip or "no IP")


# Computer load: CPU, RAM and GPU
def page_system(draw: Draw, s: RobotState) -> None:
    header(draw, "SYSTEM", s)
    rows = [
        ("CPU", s.cpu_percent, s.cpu_temp_c),
        ("RAM", s.ram_percent, None),
        ("GPU", s.gpu_percent, s.gpu_temp_c),
    ]
    for i, (label, percent, temp) in enumerate(rows):
        y = 14 + i * 15
        NORMAL.draw(draw, (0, y), label)
        bar(draw, 20, y, 62, 9, percent)
        text_right(draw, W - 1 - NORMAL.width("--C") - 4, y, _pct(percent))
        if temp != None:
            text_right(draw, W - 1, y, _num(temp) + "C")


# "42M" or "1H35M", ">9H" for very long times (an estimate; the font has no usable "~")
def _duration(seconds: float) -> str:
    minutes = round(seconds / 60)
    if minutes >= 600:
        return ">9H"
    return f"{minutes}M" if minutes < 60 else f"{minutes // 60}H{minutes % 60:02d}M"


# Battery: voltage of the last hour as a graph (scaled to the data, the low-battery threshold is the dashed line),
# below it the estimated time left, voltage, current, power and temperature
def page_battery(draw: Draw, s: RobotState) -> None:
    header(draw, "BATTERY", s)
    x0, x1, top, bottom = 18, W - 1, 12, 38
    height = bottom - top
    hist = s.voltage_history
    low = math.floor(min([*hist, LOW_BATTERY_VOLTAGE]) - 0.5)
    high = max(math.ceil(max(hist, default=LOW_BATTERY_VOLTAGE) + 0.5), low + 2)

    def to_y(volts: float) -> int:
        return bottom - round(
            (min(max(volts, low), high) - low) / (high - low) * height
        )

    SMALL.draw(draw, (0, top), str(high))
    SMALL.draw(draw, (0, bottom - 4), str(low))
    draw.line((x0 - 2, top, x0 - 2, bottom), fill=1)
    draw.line((x0 - 2, bottom, x1, bottom), fill=1)
    _dashed(draw, x0, x1, to_y(LOW_BATTERY_VOLTAGE))
    step = (x1 - x0) / (60 * 60 / BATTERY_SAMPLE_S - 1)
    pts = [
        (x1 - round((len(hist) - 1 - i) * step), to_y(v)) for i, v in enumerate(hist)
    ]
    if len(pts) > 1:
        draw.line(pts, fill=1)
    elif pts:
        draw.point(pts[0], fill=1)
    else:
        text_center(
            draw, 14, "NO DATA", SMALL, x0=x0
        )  # above the dashed line, which is at 18 V
    SMALL.draw(draw, (x0, 41), "-1H")
    text_right(draw, x1, 41, "NOW", SMALL)
    b = s.battery
    left = s.battery_time_left_s
    if b.bms_error:
        text_center(draw, 41, f"BMS ERROR {b.bms_error}", SMALL)
    else:
        text_center(
            draw, 41, "-- LEFT" if left is None else f"{_duration(left)} LEFT", SMALL
        )
    NORMAL.draw(
        draw,
        (0, 50),
        f"{volt(b.voltage_v)} {_num(b.current_a, '{:.1f}')}A {_num(b.power_w)}W {_num(b.temp_c)}C",
    )


# Left to right: two pages left of STATUS, then STATUS in the middle, two pages right of it
STATUS_PAGES: list[Page] = [
    page_teach,
    page_network,
    page_behavior,
    page_system,
    page_battery,
]
HOME_PAGE = STATUS_PAGES.index(page_behavior)


# Renders status page index including the page dots
def render_status(state: RobotState, index: int) -> Image.Image:
    img = Image.new("1", (W, H), 0)
    d = ImageDraw.Draw(img)
    STATUS_PAGES[index](d, state)
    page_dots(d, index, len(STATUS_PAGES))
    return img


# Alarm: whole screen inverted so it stands out from a distance.
# In operation, let it blink alternating with the normal view every second.
def render_alarm(title: str, line1: str, line2: str) -> Image.Image:
    img = Image.new("1", (W, H), 1)
    d = ImageDraw.Draw(img)
    d.rectangle((2, 2, W - 3, H - 3), outline=0)
    text_center(d, 6, title, BIG, fill=0)
    text_center(d, 25, line1, NORMAL, fill=0)
    text_center(d, 35, line2, NORMAL, fill=0)
    return img
