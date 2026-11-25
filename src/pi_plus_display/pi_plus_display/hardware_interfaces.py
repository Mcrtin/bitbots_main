# Values of the computer the display runs on, from /proc and /sys.
# Nothing blocks: CPU load comes from the difference to the previous call.
# Without /proc (e.g. on a Mac) the values stay None or empty.

import ctypes
import fcntl
import socket
import struct
from dataclasses import dataclass
from pathlib import Path

SYS = Path("/sys")
PROC = Path("/proc")


# Network interface
@dataclass
class Link:
    name: str
    up: bool = False
    ip: str | None = None  # None = no IPv4 address


# Wi-Fi interface: ssid is the connected network (None = not connected), rssi_dbm the signal strength
@dataclass
class Wlan(Link):
    ssid: str | None = None
    rssi_dbm: int | None = None


# Battery from sysfs; None = the battery does not report the value
@dataclass
class Battery:
    voltage_v: float | None = None
    percent: int | None = None
    current_a: float | None = None  # magnitude, direction does not matter
    temp_c: float | None = None

    @property
    def power_w(self) -> float | None:
        return None if self.voltage_v is None or self.current_a is None else self.voltage_v * self.current_a


# Graphics processor; None = unknown
@dataclass
class Gpu:
    percent: int | None = None
    temp_c: float | None = None


def _read_int(path: Path) -> int | None:
    try:
        return int(path.read_text().strip())
    except (OSError, ValueError):
        return None


def ram_percent() -> float | None:
    try:
        values: dict[str, int] = {}
        for line in (PROC / "meminfo").read_text().splitlines():
            key, value = line.split(":", 1)
            values[key] = int(value.split()[0])
        return 100 * (values["MemTotal"] - values["MemAvailable"]) / values["MemTotal"]
    except (OSError, ValueError, IndexError, KeyError, ZeroDivisionError):
        return None


def _read_text(path: Path) -> str:
    try:
        return path.read_text().strip()
    except OSError:
        return ""


# All temperature sensors as (name, degrees Celsius): thermal zones under their type, hwmon chips with chip name and
# label of the measuring point. Many PCs have the CPU only under hwmon (AMD: k10temp), while the thermal zones
# only contain ACPI sensors that barely measure the CPU.
def _temperature_sensors() -> list[tuple[str, float]]:
    sensors: list[tuple[str, float]] = []
    for zone in sorted((SYS / "class/thermal").glob("thermal_zone*")):
        if (milli := _read_int(zone / "temp")) is not None:
            sensors.append((_read_text(zone / "type"), milli / 1000))
    for chip in sorted((SYS / "class/hwmon").glob("hwmon*")):
        for temp_input in sorted(chip.glob("temp*_input")):
            if (milli := _read_int(temp_input)) is not None:
                label = _read_text(temp_input.with_name(temp_input.name.replace("_input", "_label")))
                sensors.append((f"{_read_text(chip / 'name')} {label}", milli / 1000))
    return sensors


# Parts of sensor names (lowercase) that belong to the CPU: Intel (coretemp, x86_pkg_temp), AMD (k10temp,
# zenpower, Tctl/Tdie), ARM boards (cpu-thermal, soc-thermal, ...)
CPU_SENSORS = ("coretemp", "x86_pkg_temp", "k10temp", "zenpower", "tctl", "tdie", "package", "cpu", "soc")


# Hottest CPU temperature in degrees Celsius; None if no sensor looks like a CPU (better to show nothing than
# the sensor of a graphics card or SSD). Nonsensical values (<= 0 or >= 150 degrees) do not count.
def cpu_temperature() -> float | None:
    temps = [t for name, t in _temperature_sensors() if any(k in name.lower() for k in CPU_SENSORS) and 0 < t < 150]
    return max(temps) if temps else None


# Wi-Fi signal of one interface in dBm from /proc/net/wireless
def _wifi_rssi(name: str) -> int | None:
    try:
        for line in (PROC / "net/wireless").read_text().splitlines()[2:]:
            fields = line.split()
            if fields[0] == f"{name}:":
                return int(float(fields[3].rstrip(".")))
    except (OSError, ValueError, IndexError):
        pass
    return None


SIOCGIWESSID = 0x8B1B  # wireless extensions: get the network name


# Name of the Wi-Fi network an interface is connected to; None if not connected or the driver does not say.
# Uses the wireless extensions ioctl, so neither iw nor NetworkManager is needed.
def wifi_ssid(name: str) -> str | None:
    buf = ctypes.create_string_buffer(33)  # IW_ESSID_MAX_SIZE + 1
    # struct iwreq: interface name, then an iw_point (pointer to the buffer, length, flags), padded to 32 bytes
    request = struct.pack("16sPHH4x", name.encode()[:15], ctypes.addressof(buf), 32, 0)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            response = fcntl.ioctl(sock.fileno(), SIOCGIWESSID, request)
    except OSError:
        return None
    length = struct.unpack("16sPHH4x", response)[2]
    return buf.raw[:length].decode(errors="replace") or None


# First battery under /sys/class/power_supply; without a battery all values are None
def battery() -> Battery:
    for supply in sorted((SYS / "class/power_supply").glob("*")):
        try:
            if (supply / "type").read_text().strip() != "Battery":
                continue
        except OSError:
            continue
        volt, amp, temp = (_read_int(supply / n) for n in ("voltage_now", "current_now", "temp"))
        return Battery(
            voltage_v=None if volt is None else volt / 1e6,  # sysfs: microvolts
            percent=_read_int(supply / "capacity"),
            current_a=None if amp is None else abs(amp) / 1e6,  # microamperes
            temp_c=None if temp is None else temp / 10,  # tenths of a degree
        )
    return Battery()


# IPv4 address per interface, if any
def ipv4_addresses() -> dict[str, str]:
    result: dict[str, str] = {}
    try:
        names = [name for _, name in socket.if_nameindex()]
    except OSError:
        return result
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for name in names:
            try:
                response = fcntl.ioctl(sock.fileno(), 0x8915, struct.pack("256s", name.encode()[:15]))
                result[name] = socket.inet_ntoa(response[20:24])
            except OSError:
                continue  # no IPv4 address or interface disappeared
    return result


# Hottest temperature of the sensors named like a GPU: AMD (amdgpu: edge, junction, mem), Jetson (gpu-thermal).
# If there is an "edge" sensor, only the edge counts (it is the one tools like radeontop show).
def gpu_temperature() -> float | None:
    temps = [(name.lower(), t) for name, t in _temperature_sensors() if "gpu" in name.lower() and 0 < t < 150]
    edge = [t for name, t in temps if "edge" in name]
    return max(edge or [t for _, t in temps], default=None)


# Load of an AMD GPU in percent (amdgpu driver), None without one
def _amd_gpu_percent() -> int | None:
    for chip in sorted((SYS / "class/hwmon").glob("hwmon*")):
        if _read_text(chip / "name") == "amdgpu" and (percent := _read_int(chip / "device/gpu_busy_percent")) is not None:
            return percent
    return None


# Names of Jetson GPUs in sysfs (Orin, Xavier, TX2)
JETSON_GPUS = ("gpu", "ga10b", "gv11b", "gp10b")


# Load of a Jetson GPU in percent: the load file of the GPU device holds tenths of a percent (0..1000)
def _jetson_gpu_percent() -> int | None:
    candidates = [*SYS.glob("devices/platform/*/load"), *SYS.glob("devices/platform/*/*/load"), SYS / "devices/gpu.0/load"]
    for load in candidates:
        if any(k in load.parent.name for k in JETSON_GPUS) and (value := _read_int(load)) is not None:
            return round(value / 10)
    return None


def gpu() -> Gpu:
    percent = _amd_gpu_percent()
    if percent is None:
        percent = _jetson_gpu_percent()
    return Gpu(None if percent is None else max(0, min(100, percent)), gpu_temperature())


def _first(links: list[Link]) -> Link | None:
    return min(links, key=lambda link: (not link.up, link.name), default=None)


# The wired and the Wi-Fi interface (the connected one if there are several, otherwise the first); None if there is none
def network() -> tuple[Link | None, Wlan | None]:
    try:
        names = sorted(p.name for p in (SYS / "class/net").iterdir())
    except OSError:
        return None, None
    ips = ipv4_addresses()
    lans: list[Link] = []
    wlans: list[Link] = []
    for name in names:
        base = SYS / "class/net" / name
        # "unknown" is reported by interfaces without link detection that are running anyway
        up = _read_text(base / "operstate") in ("up", "unknown")
        if (base / "wireless").is_dir() or name.startswith("wl"):
            wlans.append(Wlan(name, up, ips.get(name), wifi_ssid(name) if up else None, _wifi_rssi(name) if up else None))
        elif name.startswith(("en", "eth")):
            lans.append(Link(name, up, ips.get(name)))
    wlan = _first(wlans)
    assert wlan is None or isinstance(wlan, Wlan)
    return _first(lans), wlan


class CpuMeter:
    def __init__(self) -> None:
        self._last: list[int] | None = None  # last counters from /proc/stat

    # CPU load since the previous call in percent; None on the first call
    def percent(self) -> float | None:
        try:
            fields = (PROC / "stat").read_text().splitlines()[0].split()
            now = [int(v) for v in fields[1:9]]  # user nice system idle iowait irq softirq steal
        except (OSError, ValueError, IndexError):
            return None
        prev, self._last = self._last, now
        if prev is None or len(prev) != len(now):
            return None
        delta = [b - a for a, b in zip(prev, now, strict=True)]
        total = sum(delta)
        idle = delta[3] + delta[4]
        return 100 * (total - idle) / total if total > 0 else None
