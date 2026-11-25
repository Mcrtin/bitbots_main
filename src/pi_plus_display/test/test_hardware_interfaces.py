# Tests for hardware_interfaces on a mocked /sys and /proc

from unittest.mock import patch

import pytest

from pi_plus_display import hardware_interfaces as hw


def _write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


# CPU counters, memory, two thermal zones, Wi-Fi and several interfaces
def _fake_root(root, user=100, idle=800):
    sys_, proc = root / "sys", root / "proc"
    _write(proc / "stat", f"cpu  {user} 0 50 {idle} 50 0 0 0\n")
    _write(proc / "meminfo", "MemTotal: 4194304 kB\nMemAvailable: 1048576 kB\n")
    _write(proc / "net/wireless", "Inter-| sta\n face | tus\nwlan0: 0000   58.  -58.  -256  0 0 0 0 0 0\n")
    _write(sys_ / "class/thermal/thermal_zone0/temp", "71000")
    _write(sys_ / "class/thermal/thermal_zone0/type", "cpu-thermal")
    _write(sys_ / "class/thermal/thermal_zone1/temp", "90000")  # hotter, but not a CPU sensor
    _write(sys_ / "class/thermal/thermal_zone1/type", "acpitz")
    for name, state in (("wlan0", "up"), ("eth0", "down"), ("can0", "unknown"), ("lo", "unknown"), ("docker0", "up")):
        _write(sys_ / "class/net" / name / "operstate", state)
    (sys_ / "class/net/wlan0/wireless").mkdir(exist_ok=True)
    return sys_, proc


@pytest.fixture
def fake(tmp_path):
    sys_, proc = _fake_root(tmp_path)
    with (
        patch.object(hw, "SYS", sys_),
        patch.object(hw, "PROC", proc),
        patch.object(hw, "ipv4_addresses", lambda: {"wlan0": "172.20.1.13"}),
    ):
        yield tmp_path


def test_ram_percent(fake):
    assert hw.ram_percent() == 75.0


def test_cpu_temperature_uses_cpu_sensors_only(fake):
    assert hw.cpu_temperature() == 71.0  # not the 90 degrees of the acpitz sensor


def _hwmon(root, number, name, **temps):
    chip = root / "sys/class/hwmon" / f"hwmon{number}"
    _write(chip / "name", name)
    for i, (label, milli) in enumerate(temps.items(), start=1):
        _write(chip / f"temp{i}_input", str(milli))
        _write(chip / f"temp{i}_label", label.replace("_", " "))


def test_cpu_temperature_on_an_amd_pc_reads_hwmon_not_the_acpi_zone(tmp_path):
    # as on a PC where the thermal zones show only 17 degrees but k10temp shows 49
    _write(tmp_path / "sys/class/thermal/thermal_zone0/temp", "17000")
    _write(tmp_path / "sys/class/thermal/thermal_zone0/type", "acpitz")
    _hwmon(tmp_path, 0, "nvme", Composite=61850)  # SSD, hotter than the CPU, does not count
    _hwmon(tmp_path, 1, "k10temp", Tctl=49125)
    _hwmon(tmp_path, 2, "amdgpu", edge=55000)
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.cpu_temperature() == 49.125


def test_cpu_temperature_on_an_intel_pc_takes_the_hottest_core(tmp_path):
    _hwmon(tmp_path, 0, "coretemp", Package_id_0=52000, Core_0=48000, Core_1=55000)
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.cpu_temperature() == 55.0


def test_cpu_temperature_unknown_sensors_or_garbage_give_none(tmp_path):
    _write(tmp_path / "sys/class/thermal/thermal_zone0/temp", "17000")
    _write(tmp_path / "sys/class/thermal/thermal_zone0/type", "acpitz")
    _hwmon(tmp_path, 0, "nvme", Composite=40000)
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.cpu_temperature() is None  # nothing looks like a CPU
    _hwmon(tmp_path, 1, "coretemp", Core_0=0, Core_1=-274000, Core_2=999000)
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.cpu_temperature() is None  # only nonsensical values


def test_wifi_rssi_per_interface(fake):
    assert hw._wifi_rssi("wlan0") == -58
    assert hw._wifi_rssi("wlan1") is None


def test_missing_proc_gives_none(tmp_path):
    with patch.object(hw, "SYS", tmp_path / "sys"), patch.object(hw, "PROC", tmp_path / "proc"):
        assert hw.ram_percent() is None
        assert hw.cpu_temperature() is None
        assert hw._wifi_rssi("wlan0") is None
        assert hw.CpuMeter().percent() is None
        assert hw.network() == (None, None)
        assert hw.gpu() == hw.Gpu()


def test_meminfo_without_available(tmp_path):
    _write(tmp_path / "proc/meminfo", "MemTotal: 1000 kB\n")
    with patch.object(hw, "PROC", tmp_path / "proc"):
        assert hw.ram_percent() is None


def test_cpu_percent_needs_two_polls(fake):
    meter = hw.CpuMeter()
    assert meter.percent() is None
    _fake_root(fake, user=130, idle=870)  # 30 of 100 ticks busy
    assert meter.percent() == 30.0


# ------------------------------------------------------------- Network


def test_network_finds_lan_and_wlan_and_ignores_the_rest(fake):
    with (
        patch.object(hw, "ipv4_addresses", lambda: {"wlan0": "172.20.1.13", "docker0": "172.17.0.1"}),
        patch.object(hw, "wifi_ssid", lambda name: "RoboCup"),
    ):
        lan, wlan = hw.network()
    assert lan == hw.Link("eth0", False, None)  # cable not plugged in
    assert wlan == hw.Wlan("wlan0", True, "172.20.1.13", "RoboCup", -58)


def test_network_prefers_the_connected_interface(fake):
    base = fake / "sys/class/net"
    for name, state in (("enp3s0", "up"), ("wlp2s0", "down")):
        _write(base / name / "operstate", state)
    (base / "wlp2s0/wireless").mkdir()
    with patch.object(hw, "ipv4_addresses", lambda: {"enp3s0": "10.0.0.5", "wlan0": "172.20.1.13"}), patch.object(hw, "wifi_ssid", lambda n: "X"):
        lan, wlan = hw.network()
    assert lan == hw.Link("enp3s0", True, "10.0.0.5")  # connected one instead of eth0
    assert wlan is not None and wlan.name == "wlan0"  # wlp2s0 is down


def test_network_disconnected_wlan_has_no_ssid_or_signal(fake):
    _write(fake / "sys/class/net/wlan0/operstate", "down")
    with patch.object(hw, "ipv4_addresses", lambda: {}), patch.object(hw, "wifi_ssid", lambda n: pytest.fail("not asked when down")):
        _, wlan = hw.network()
    assert wlan == hw.Wlan("wlan0", False, None, None, None)


def test_network_without_interfaces(tmp_path):
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.network() == (None, None)


def test_wifi_ssid_reads_the_name_through_the_wireless_ioctl():
    def fake_ioctl(fd, request, arg):
        assert request == hw.SIOCGIWESSID
        name, pointer, length, flags = hw.struct.unpack("16sPHH4x", arg)
        assert name.rstrip(b"\0") == b"wlan0" and length == 32
        hw.ctypes.memmove(pointer, b"My Network", 10)  # what the driver does
        return hw.struct.pack("16sPHH4x", name, pointer, 10, flags)

    with patch.object(hw.fcntl, "ioctl", fake_ioctl):
        assert hw.wifi_ssid("wlan0") == "My Network"


def test_wifi_ssid_none_when_not_connected_or_not_supported():
    def empty(fd, request, arg):
        name, pointer, _, flags = hw.struct.unpack("16sPHH4x", arg)
        return hw.struct.pack("16sPHH4x", name, pointer, 0, flags)

    def refuse(fd, request, arg):
        raise OSError("Operation not supported")

    with patch.object(hw.fcntl, "ioctl", empty):
        assert hw.wifi_ssid("wlan0") is None
    with patch.object(hw.fcntl, "ioctl", refuse):
        assert hw.wifi_ssid("wlan0") is None


# ------------------------------------------------------------- GPU


def test_amd_gpu_load_and_temperature(tmp_path):
    _hwmon(tmp_path, 0, "k10temp", Tctl=49125)
    _hwmon(tmp_path, 1, "amdgpu", edge=55000, junction=60000, mem=58000)
    _write(tmp_path / "sys/class/hwmon/hwmon1/device/gpu_busy_percent", "37")
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.gpu() == hw.Gpu(37, 55.0)  # the edge temperature, not the CPU and not the hotter junction


def test_amd_gpu_without_busy_file_still_gives_the_temperature(tmp_path):
    _hwmon(tmp_path, 0, "amdgpu", edge=41000)
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.gpu() == hw.Gpu(None, 41.0)


def test_jetson_orin_gpu_load_is_in_tenths_of_a_percent(tmp_path):
    sys_ = tmp_path / "sys"
    _write(sys_ / "devices/platform/17000000.ga10b/load", "425")
    _write(sys_ / "devices/platform/17000000.ga10b/devfreq/load", "999")  # only the device itself counts
    _write(sys_ / "devices/platform/3150000.i2c/load", "7")  # not a GPU
    _write(sys_ / "class/thermal/thermal_zone0/type", "cpu-thermal")
    _write(sys_ / "class/thermal/thermal_zone0/temp", "48000")
    _write(sys_ / "class/thermal/thermal_zone1/type", "gpu-thermal")
    _write(sys_ / "class/thermal/thermal_zone1/temp", "43500")
    with patch.object(hw, "SYS", sys_):
        assert hw.gpu() == hw.Gpu(42, 43.5)
        assert hw.cpu_temperature() == 48.0  # the GPU zone does not count as CPU


def test_gpu_load_is_clamped_and_other_hardware_is_ignored(tmp_path):
    _write(tmp_path / "sys/devices/gpu.0/load", "1500")
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.gpu().percent == 100
    _hwmon(tmp_path, 0, "nvme", Composite=61000)
    with patch.object(hw, "SYS", tmp_path / "empty"):
        assert hw.gpu() == hw.Gpu()


def test_ipv4_addresses_parses_ioctl():
    response = bytearray(24)
    response[20:24] = bytes([192, 168, 1, 10])
    with (
        patch.object(hw.socket, "if_nameindex", return_value=[(2, "eth0")]),
        patch.object(hw.fcntl, "ioctl", return_value=bytes(response)),
    ):
        assert hw.ipv4_addresses() == {"eth0": "192.168.1.10"}


def test_battery_from_power_supply(tmp_path):
    ps = tmp_path / "sys/class/power_supply"
    _write(ps / "AC/type", "Mains")
    for name, value in (("type", "Battery"), ("voltage_now", "23400000"), ("current_now", "-3200000"), ("temp", "315"), ("capacity", "72")):
        _write(ps / "BAT0" / name, value)
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.battery() == hw.Battery(23.4, 72, 3.2, 31.5)
        assert hw.battery().power_w == 23.4 * 3.2


def test_battery_missing(tmp_path):
    with patch.object(hw, "SYS", tmp_path / "sys"):
        assert hw.battery() == hw.Battery()
        assert hw.battery().power_w is None
