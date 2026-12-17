"""TI CC2650 SensorTag (CC2650STK) movement sensor over BLE, through BlueZ D-Bus.

No extra Python packages: it talks to bluetoothd with python3-dbus + GLib, which
Ubuntu already ships. The SensorTag needs no pairing. It advertises for about
3 minutes after a press of its power button (green LED blinks), then sleeps.

Movement service (MPU-9250), stock TI firmware:
  F000AA81 data    18 bytes: gyro x,y,z, acc x,y,z, mag x,y,z, int16 little-endian
  F000AA82 config  16 bits: bit0-2 gyro z,y,x; bit3-5 acc z,y,x; bit6 mag;
                   bit7 wake-on-motion; bit8-9 acc range (2/4/8/16 G)
  F000AA83 period  units of 10 ms, 100 ms minimum on stock firmware
Gyro range is fixed at +-250 deg/s: faster spins saturate.
"""

import math
import struct
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

MOVEMENT_DATA_UUID = "f000aa81-0451-4000-b000-000000000000"
MOVEMENT_CONFIG_UUID = "f000aa82-0451-4000-b000-000000000000"
MOVEMENT_PERIOD_UUID = "f000aa83-0451-4000-b000-000000000000"

ACC_RANGES_G = (2, 4, 8, 16)
GYRO_FULL_SCALE_DPS = 250.0
G = 9.80665


@dataclass
class MovementSample:
    gyro: Tuple[float, float, float]  # rad/s, sensor frame
    accel: Tuple[float, float, float]  # m/s^2 (specific force: +1 g up when still)
    mag: Tuple[float, float, float]  # uT
    gyro_saturated: bool


def movement_config(acc_range_g: int = 8, wake_on_motion: bool = False) -> bytes:
    """Config bytes enabling gyro, accelerometer and magnetometer."""
    if acc_range_g not in ACC_RANGES_G:
        raise ValueError(f"acc_range_g must be one of {ACC_RANGES_G}")
    value = 0x7F | (0x80 if wake_on_motion else 0) | (ACC_RANGES_G.index(acc_range_g) << 8)
    return struct.pack("<H", value)


def movement_period(period_ms: int) -> bytes:
    return bytes([max(10, min(255, int(round(period_ms / 10.0))))])


def decode_movement(data: bytes, acc_range_g: int = 8) -> MovementSample:
    if len(data) < 18:
        raise ValueError(f"movement packet is {len(data)} bytes, expected 18")
    raw = struct.unpack("<9h", bytes(data[:18]))
    gyro_scale = math.radians(500.0 / 65536.0)
    acc_scale = G * acc_range_g / 32768.0
    mag_scale = 4912.0 / 32760.0
    saturated = any(abs(v) >= 32767 for v in raw[0:3])
    return MovementSample(
        gyro=tuple(v * gyro_scale for v in raw[0:3]),
        accel=tuple(v * acc_scale for v in raw[3:6]),
        mag=tuple(v * mag_scale for v in raw[6:9]),
        gyro_saturated=saturated,
    )


class SensorTagClient:
    """Finds, connects and streams one SensorTag; reconnects when it drops.

    on_sample(MovementSample, monotonic_time) and on_status(str) are called from
    background threads.
    """

    def __init__(
        self,
        on_sample: Callable[[MovementSample, float], None],
        on_status: Callable[[str], None],
        address: str = "",
        name_hint: str = "SensorTag",
        adapter: str = "hci0",
        period_ms: int = 100,
        acc_range_g: int = 8,
    ) -> None:
        self.on_sample = on_sample
        self.on_status = on_status
        self.address = address.upper()
        self.name_hint = name_hint.lower()
        self.adapter_path = f"/org/bluez/{adapter}"
        self.period_ms = period_ms
        self.acc_range_g = acc_range_g
        self._stop = threading.Event()
        self._loop = None
        self._bus = None
        self._device_path: Optional[str] = None
        self._data_path: Optional[str] = None
        self._connected = threading.Event()
        self.last_sample_time: Optional[float] = None

    # -- lifecycle ------------------------------------------------------------
    def start(self) -> None:
        import dbus
        import dbus.mainloop.glib
        from gi.repository import GLib

        dbus.mainloop.glib.threads_init()
        dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
        self._bus = dbus.SystemBus()
        self._bus.add_signal_receiver(
            self._on_properties_changed,
            dbus_interface="org.freedesktop.DBus.Properties",
            signal_name="PropertiesChanged",
            path_keyword="path",
        )
        self._loop = GLib.MainLoop()
        threading.Thread(target=self._loop.run, daemon=True, name="glib").start()
        threading.Thread(target=self._worker, daemon=True, name="sensortag").start()

    def stop(self) -> None:
        self._stop.set()
        try:
            if self._data_path:
                self._iface(self._data_path, "org.bluez.GattCharacteristic1").StopNotify()
        except Exception:
            pass
        try:
            if self._device_path:
                self._iface(self._device_path, "org.bluez.Device1").Disconnect()
        except Exception:
            pass
        if self._loop is not None:
            self._loop.quit()

    # -- D-Bus helpers --------------------------------------------------------
    def _iface(self, path: str, interface: str):
        import dbus

        return dbus.Interface(self._bus.get_object("org.bluez", path), interface)

    def _objects(self) -> dict:
        return self._iface("/", "org.freedesktop.DBus.ObjectManager").GetManagedObjects()

    def _find_device(self) -> Optional[str]:
        for path, interfaces in self._objects().items():
            device = interfaces.get("org.bluez.Device1")
            if device is None or not str(path).startswith(self.adapter_path + "/"):
                continue
            address = str(device.get("Address", "")).upper()
            name = str(device.get("Name", device.get("Alias", ""))).lower()
            if self.address:
                if address == self.address:
                    return str(path)
            elif self.name_hint and self.name_hint in name:
                return str(path)
        return None

    def _find_characteristics(self) -> dict:
        found = {}
        for path, interfaces in self._objects().items():
            char = interfaces.get("org.bluez.GattCharacteristic1")
            if char is not None and str(path).startswith(self._device_path + "/"):
                found[str(char.get("UUID", "")).lower()] = str(path)
        return found

    # -- worker ---------------------------------------------------------------
    def _worker(self) -> None:
        while not self._stop.is_set():
            try:
                self._session()
            except Exception as error:  # dbus errors carry useful text
                self.on_status(f"error: {error}")
            self._connected.clear()
            if not self._stop.wait(2.0):
                continue

    def _discover(self) -> Optional[str]:
        import dbus

        adapter = self._iface(self.adapter_path, "org.bluez.Adapter1")
        props = self._iface(self.adapter_path, "org.freedesktop.DBus.Properties")
        if not bool(props.Get("org.bluez.Adapter1", "Powered")):
            props.Set("org.bluez.Adapter1", "Powered", dbus.Boolean(True))
        try:
            adapter.SetDiscoveryFilter({"Transport": dbus.String("le")})
        except Exception:
            pass
        started = False
        try:
            adapter.StartDiscovery()
            started = True
        except Exception as error:  # InProgress: someone else is scanning, fine
            if "InProgress" not in str(error):
                raise
        try:
            what = self.address or f"a device named *{self.name_hint}*"
            self.on_status(f"scanning for {what} - press the SensorTag power button (green LED blinks)")
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline and not self._stop.is_set():
                path = self._find_device()
                if path:
                    return path
                time.sleep(0.5)
            return None
        finally:
            if started:
                try:
                    adapter.StopDiscovery()
                except Exception:
                    pass

    def _session(self) -> None:
        path = self._find_device() or self._discover()
        if path is None:
            return
        self._device_path = path
        device = self._iface(path, "org.bluez.Device1")
        props = self._iface(path, "org.freedesktop.DBus.Properties")
        address = str(props.Get("org.bluez.Device1", "Address"))
        self.on_status(f"connecting to {address}")
        if not bool(props.Get("org.bluez.Device1", "Connected")):
            device.Connect(timeout=20)
        deadline = time.monotonic() + 15.0
        while not bool(props.Get("org.bluez.Device1", "ServicesResolved")):
            if time.monotonic() > deadline:
                raise RuntimeError("services not resolved after 15 s")
            time.sleep(0.2)
        chars = self._find_characteristics()
        missing = [u for u in (MOVEMENT_DATA_UUID, MOVEMENT_CONFIG_UUID, MOVEMENT_PERIOD_UUID) if u not in chars]
        if missing:
            raise RuntimeError(f"not a CC2650 SensorTag movement service (missing {missing})")
        gatt = lambda uuid: self._iface(chars[uuid], "org.bluez.GattCharacteristic1")  # noqa: E731
        gatt(MOVEMENT_PERIOD_UUID).WriteValue(list(movement_period(self.period_ms)), {})
        gatt(MOVEMENT_CONFIG_UUID).WriteValue(list(movement_config(self.acc_range_g)), {})
        self._data_path = chars[MOVEMENT_DATA_UUID]
        gatt(MOVEMENT_DATA_UUID).StartNotify()
        self._connected.set()
        self.on_status(f"streaming from {address} every {self.period_ms} ms")
        while not self._stop.is_set() and bool(props.Get("org.bluez.Device1", "Connected")):
            time.sleep(0.5)
        if not self._stop.is_set():
            self.on_status("SensorTag disconnected - reconnecting")

    def _on_properties_changed(self, interface, changed, _invalidated, path=None) -> None:
        if interface != "org.bluez.GattCharacteristic1" or path != self._data_path:
            return
        value = changed.get("Value")
        if value is None:
            return
        try:
            sample = decode_movement(bytes(value), self.acc_range_g)
        except ValueError as error:
            self.on_status(f"bad packet: {error}")
            return
        now = time.monotonic()
        self.last_sample_time = now
        self.on_sample(sample, now)
