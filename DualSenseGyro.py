r"""Wired DualSense motion and gamepad controls for vJoy on Windows.

Run with Python 3.10 or later from a normal Windows terminal.
    py -3 .\DualSenseGyro.py --monitor
    py -3 .\DualSenseGyro.py --test-output
    py -3 .\DualSenseGyro.py
    py -3 .\DualSenseGyro.py --unified --device 1

Monitor mode reads the USB controller and prints motion without opening vJoy.
Gyro-only mode uses Rx, Ry and Rz on a free vJoy device. Pick its ID with --device.
Unified mode uses X/Y for the left stick, Rx/Ry for the right stick, and
Z/Rz/Slider for gyro. Enable those seven axes, at least 14 buttons, and
one Continuous POV for the D-pad on the same vJoy device.
Enable Dial/Slider2 for analog triggers. L2 moves it negative and R2
moves it positive. Releasing both or applying equal pressure centers it.
Buttons 1 through 14 are Cross, Circle, Square, Triangle, L1, R1, L2, R2,
Create, Options, L3, R3, PS, and touchpad click.
In joy.cpl, open the Properties of "vJoy Device" to see the output.
Test-output mode exercises the configured outputs using generated values.
The mic-mute button toggles gyro. Hold the controller still during startup
calibration and after each turn-on. Calibration makes the current pose zero.
Hold an angle to hold an axis value. Ctrl+C centers the axes and exits.

See the USB report layout at https://github.com/nondebug/dualsense/blob/main/README.md
See the gyro calibration and timestamp at https://github.com/torvalds/linux/blob/master/drivers/hid/hid-playstation.c
Get signed vJoy at https://github.com/BrunnerInnovation/vJoy/releases/tag/v2.2.2.0
"""
from __future__ import annotations

import argparse
import ctypes as c
import json
import math
import os
from contextlib import ExitStack, closing
from pathlib import Path
import struct
import sys
import threading
import time
from typing import NamedTuple

Vector = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]
ZERO: Vector = (0.0, 0.0, 0.0)
IDENTITY: Quaternion = (1.0, 0.0, 0.0, 0.0)

ROTATION_AXES = (0x33, 0x34, 0x35)  # Rx, Ry, Rz
STICK_AXES = (0x30, 0x31, 0x33, 0x34)  # X, Y, Rx, Ry
UNIFIED_GYRO_AXES = (0x32, 0x35, 0x36)  # Z, Rz, Slider
TRIGGER_AXIS = 0x37  # Dial/Slider2
AXIS_NAMES = dict(enumerate(("X", "Y", "Z", "Rx", "Ry", "Rz", "Slider", "Dial"), 0x30))
STICK_NEUTRAL = (128, 128, 128, 128)
STICK_DEADZONE = 0.04
HAT_NEUTRAL = 0xFFFFFFFF
PAD_BUTTONS = (
    (8, 0x20),  # Cross
    (8, 0x40),  # Circle
    (8, 0x10),  # Square
    (8, 0x80),  # Triangle
    (9, 0x01),  # L1
    (9, 0x02),  # R1
    (9, 0x04),  # L2
    (9, 0x08),  # R2
    (9, 0x10),  # Create
    (9, 0x20),  # Options
    (9, 0x40),  # L3
    (9, 0x80),  # R3
    (10, 0x01),  # PS
    (10, 0x02),  # Touchpad click
)
BUTTON_MASK = (1 << len(PAD_BUTTONS)) - 1
USB_INPUT_SIZE = 64
USB_INPUT_ID = 0x01
CALIBRATION_ID = 0x05
SONY_USB_DEVICES = ("vid_054c&pid_0ce6", "vid_054c&pid_0df2")
SENSOR_TICKS_PER_SECOND = 3_000_000
RATE_NOISE_FLOOR_DPS = 0.35
APPROXIMATE_GYRO_SCALE = (1.0 / 16.4,) * 3


class Sample(NamedTuple):
    ticks: int
    counts: tuple[int, int, int]
    mute: bool
    sticks: tuple[int, int, int, int] = STICK_NEUTRAL
    buttons: int = 0
    hat: int = HAT_NEUTRAL
    trigger_axis: float = 0.0


def parse_usb_report(report: bytes) -> Sample:
    if len(report) != USB_INPUT_SIZE or report[0] != USB_INPUT_ID:
        raise ValueError("Expected a full wired DualSense USB input report.")
    buttons = sum(
        1 << bit for bit, (offset, mask) in enumerate(PAD_BUTTONS) if report[offset] & mask
    )
    direction = report[8] & 0x0F
    return Sample(
        struct.unpack_from("<I", report, 28)[0],
        struct.unpack_from("<hhh", report, 16),
        bool(report[10] & 0x04),
        tuple(report[1:5]),
        buttons,
        direction * 4500 if direction < 8 else HAT_NEUTRAL,
        (report[6] - report[5]) / 255.0,  # R2 minus L2
    )


def factory_scales(report: bytes) -> Vector:
    if len(report) < 41 or report[0] != CALIBRATION_ID:
        raise ValueError("Unexpected DualSense factory calibration report.")
    speed_plus, speed_minus = struct.unpack_from("<hh", report, 19)
    speed = speed_plus + speed_minus
    scales = []
    for offset in (7, 11, 15):
        plus, minus = struct.unpack_from("<hh", report, offset)
        scale = speed / (plus - minus) if plus > minus else 0
        if not 0.001 <= scale <= 0.5:
            raise ValueError("Invalid DualSense factory gyro scale.")
        scales.append(scale)
    return tuple(scales)


def integrate_rotation(pose: Quaternion, rate: Vector, seconds: float) -> Quaternion:
    x_rate, y_rate, z_rate = (
        math.radians(value) if abs(value) >= RATE_NOISE_FLOOR_DPS else 0.0
        for value in rate
    )
    speed = math.hypot(x_rate, y_rate, z_rate)
    if speed == 0.0 or seconds == 0.0:
        return pose

    half_angle = speed * seconds / 2.0
    scale = math.sin(half_angle) / speed
    rw, rx, ry, rz = math.cos(half_angle), scale * x_rate, scale * y_rate, scale * z_rate
    w, x, y, z = pose
    updated = (
        w * rw - x * rx - y * ry - z * rz,
        w * rx + x * rw + y * rz - z * ry,
        w * ry - x * rz + y * rw + z * rx,
        w * rz + x * ry - y * rx + z * rw,
    )
    length = math.hypot(*updated)
    return tuple(component / length for component in updated)


def relative_angles(pose: Quaternion) -> Vector:
    w, x, y, z = pose
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    length = math.hypot(x, y, z)
    if length < 1e-12:
        return ZERO
    scale = math.degrees(2.0 * math.atan2(length, w)) / length
    return x * scale, y * scale, z * scale


class GyroToggle:
    """Integrate from the pose at the most recent enable press."""

    def __init__(self, first_sample: Sample):
        self.enabled = False
        self._mute = first_sample.mute
        self._ticks = first_sample.ticks
        self._pose = IDENTITY

    def update(self, sample: Sample, rate: Vector) -> tuple[bool, Vector]:
        changed = sample.mute and not self._mute
        seconds = ((sample.ticks - self._ticks) & 0xFFFFFFFF) / SENSOR_TICKS_PER_SECOND
        self._mute = sample.mute
        self._ticks = sample.ticks
        if changed:
            self.enabled = not self.enabled
            self._pose = IDENTITY
            return True, ZERO

        if not self.enabled:
            return False, ZERO
        # A large discontinuity cannot be reconstructed from the latest sample.
        if seconds <= 0.1:
            self._pose = integrate_rotation(self._pose, rate, seconds)
        return False, relative_angles(self._pose)


def axis_fraction(value: float, full_scale: float, deadzone: float) -> float:
    magnitude = max(0.0, abs(value) - deadzone)
    return math.copysign(min(1.0, magnitude / (full_scale - deadzone)), value)


def stick_fraction(raw: int) -> float:
    offset = raw - 128
    fraction = offset / (128 if offset < 0 else 127)
    return axis_fraction(fraction, 1.0, STICK_DEADZONE)


def axis_value(fraction: float, limits: tuple[int, int]) -> int:
    low, high = limits
    return round(low + (high - low) * (1.0 + fraction) / 2.0)


# Fixed-width Win32 types keep the calling conventions and structures explicit.
DWORD, BOOL, WORD = c.c_uint32, c.c_int32, c.c_uint16
HANDLE, POINTER = c.c_void_p, c.c_void_p
DWORD_PTR = c.c_size_t
INVALID_HANDLE = c.c_void_p(-1).value


class Guid(c.Structure):
    _fields_ = [("data1", DWORD), ("data2", WORD), ("data3", WORD), ("data4", c.c_ubyte * 8)]


class DeviceInterface(c.Structure):
    _fields_ = [("size", DWORD), ("guid", Guid), ("flags", DWORD), ("reserved", DWORD_PTR)]


class Overlapped(c.Structure):
    _fields_ = [
        ("internal", DWORD_PTR), ("internal_high", DWORD_PTR),
        ("offset", DWORD), ("offset_high", DWORD), ("event", HANDLE),
    ]


def bind(library, name, result, *arguments):
    function = getattr(library, name)
    function.restype = result
    function.argtypes = arguments
    return function


class DualSenseUSB:
    def __init__(self):
        kernel = c.WinDLL("kernel32.dll", use_last_error=True)
        setup = c.WinDLL("setupapi.dll", use_last_error=True)
        hid = c.WinDLL("hid.dll", use_last_error=True)
        pointer_int = c.POINTER(DWORD)
        pointer_overlapped = c.POINTER(Overlapped)
        pointer_interface = c.POINTER(DeviceInterface)
        pointer_guid = c.POINTER(Guid)

        self.close_handle = bind(kernel, "CloseHandle", BOOL, HANDLE)
        self.create_file = bind(
            kernel, "CreateFileW", HANDLE, c.c_wchar_p, DWORD, DWORD, POINTER, DWORD, DWORD, HANDLE
        )
        self.create_event = bind(kernel, "CreateEventW", HANDLE, POINTER, BOOL, BOOL, c.c_wchar_p)
        self.reset_event = bind(kernel, "ResetEvent", BOOL, HANDLE)
        self.read_file = bind(kernel, "ReadFile", BOOL, HANDLE, POINTER, DWORD, pointer_int, pointer_overlapped)
        self.wait_read = bind(
            kernel, "GetOverlappedResultEx", BOOL, HANDLE, pointer_overlapped, pointer_int, DWORD, BOOL
        )
        self.finish_read = bind(kernel, "GetOverlappedResult", BOOL, HANDLE, pointer_overlapped, pointer_int, BOOL)
        self.cancel_read = bind(kernel, "CancelIoEx", BOOL, HANDLE, pointer_overlapped)

        self.hid_guid = bind(hid, "HidD_GetHidGuid", None, pointer_guid)
        self.preparse = bind(hid, "HidD_GetPreparsedData", c.c_ubyte, HANDLE, c.POINTER(POINTER))
        self.free_preparse = bind(hid, "HidD_FreePreparsedData", c.c_ubyte, POINTER)
        self.get_caps = bind(hid, "HidP_GetCaps", c.c_int32, POINTER, POINTER)
        self.get_feature = bind(hid, "HidD_GetFeature", c.c_ubyte, HANDLE, POINTER, DWORD)

        self.get_devices = bind(
            setup, "SetupDiGetClassDevsW", HANDLE, pointer_guid, c.c_wchar_p, HANDLE, DWORD
        )
        self.enum_interface = bind(
            setup, "SetupDiEnumDeviceInterfaces", BOOL, HANDLE, POINTER, pointer_guid, DWORD, pointer_interface
        )
        self.get_detail = bind(
            setup, "SetupDiGetDeviceInterfaceDetailW", BOOL, HANDLE, pointer_interface,
            POINTER, DWORD, pointer_int, POINTER
        )
        self.destroy_devices = bind(setup, "SetupDiDestroyDeviceInfoList", BOOL, HANDLE)

        self.handle, self.feature_size = self._open_gamepad()
        self.event = self.create_event(None, True, False, None)
        if not self.event:
            error = c.WinError(c.get_last_error())
            self.close_handle(self.handle)
            raise error
        self.buffer = (c.c_ubyte * USB_INPUT_SIZE)()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close_handle(self.event)
        self.close_handle(self.handle)

    def _controller_paths(self):
        guid = Guid()
        self.hid_guid(c.byref(guid))
        # DIGCF_PRESENT | DIGCF_DEVICEINTERFACE
        devices = self.get_devices(c.byref(guid), None, None, 0x12)
        if devices == INVALID_HANDLE:
            raise c.WinError(c.get_last_error())
        try:
            index = 0
            while True:
                info = DeviceInterface(size=c.sizeof(DeviceInterface))
                if not self.enum_interface(devices, None, c.byref(guid), index, c.byref(info)):
                    error = c.get_last_error()
                    if error == 259:  # ERROR_NO_MORE_ITEMS
                        break
                    raise c.WinError(error)
                index += 1
                required = DWORD()
                self.get_detail(devices, c.byref(info), None, 0, c.byref(required), None)
                if required.value == 0:
                    continue
                buffer = c.create_string_buffer(required.value)
                DWORD.from_buffer(buffer).value = 8 if c.sizeof(HANDLE) == 8 else 6
                if self.get_detail(devices, c.byref(info), buffer, len(buffer), None, None):
                    path = c.wstring_at(c.addressof(buffer) + c.sizeof(DWORD))
                    if any(product in path.lower() for product in SONY_USB_DEVICES):
                        yield path
        finally:
            self.destroy_devices(devices)

    def _open_gamepad(self):
        last_error = None
        with closing(self._controller_paths()) as paths:
            for path in paths:
                # GENERIC_READ, shared read/write, OPEN_EXISTING, FILE_FLAG_OVERLAPPED.
                handle = self.create_file(path, 0x80000000, 3, None, 3, 0x40000000, None)
                if handle == INVALID_HANDLE:
                    last_error = c.WinError(c.get_last_error())
                    continue

                keep = False
                try:
                    data = POINTER()
                    if not self.preparse(handle, c.byref(data)):
                        continue
                    try:
                        # HIDP_CAPS uses 32 USHORTs. Its first five fields are usage,
                        # usage page, and input, output, and feature report lengths.
                        caps = (WORD * 32)()
                        if self.get_caps(data, caps) != 0x00110000:
                            continue
                        usage, page, input_size, _, feature_size = caps[:5]
                        if page == 1 and usage == 5 and input_size == USB_INPUT_SIZE:
                            keep = True
                            return handle, feature_size
                    finally:
                        self.free_preparse(data)
                finally:
                    if not keep:
                        self.close_handle(handle)
        if last_error:
            raise RuntimeError("Could not open the wired DualSense for reading. " + str(last_error))
        raise RuntimeError("No wired DualSense gamepad found. Connect it with a USB data cable.")

    def gyro_scales(self) -> tuple[Vector, bool]:
        if self.feature_size >= 41:
            feature = (c.c_ubyte * self.feature_size)()
            feature[0] = CALIBRATION_ID
            if self.get_feature(self.handle, feature, len(feature)):
                try:
                    return factory_scales(bytes(feature)), True
                except ValueError:
                    pass
        return APPROXIMATE_GYRO_SCALE, False

    def read(self) -> Sample:
        request = Overlapped(event=self.event)
        received = DWORD()
        if not self.reset_event(self.event):
            raise c.WinError(c.get_last_error())
        started = False
        finished = False
        try:
            started = True
            if not self.read_file(self.handle, self.buffer, len(self.buffer), None, c.byref(request)):
                error = c.get_last_error()
                if error != 997:  # ERROR_IO_PENDING
                    started = False
                    raise c.WinError(error)
            if not self.wait_read(self.handle, c.byref(request), c.byref(received), 750, False):
                error = c.get_last_error()
                if error == 258:  # WAIT_TIMEOUT
                    raise TimeoutError("No DualSense USB reports for 750 ms.")
                raise c.WinError(error)
            finished = True
        finally:
            if started and not finished:
                # Keep the request and buffer alive until canceled I/O has finished.
                self.cancel_read(self.handle, c.byref(request))
                self.finish_read(self.handle, c.byref(request), c.byref(received), True)
        return parse_usb_report(bytes(self.buffer[:received.value]))


def vjoy_dll_path(custom_path: Path | None) -> Path:
    if custom_path is not None:
        path = custom_path.expanduser().resolve()
        if path.is_file():
            return path
        raise RuntimeError("The vJoy DLL path does not point to a file: " + str(path))

    for env in ("ProgramW6432", "ProgramFiles", "ProgramFiles(x86)"):
        base = os.environ.get(env)
        if base:
            for subdirectory in ("x64", "amd64", "bin", ""):
                path = Path(base) / "vJoy" / subdirectory / "vJoyInterface.dll"
                if path.is_file():
                    return path
    raise RuntimeError(
        "vJoyInterface.dll was not found. Install signed vJoy, or pass "
        "--vjoy-dll with the full path to the x64 DLL from its SDK."
    )


def vjoy_layouts(library, devices, axes, unified):
    enabled = bind(library, "vJoyEnabled", BOOL)
    if not enabled():
        raise RuntimeError("The installed vJoy driver is unavailable.")
    status = bind(library, "GetVJDStatus", c.c_int32, DWORD)
    has_axis = bind(library, "GetVJDAxisExist", BOOL, DWORD, DWORD)
    if unified:
        button_count = bind(library, "GetVJDButtonNumber", c.c_int32, DWORD)
        hat_count = bind(library, "GetVJDContPovNumber", c.c_int32, DWORD)
    for device in devices:
        state = status(device)
        ready = state in (0, 1, 2) and all(has_axis(device, axis) for axis in axes)
        if ready and unified:
            ready = button_count(device) >= len(PAD_BUTTONS) and hat_count(device) >= 1
        yield {"device": device, "status": state, "ready": ready}


def check_vjoy(options):
    dll = vjoy_dll_path(options.vjoy_dll)
    devices = [options.device] if options.device is not None else range(1, 17)
    axes = STICK_AXES + UNIFIED_GYRO_AXES + (TRIGGER_AXIS,) if options.unified else ROTATION_AXES
    print(json.dumps(list(vjoy_layouts(c.CDLL(str(dll)), devices, axes, options.unified))))


class VJoy:
    def __init__(self, dll: Path, preferred_device: int | None, unified: bool = False):
        if c.sizeof(HANDLE) != 8:
            raise RuntimeError("vJoy output needs 64-bit Python.")
        self.unified = unified
        self.axes = STICK_AXES + UNIFIED_GYRO_AXES if unified else ROTATION_AXES
        # vJoy's SDK exports use __cdecl.
        library = c.CDLL(str(dll))
        has_axis = bind(library, "GetVJDAxisExist", BOOL, DWORD, DWORD)
        get_min = bind(library, "GetVJDAxisMin", BOOL, DWORD, DWORD, c.POINTER(c.c_int32))
        get_max = bind(library, "GetVJDAxisMax", BOOL, DWORD, DWORD, c.POINTER(c.c_int32))
        acquire = bind(library, "AcquireVJD", BOOL, DWORD)
        self.release = bind(library, "RelinquishVJD", None, DWORD)
        self.set_axis = bind(library, "SetAxis", BOOL, c.c_int32, DWORD, DWORD)
        if unified:
            self.set_button = bind(library, "SetBtn", BOOL, BOOL, DWORD, c.c_uint8)
            self.set_hat = bind(library, "SetContPov", BOOL, DWORD, DWORD, c.c_uint8)

        devices = [preferred_device] if preferred_device is not None else range(1, 17)
        for layout in vjoy_layouts(library, devices, self.axes, unified):
            if layout["status"] == 1 and layout["ready"] and acquire(layout["device"]):
                self.device = layout["device"]
                break
        else:
            if unified:
                raise RuntimeError(
                    "In Configure vJoy, enable X, Y, Z, Rx, Ry, Rz, Slider, "
                    "at least 14 buttons, and one Continuous POV on the same free device."
                )
            raise RuntimeError("In Configure vJoy, enable Rx, Ry and Rz on a free vJoy device.")

        try:
            self.has_trigger_axis = unified and bool(has_axis(self.device, TRIGGER_AXIS))
            if self.has_trigger_axis:
                self.axes += (TRIGGER_AXIS,)
            self.neutral = (0.0,) * len(self.axes)
            limits = []
            for axis in self.axes:
                low, high = c.c_int32(), c.c_int32()
                if not get_min(self.device, axis, c.byref(low)) or not get_max(self.device, axis, c.byref(high)):
                    raise RuntimeError("Could not read the vJoy axis range.")
                if low.value >= high.value:
                    raise RuntimeError("vJoy reported an invalid axis range.")
                limits.append((low.value, high.value))
            self.limits = limits
            self.positions: tuple[int, ...] = ()
            self.buttons = 0
            self.hat = HAT_NEUTRAL
            self.write(self.neutral, force=True)
        except BaseException:
            self.release(self.device)
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        try:
            self.write(self.neutral, force=True)
        except RuntimeError as error:
            print("Could not center vJoy before release:", error, file=sys.stderr)
        finally:
            self.release(self.device)

    def write(
        self, fractions: tuple[float, ...], buttons: int = 0, hat: int = HAT_NEUTRAL, *, force: bool = False
    ):
        if len(fractions) != len(self.axes):
            raise ValueError("Output sample does not match the vJoy axis layout.")
        positions = tuple(axis_value(value, limits) for value, limits in zip(fractions, self.limits))
        failed = False
        for index, (axis, position) in enumerate(zip(self.axes, positions)):
            if force or not self.unified or position != self.positions[index]:
                if not self.set_axis(position, self.device, axis):
                    failed = True
        if self.unified:
            # Only send changed controls during live play. SDK setters each send a report.
            changed_buttons = BUTTON_MASK if force else buttons ^ self.buttons
            for bit in range(len(PAD_BUTTONS)):
                mask = 1 << bit
                if changed_buttons & mask and not self.set_button(bool(buttons & mask), self.device, bit + 1):
                    failed = True
            if (force or hat != self.hat) and not self.set_hat(hat, self.device, 1):
                failed = True
        if failed:
            raise RuntimeError("vJoy refused a controller update.")
        self.positions = positions
        self.buttons = buttons
        self.hat = hat


def test_output(options):
    with VJoy(vjoy_dll_path(options.vjoy_dll), options.device, options.unified) as output:
        print("Testing vJoy device {}. Watch vJoy Device Properties in joy.cpl.".format(output.device), flush=True)
        for index, axis in enumerate(output.axes):
            print("Sweeping {}. The other axes are centered.".format(AXIS_NAMES[axis]), flush=True)
            for deflection in (-0.9, 0.9, 0.0):
                values = tuple(deflection if i == index else 0.0 for i in range(len(output.axes)))
                output.write(values)
                time.sleep(1.0)
        if output.unified:
            print("Testing the first button and four D-pad directions.", flush=True)
            for hat in (0, 9000, 18000, 27000):
                output.write(output.neutral, buttons=1, hat=hat)
                time.sleep(0.75)
    print("vJoy accepted all updates. The controls are neutral.")


class GyroBiasCalibration:
    def __init__(self, started: float):
        self.started = started
        self.count = 0
        self.totals = [0, 0, 0]

    def add(self, sample: Sample, now: float) -> Vector | None:
        elapsed = now - self.started
        if elapsed < 0:
            return None
        for i, raw in enumerate(sample.counts):
            self.totals[i] += raw
        self.count += 1
        if self.count >= 20 and elapsed >= 0.7:
            return tuple(total / self.count for total in self.totals)
        if elapsed > 2.0:
            raise RuntimeError("Too few USB gyro samples for calibration.")
        return None


def initial_bias(controller: DualSenseUSB, stopping: threading.Event) -> tuple[Vector, Sample] | None:
    print("Keep the controller still for startup gyro calibration.", flush=True)
    calibration = GyroBiasCalibration(time.monotonic())
    while not stopping.is_set():
        sample = controller.read()
        bias = calibration.add(sample, time.monotonic())
        if bias is not None:
            return bias, sample
    return None


def run(options):
    stopping = threading.Event()
    if options.desktop:
        # Closing the launcher's pipe also stops the worker if the window crashes.
        def watch_launcher():
            try:
                os.read(sys.stdin.fileno(), 1)
            finally:
                stopping.set()

        threading.Thread(target=watch_launcher, daemon=True).start()
    with ExitStack() as resources:
        controller = resources.enter_context(DualSenseUSB())
        scales, from_factory = controller.gyro_scales()
        if not from_factory:
            print("Factory calibration unavailable. Using approximate angle scaling.", flush=True)
        initial = initial_bias(controller, stopping)
        if initial is None or stopping.is_set():
            return
        bias, first = initial
        toggle = GyroToggle(first)
        calibration = None
        output = None
        if not options.monitor:
            output = resources.enter_context(VJoy(vjoy_dll_path(options.vjoy_dll), options.device, options.unified))
            if output.unified:
                print("vJoy device {} uses X/Y for left stick, Rx/Ry for right stick, "
                      "Z/Rz/Slider for gyro, and POV 1 for the D-pad.".format(output.device))
                if output.has_trigger_axis:
                    print("Dial/Slider2 is active for analog triggers (L2 negative, R2 positive).")
            else:
                print("vJoy device {} uses Rx, Ry and Rz.".format(output.device))
            print("In joy.cpl, open vJoy Device Properties to watch the output.")
        prefix = "Read-only monitor. " if options.monitor else ""
        exit_hint = "Use Stop to exit." if options.desktop else "Ctrl+C exits."
        print(prefix + "Gyro OFF. Press the mic-mute button to toggle. " + exit_hint, flush=True)

        next_output = next_display = 0.0
        status_line = False
        try:
            while not stopping.is_set():
                sample = controller.read()
                now = time.monotonic()
                rate = tuple((raw - zero) * scale for raw, zero, scale in zip(sample.counts, bias, scales))
                changed, angles = toggle.update(sample, rate if calibration is None else ZERO)
                if changed:
                    if status_line:
                        print()
                        status_line = False
                    if toggle.enabled:
                        # Give the controller time to settle after the mic-mute press.
                        calibration = GyroBiasCalibration(now + 0.15)
                        print("Keep the controller still for gyro calibration.", flush=True)
                    else:
                        calibration = None
                        print("Gyro OFF. Gyro axes centered.", flush=True)
                elif calibration is not None:
                    try:
                        new_bias = calibration.add(sample, now)
                    except RuntimeError as error:
                        calibration = None
                        toggle.enabled = False
                        print(f"Gyro OFF. {error} Press mic-mute to retry.", flush=True)
                    else:
                        if new_bias is not None:
                            bias = new_bias
                            calibration = None
                            next_display = now + 0.2
                            print("Gyro ON. Current pose is neutral.", flush=True)

                if output is not None:
                    buttons = sample.buttons
                    if output.has_trigger_axis:
                        buttons &= ~0xC0  # vJoy buttons 7 and 8
                    digital_changed = output.unified and (buttons != output.buttons or sample.hat != output.hat)
                    periodic_update = (output.unified or toggle.enabled) and now >= next_output
                    if changed or digital_changed or periodic_update:
                        gyro = tuple(axis_fraction(angle, options.range_deg, options.deadzone_deg) for angle in angles)
                        if output.unified:
                            sticks = tuple(stick_fraction(value) for value in sample.sticks)
                            axes = sticks + gyro
                            if output.has_trigger_axis:
                                axes += (sample.trigger_axis,)
                            output.write(axes, buttons, sample.hat)
                        else:
                            output.write(gyro)
                        next_output = now + 1 / 125

                if options.desktop and now >= next_display:
                    raw_gyro = "  ".join(f"{axis} {value:+d}" for axis, value in zip("XYZ", sample.counts))
                    pose = "  ".join(f"{axis} {value:+.1f}" for axis, value in zip("XYZ", angles))
                    virtual = "  ".join(f"{AXIS_NAMES[axis]} {value}" for axis, value in zip(output.axes, output.positions))
                    if calibration is not None:
                        pose = "Calibrating..."
                    print(f"STATS\t{pose}\t{raw_gyro}\t{virtual}", flush=True)
                    next_display = now + 0.10
                elif calibration is None and (options.monitor or toggle.enabled) and now >= next_display:
                    pose_text = "Angle X {:+6.1f} Y {:+6.1f} Z {:+6.1f} deg".format(*angles)
                    if output is None:
                        details = "Rate X {:+6.1f} Y {:+6.1f} Z {:+6.1f} deg/s".format(*rate)
                    else:
                        gyro_start = len(STICK_AXES) if output.unified else 0
                        gyro_positions = output.positions[gyro_start:gyro_start + len(ROTATION_AXES)]
                        details = "vJoy #{} sent {:5d} {:5d} {:5d}".format(output.device, *gyro_positions)
                    print(pose_text + "   " + details, end="\r", flush=True)
                    status_line = True
                    next_display = now + 0.2
        finally:
            if status_line:
                print()


def self_test():
    def check(condition, message):
        if not condition:
            raise AssertionError(message)

    packet = bytearray(USB_INPUT_SIZE)
    packet[0] = USB_INPUT_ID
    packet[1:5] = bytes((0, 128, 255, 130))
    packet[8] = 8  # D-pad is neutral.
    packet[10] = 0x03  # PS and touchpad press must not toggle gyro.
    struct.pack_into("<hhh", packet, 16, -123, 23, -32768)
    struct.pack_into("<I", packet, 28, 0xFFFFFFFD)
    expected = Sample(0xFFFFFFFD, (-123, 23, -32768), False, (0, 128, 255, 130), 0x3000)
    check(parse_usb_report(packet) == expected, "USB fields and centered D-pad")
    packet[9] = 0x0C
    for direction in range(8):
        packet[8] = 0x20 | direction  # Cross and a D-pad direction.
        sample = parse_usb_report(packet)
        check(sample.hat == direction * 4500, "D-pad directions and diagonals")
        check(sample.buttons == 0x30C1, "Both triggers, Cross, PS and touchpad are independent")
    packet[10] |= 0x04
    sample = parse_usb_report(packet)
    check(sample.mute and sample.buttons == 0x30C1, "Mic mute is reserved for gyro toggle")
    trigger_cases = (
        (0, 0, 0.0), (255, 0, -1.0), (0, 255, 1.0),
        (127, 127, 0.0), (255, 255, 0.0), (10, 50, 40 / 255.0),
    )
    for left, right, expected_trigger in trigger_cases:
        packet[5:7] = bytes((left, right))
        sample = parse_usb_report(packet)
        check(sample.trigger_axis == expected_trigger, "Combined analog trigger direction and centering")
        check(sample.buttons == 0x30C1, "Analog trigger position keeps the two digital inputs")

    calibration = bytearray(41)
    calibration[0] = CALIBRATION_ID
    for offset in (7, 11, 15):
        struct.pack_into("<hh", calibration, offset, 1600, -1600)
    struct.pack_into("<hh", calibration, 19, 100, 100)
    check(factory_scales(calibration) == (0.0625,) * 3, "Factory scales")

    def motion(ms, mute=False):
        return Sample((0xFFFE0000 + ms * 3000) & 0xFFFFFFFF, (0, 0, 0), mute)

    for axis in range(3):
        state = GyroToggle(motion(0, True))
        rate = tuple(100.0 if i == axis else 0.0 for i in range(3))
        check(state.update(motion(10, True), rate) == (False, ZERO), "Held button at startup")
        state.update(motion(20), ZERO)
        check(state.update(motion(30, True), rate) == (True, ZERO) and state.enabled, "Enable centers")
        changed, angles = state.update(motion(80, True), rate)
        check(not changed and math.isclose(angles[axis], 5.0, abs_tol=1e-7), "Per-axis rotation through timestamp wrap")
        check(all(abs(angles[i]) < 1e-7 for i in range(3) if i != axis), "Other axes remain centered")
        check(state.update(motion(90), ZERO)[1] == angles, "Holding the pose holds the output")
        check(state.update(motion(100, True), rate) == (True, ZERO) and not state.enabled, "Disable centers")
        check(state.update(motion(150), rate) == (False, ZERO), "Movement while disabled")
        check(state.update(motion(160, True), rate) == (True, ZERO) and state.enabled, "Re-enable zeroes the new pose")
        check(math.isclose(state.update(motion(210), rate)[1][axis], 5.0, abs_tol=1e-7), "Motion relative to the new pose")
    check(axis_fraction(-0.5, 45, 1) == 0.0, "Center dead zone")
    check(axis_fraction(60, 45, 1) == 1.0 and axis_fraction(-60, 45, 1) == -1.0, "Axis saturation")
    check([stick_fraction(v) for v in (0, 127, 128, 130, 255)] == [-1.0, 0.0, 0.0, 0.0, 1.0], "Stick endpoints and dead zone")
    check(len(set(STICK_AXES + UNIFIED_GYRO_AXES + (TRIGGER_AXIS,))) == 8, "Sticks, gyro and triggers have distinct axes")
    check([axis_value(v, (0, 32768)) for v in (-1, 0, 1)] == [0, 16384, 32768], "vJoy logical range")
    print("Self-test passed for pad inputs, centered analog triggers, and gyro re-centering on enable.")


def main():
    parser = argparse.ArgumentParser(description="Use wired DualSense motion and controls with vJoy.")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--monitor", action="store_true", help="read and display USB gyro without opening vJoy")
    mode.add_argument("--test-output", action="store_true", help="test the vJoy outputs without reading the controller")
    mode.add_argument("--self-test", action="store_true", help="test report decoding and toggle logic without hardware")
    mode.add_argument("--check-vjoy", action="store_true", help="report compatible vJoy devices as JSON without acquiring them")
    mode.add_argument("--desktop", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--unified", action="store_true", help="put both sticks, D-pad, buttons and gyro on one vJoy device")
    parser.add_argument("--device", type=int, metavar="ID", help="select a free vJoy device (1-16)")
    parser.add_argument("--vjoy-dll", type=Path, metavar="PATH", help="path to the x64 vJoyInterface.dll")
    parser.add_argument("--range-deg", type=float, default=45.0, help="relative angle for full stick deflection (default: 45)")
    parser.add_argument("--deadzone-deg", type=float, default=1.0, help="neutral angle dead zone (default: 1)")
    options = parser.parse_args()
    if options.self_test:
        self_test()
        return 0
    if os.name != "nt":
        parser.error("Live mode runs on Windows. Use --self-test here.")
    if options.device is not None and not 1 <= options.device <= 16:
        parser.error("--device must be between 1 and 16")
    if not 0 <= options.deadzone_deg < options.range_deg <= 180:
        parser.error("require 0 <= --deadzone-deg < --range-deg <= 180")
    try:
        if options.test_output:
            test_output(options)
        elif options.check_vjoy:
            check_vjoy(options)
        else:
            run(options)
    except KeyboardInterrupt:
        print("Stopped.")
    except (OSError, RuntimeError, ValueError) as error:
        print("DualSenseGyro:", error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

