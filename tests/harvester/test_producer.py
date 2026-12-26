# SPDX-License-Identifier: Apache-2.0
"""The producer, seen from a real GenTL consumer."""
import functools
import time

import numpy as np
import pytest
from genicam.genapi import EAccessMode, GenericException
from genicam.gentl import TimeoutException
from harvesters.core import Harvester

WIDTH, HEIGHT = 512, 424
# Component: (pixel format, width, height, bytes per pixel)
COMPONENTS = {
    "Range": ("Coord3D_C16", WIDTH, HEIGHT, 2),
    "Infrared": ("Mono16", WIDTH, HEIGHT, 2),
    "Intensity": ("RGB8", 960, 540, 3),
}
SQUARE = {"Range": 800, "Infrared": 60000, "Intensity": (255, 128, 0)}


@functools.lru_cache(maxsize=None)
def gradient(component):
    """Image without the square. Cached: the tests must keep up with 30 Hz."""
    _, width, height, _ = COMPONENTS[component]
    y, x = np.mgrid[0:height, 0:width]
    if component == "Range":
        return (1500 + 2 * x + y).astype(np.uint16)
    if component == "Infrared":
        return (64 * x + 32 * y).astype(np.uint16)
    return np.stack([x // 4, y // 3, np.full_like(x, 64)], axis=-1).astype(np.uint8)


def expected_image(component, frame_id, depth_range=(500, 8000)):
    """Same images as renderRow() in src/backend/SimulatedBackend.cpp."""
    _, width, height, _ = COMPONENTS[component]
    size = width // 8
    top = (height - size) // 2
    left = frame_id * (width // 128) % (width - size)
    image = gradient(component).copy()
    image[top:top + size, left:left + size] = SQUARE[component]
    if component == "Range":
        image[:, :16] = 0
        image[(image < depth_range[0]) | (image > depth_range[1])] = 0
    return image


def fetch_checked(ia, name="Range", **settings):
    """Fetches a frame, checks every pixel and returns (frame id, timestamp)."""
    with ia.fetch(timeout=3) as buffer:
        component = buffer.payload.components[0]
        pixel_format, width, height, _ = COMPONENTS[name]
        assert (component.width, component.height) == (width, height)
        assert component.data_format == pixel_format
        frame_id = buffer.module.frame_id
        expected = expected_image(name, frame_id, **settings)
        assert component.data.dtype == expected.dtype
        np.testing.assert_array_equal(component.data.reshape(expected.shape), expected)
        return frame_id, buffer.timestamp_ns


def check_sequence(frames, rate=30):
    ids = np.array([f[0] for f in frames], dtype=np.int64)
    stamps = np.array([f[1] for f in frames], dtype=np.int64)
    assert (np.diff(ids) > 0).all()
    np.testing.assert_allclose(np.diff(stamps) / np.diff(ids), 1e9 / rate, rtol=1e-3)


# --- 1. Loading ---------------------------------------------------------------

def test_load_and_unload_repeatedly(cti_path):
    for _ in range(10):
        h = Harvester()
        h.add_file(cti_path, check_existence=True, check_validity=True)
        h.update()
        assert len(h.device_info_list) == 1
        h.reset()


# --- 2. Discovery and XML -----------------------------------------------------

def test_discovery(harvester):
    (info,) = harvester.device_info_list
    assert info.id_ == "RGBD-SIM-0001"
    assert info.serial_number == "SIM0001"
    assert info.model == "Simulated Kinect v2"
    assert info.tl_type == "Custom"
    assert info.access_status == 1  # read/write


def test_open_by_serial_number(harvester):
    harvester.create({"serial_number": "SIM0001"}).destroy()


def test_remote_device_features(acquirer):
    nm = acquirer.remote_device.node_map
    assert nm.DeviceModelName.value == "Simulated Kinect v2"
    assert nm.DeviceFirmwareVersion.value
    assert nm.DeviceTLType.value == "Custom"
    assert nm.ComponentSelector.value == "Range"
    assert nm.ComponentEnable.value is True
    assert nm.PixelFormat.value == "Coord3D_C16"
    assert (nm.Width.value, nm.Height.value) == (WIDTH, HEIGHT)
    assert nm.PayloadSize.value == WIDTH * HEIGHT * 2
    assert nm.AcquisitionMode.value == "Continuous"
    assert nm.AcquisitionFrameRate.value == pytest.approx(30)
    assert nm.Scan3dDistanceUnit.value == "Millimeter"
    assert nm.Scan3dCoordinateScale.value == 1.0
    assert nm.Scan3dInvalidDataValue.value == 0.0


def test_local_module_features(acquirer, cti_path, backend):
    system = acquirer.system.node_map
    assert system.TLType.value == "Custom"
    assert system.TLPath.value.lower() == cti_path.lower()
    assert system.InterfaceID.value == {"simulated": "RGBD-SIM", "network": "RGBD-NET"}[backend]
    interface = acquirer.interface.node_map
    interface.DeviceUpdateList.execute()
    assert interface.DeviceID.value == "RGBD-SIM-0001"
    assert interface.DeviceAccessStatus.value == "OpenReadWrite"
    device = acquirer.device.node_map
    assert device.DeviceSerialNumber.value == "SIM0001"
    assert device.StreamID.value == "Stream0"


def test_every_feature_is_readable(acquirer):
    """Catches XML nodes pointing to registers that do not exist."""
    modules = {
        "system": acquirer.system, "interface": acquirer.interface,
        "device": acquirer.device, "remote": acquirer.remote_device,
    }
    for name, module in modules.items():
        read = 0
        for node in module.node_map.nodes:
            if node.node.get_access_mode() in (EAccessMode.RO, EAccessMode.RW) and hasattr(node, "to_string"):
                node.to_string()
                read += 1
        assert read > 10, name


# --- 3. Depth acquisition -----------------------------------------------------

def test_no_frames_before_start(acquirer):
    acquirer.start()
    acquirer.remote_device.node_map.AcquisitionStop.execute()
    with pytest.raises(TimeoutException):
        for _ in range(10):  # more than the buffers possibly filled meanwhile
            acquirer.fetch(timeout=0.2).queue()
    acquirer.stop()


def test_repeated_start_stop(acquirer):
    for _ in range(20):
        acquirer.start()
        check_sequence([fetch_checked(acquirer) for _ in range(3)])
        acquirer.stop()


def test_background_thread(acquirer):
    acquirer.start(run_as_thread=True)
    check_sequence([fetch_checked(acquirer) for _ in range(30)])
    acquirer.stop()


def test_destroy_while_acquiring(harvester):
    for _ in range(5):
        ia = harvester.create(0)
        ia.start()
        fetch_checked(ia)
        ia.destroy()


# --- 4. Components and parameters ---------------------------------------------

def test_switch_component(acquirer):
    nm = acquirer.remote_device.node_map
    for name in ["Intensity", "Infrared", "Range", "Intensity", "Range"]:
        pixel_format, width, height, depth = COMPONENTS[name]
        nm.ComponentSelector.value = name
        # Also checks that the cached values of the previous component are gone.
        assert nm.PixelFormat.value == pixel_format
        assert (nm.Width.value, nm.Height.value) == (width, height)
        assert (nm.WidthMax.value, nm.HeightMax.value) == (width, height)
        assert nm.PayloadSize.value == width * height * depth
        acquirer.start()
        check_sequence([fetch_checked(acquirer, name) for _ in range(5)])
        acquirer.stop()


def test_component_locked_while_acquiring(acquirer):
    nm = acquirer.remote_device.node_map
    acquirer.start()
    assert nm.ComponentSelector.get_access_mode() == EAccessMode.RO
    with pytest.raises(GenericException):
        nm.ComponentSelector.value = "Infrared"
    fetch_checked(acquirer)
    acquirer.stop()
    assert nm.ComponentSelector.get_access_mode() == EAccessMode.RW


def test_depth_range(acquirer):
    nm = acquirer.remote_device.node_map
    assert (nm.DepthRangeMin.value, nm.DepthRangeMax.value) == (500, 8000)
    nm.DepthRangeMin.value = 1000
    nm.DepthRangeMax.value = 2000
    assert (nm.DepthRangeMin.max, nm.DepthRangeMax.min) == (2000, 1000)
    with pytest.raises(GenericException):
        nm.DepthRangeMin.value = 2001
    with pytest.raises(GenericException):
        nm.DepthRangeMax.value = 8001
    acquirer.start()
    for _ in range(5):
        fetch_checked(acquirer, depth_range=(1000, 2000))
    acquirer.stop()


def test_frame_rate(acquirer):
    rate = acquirer.remote_device.node_map.AcquisitionFrameRate
    assert (rate.min, rate.max) == pytest.approx((1, 30))
    for value in (0.5, 31):
        with pytest.raises(GenericException):
            rate.value = value
    for value in (29.97, 12.5):
        rate.value = value
        assert rate.value == pytest.approx(value)
        acquirer.start()
        begin = time.perf_counter()
        check_sequence([fetch_checked(acquirer) for _ in range(20)], value)
        assert time.perf_counter() - begin == pytest.approx(20 / value, rel=0.2)
        acquirer.stop()


def test_change_parameters_while_acquiring(acquirer):
    nm = acquirer.remote_device.node_map
    acquirer.start()
    last = 0
    for rate, limit in ((30, 2000), (10, 2500), (25, 1800)):
        nm.AcquisitionFrameRate.value = rate
        nm.DepthRangeMax.value = limit
        for _ in range(acquirer.num_buffers + 2):  # frames with the old settings
            with acquirer.fetch(timeout=3):
                pass
        frames = [fetch_checked(acquirer, depth_range=(500, limit)) for _ in range(8)]
        check_sequence(frames, rate)
        assert frames[0][0] > last
        last = frames[-1][0]
    acquirer.stop()


@pytest.mark.parametrize("name", COMPONENTS)
def test_1000_frames(acquirer, name):
    acquirer.remote_device.node_map.ComponentSelector.value = name
    acquirer.num_buffers = 8
    acquirer.start()
    frames = [fetch_checked(acquirer, name) for _ in range(1000)]
    stream = acquirer.data_streams[0]
    lost = stream.num_underrun
    acquirer.stop()
    check_sequence(frames)
    assert lost == 0
    assert frames[-1][0] - frames[0][0] == 999
