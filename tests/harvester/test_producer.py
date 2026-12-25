# SPDX-License-Identifier: Apache-2.0
"""Steps 1-3 of the plan, seen from a real GenTL consumer."""
import numpy as np
import pytest
from genicam.genapi import EAccessMode
from genicam.gentl import TimeoutException
from harvesters.core import Harvester

WIDTH, HEIGHT = 512, 424


def expected_depth(frame_id):
    """Same image as renderDepthRow() in src/backend/SimulatedBackend.cpp."""
    y, x = np.mgrid[0:HEIGHT, 0:WIDTH]
    depth = 1500 + 2 * x + y
    left = (frame_id * 4) % (WIDTH - 64)
    depth[180:244, left:left + 64] = 800
    depth[:, :16] = 0
    return depth.astype(np.uint16)


def fetch_checked(ia):
    """Fetches a frame, checks every pixel and returns (frame id, timestamp)."""
    with ia.fetch(timeout=3) as buffer:
        component = buffer.payload.components[0]
        assert (component.width, component.height) == (WIDTH, HEIGHT)
        assert component.data_format == "Coord3D_C16"
        assert component.data.dtype == np.uint16
        frame_id = buffer.module.frame_id
        image = component.data.reshape(HEIGHT, WIDTH)
        np.testing.assert_array_equal(image, expected_depth(frame_id))
        return frame_id, buffer.timestamp_ns


def check_sequence(frames):
    ids = np.array([f[0] for f in frames], dtype=np.int64)
    stamps = np.array([f[1] for f in frames], dtype=np.int64)
    assert (np.diff(ids) > 0).all()
    np.testing.assert_allclose(np.diff(stamps) / np.diff(ids), 1e9 / 30, rtol=1e-3)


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


def test_local_module_features(acquirer, cti_path):
    system = acquirer.system.node_map
    assert system.TLType.value == "Custom"
    assert system.TLPath.value.lower() == cti_path.lower()
    assert system.InterfaceID.value == "RGBD-SIM"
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


def test_1000_frames(acquirer):
    acquirer.num_buffers = 8
    acquirer.start()
    frames = [fetch_checked(acquirer) for _ in range(1000)]
    stream = acquirer.data_streams[0]
    lost = stream.num_underrun
    acquirer.stop()
    check_sequence(frames)
    assert lost == 0
    assert frames[-1][0] - frames[0][0] == 999
