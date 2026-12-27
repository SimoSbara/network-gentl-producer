# SPDX-License-Identifier: Apache-2.0
"""Network failures, and the protocol seen from an independent implementation.

The messages are written by hand from docs/protocol.md, on purpose.
"""
import contextlib
import hashlib
import multiprocessing
import socket
import struct
import threading
import time
from pathlib import Path

import numpy as np
import pytest
from genicam.gentl import IoException
from conftest import SimServer
from test_producer import check_sequence, expected_image, fetch_checked

HELLO, OPEN, READ, WRITE, CLOSE, ATTACH, FRAME = range(1, 8)
OK, INVALID_ADDRESS, INVALID_VALUE, ACCESS_DENIED, BUSY, BAD_REQUEST, UNSUPPORTED = range(7)
XML_BASE = 0x10000000
VERSION = struct.pack("<I", 3)


def message(kind, payload=b"", status=OK):
    return b"RGBD" + struct.pack("<HHI", kind, status, len(payload)) + payload


def receive(sock, size):
    data = b""
    while len(data) < size:
        part = sock.recv(size - len(data))
        if not part:
            raise ConnectionError("closed")
        data += part
    return data


def receive_message(sock):
    head = receive(sock, 12)
    assert head[:4] == b"RGBD"
    kind, status, size = struct.unpack("<HHI", head[4:])
    return kind, status, receive(sock, size)


def ask(sock, kind, payload=b""):
    sock.sendall(message(kind, payload))
    reply, status, data = receive_message(sock)
    assert reply == kind
    return status, data


def connect(server, greet=True):
    sock = socket.create_connection(("127.0.0.1", server.port), timeout=5)
    if greet:
        assert ask(sock, HELLO, VERSION)[0] == OK
    return sock


@pytest.fixture
def server(cti_path):
    s = SimServer(cti_path)
    yield s
    s.kill()


# --- Independent client ------------------------------------------------------

def test_protocol(server):
    with connect(server, greet=False) as control, connect(server) as stream:
        status, data = ask(control, HELLO, VERSION)
        version, busy, size = struct.unpack_from("<IIH", data)
        assert (status, version, busy) == (OK, 3, 0)
        assert data[10:10 + size] == b"RGBD-SIM-0001"

        assert ask(control, READ, struct.pack("<QI", 0x1008, 4))[0] == ACCESS_DENIED  # not open
        status, reply = ask(control, OPEN)
        assert (status, len(reply), reply[8:]) == (OK, 12, bytes(4))  # no XML
        token = reply[:8]
        assert ask(control, READ, struct.pack("<QI", 0x1008, 8)) == (OK, struct.pack("<II", 512, 424))
        assert ask(control, READ, struct.pack("<QI", 0, 4))[0] == INVALID_ADDRESS
        assert ask(control, READ, struct.pack("<QI", 0x1008, 1 << 31))[0] == INVALID_ADDRESS
        assert ask(control, WRITE, struct.pack("<QI", 0x1000, 99))[0] == INVALID_VALUE
        assert ask(control, WRITE, struct.pack("<QI", 0x1008, 1))[0] == ACCESS_DENIED
        assert ask(control, WRITE, b"short")[0] != OK
        assert ask(control, 99)[0] != OK

        with connect(server) as other:
            assert ask(other, OPEN)[0] == BUSY
        with connect(server) as other:
            assert ask(other, ATTACH, bytes(8))[0] == ACCESS_DENIED

        assert ask(stream, ATTACH, token)[0] == OK
        assert ask(control, WRITE, struct.pack("<QI", 0x2000, 1))[0] == OK
        kind, _, frame = receive_message(stream)
        assert kind == FRAME
        assert struct.unpack_from("<QQIIII", frame)[2:] == (0x011000B8, 512, 424, 0)
        assert len(frame) == 32 + 512 * 424 * 2

        # Closing the camera ends the stream, and the next client can open it.
        assert ask(control, CLOSE)[0] == OK
        with pytest.raises((ConnectionError, OSError)):
            while True:
                receive_message(stream)
        with connect(server) as other:
            assert ask(other, OPEN)[0] == OK


def test_server_survives_malformed_clients(server):
    with connect(server, greet=False) as sock:
        assert ask(sock, HELLO, struct.pack("<I", 99))[0] == UNSUPPORTED
        assert ask(sock, OPEN)[0] == BAD_REQUEST
    for garbage in (b"GET / HTTP/1.1\r\n\r\n", b"RGBD" + struct.pack("<HHI", HELLO, 0, 0xFFFFFFFF)):
        with connect(server, greet=False) as sock:
            sock.sendall(garbage)
            with pytest.raises((ConnectionError, OSError)):
                receive_message(sock)
    with connect(server, greet=False) as sock:
        sock.sendall(b"RGB")  # leaves in the middle of a message
    with connect(server) as sock:
        assert ask(sock, OPEN)[0] == OK


# --- Producer ----------------------------------------------------------------

def test_busy_camera(server, open_harvester):
    address = f"127.0.0.1:{server.port}"
    with connect(server) as other:
        assert ask(other, OPEN)[0] == OK
        h = open_harvester(address)
        assert h.device_info_list[0].access_status == 4  # busy
        with pytest.raises(Exception):
            h.create(0)
    # The other client crashed instead of closing: the camera is free again.
    deadline = time.monotonic() + 3
    while h.device_info_list[0].access_status != 1 and time.monotonic() < deadline:
        time.sleep(0.05)
        h.update()
    h.create(0).destroy()


def test_unreachable_cameras(server, open_harvester):
    with socket.socket() as unused:  # bound but not listening
        unused.bind(("127.0.0.1", 0))
        closed_port = unused.getsockname()[1]
        good = f"127.0.0.1:{server.port}"
        begin = time.perf_counter()
        # 192.0.2.0/24 is reserved for documentation: nobody answers.
        h = open_harvester(f"192.0.2.1,192.0.2.2,127.0.0.1:{closed_port},{good},{good}")
        assert len(h.device_info_list) == 1
        assert time.perf_counter() - begin < 5


def test_disconnection_and_recovery(cti_path, open_harvester):
    server = SimServer(cti_path)
    port = server.port
    try:
        h = open_harvester(f"127.0.0.1:{port}")
        ia = h.create(0)
        ia.start()
        fetch_checked(ia)
        server.kill()
        begin = time.perf_counter()
        with pytest.raises(IoException):  # not a timeout
            for _ in range(20):
                ia.fetch(timeout=5).queue()
        assert time.perf_counter() - begin < 3
        with pytest.raises(IoException):  # Harvester cannot stop the camera
            ia.destroy()
        ia.destroy()  # releases everything
        h.update()
        assert h.device_info_list == []

        server = SimServer(cti_path, port)
        h.update()
        ia = h.create(0)
        ia.start()
        check_sequence([fetch_checked(ia) for _ in range(5)])
        ia.destroy()
    finally:
        server.kill()


# --- Producer against a hostile camera ---------------------------------------

def run_fake_camera(pipe, first_frame, hello, payload, xml_size, xml):
    descriptor = VERSION + struct.pack("<I", 0) + b"".join(
        struct.pack("<H", len(s)) + s for s in (b"FAKE", b"V", b"M", b"S", b"1"))

    def serve(sock):
        with sock, contextlib.suppress(OSError):
            while True:
                kind, _, data = receive_message(sock)
                if kind == HELLO and hello is not None:
                    return sock.sendall(hello)
                reply = {HELLO: descriptor, OPEN: bytes(8) + struct.pack("<I", xml_size)}.get(kind, b"")
                if kind == READ:
                    address, size = struct.unpack("<QI", data)
                    if address >= XML_BASE:
                        if xml is None:
                            return sock.sendall(message(kind, status=INVALID_ADDRESS))
                        offset = address - XML_BASE
                        sock.sendall(message(kind, xml[offset:offset + size]))
                        continue
                    reply = struct.pack("<I", {0x1010: payload}.get(address, 0)).ljust(size, b"\0")[:size]
                sock.sendall(message(kind, reply))
                if kind == ATTACH:
                    sock.sendall(first_frame)
                    return time.sleep(0.2)

    with socket.create_server(("127.0.0.1", 0)) as listener:
        pipe.send(listener.getsockname()[1])
        while True:
            threading.Thread(target=serve, args=(listener.accept()[0],), daemon=True).start()


@contextlib.contextmanager
def fake_camera(first_frame=None, hello=None, payload=64, xml_size=0, xml=None):
    """Answers like a camera, then sends `first_frame` and closes the stream.

    `payload` is the announced size: the frames are allowed to be larger.

    It needs its own process: the producer is called holding the lock of the
    Python interpreter, so a thread here could not answer.
    """
    context = multiprocessing.get_context("spawn")
    pipe, child = context.Pipe()
    process = context.Process(target=run_fake_camera, args=(child, first_frame, hello, payload, xml_size, xml),
                              daemon=True)
    process.start()
    try:
        assert pipe.poll(20), "the fake camera did not start"
        yield f"127.0.0.1:{pipe.recv()}"
    finally:
        process.kill()
        process.join()


RGB8 = 0x02180014


def frame(width, height, pixel_format=0x01100007, size=None, body=None, encoding=0, frame_id=1):
    size = width * height * 2 if size is None else size
    return message(FRAME, struct.pack("<QQIIII", frame_id, 1, pixel_format, width, height,
                                      encoding) +
                   (bytes(size) if body is None else body))


@pytest.mark.parametrize("hello", ids=range(7), argvalues=[
    b"", b"garbage garbage", message(OPEN), message(HELLO, b"\1"), message(HELLO, bytes(28)),
    message(HELLO, VERSION + bytes(4) + b"\xff\xff"),
    b"RGBD" + struct.pack("<HHI", HELLO, OK, 0xFFFFFFFF),
])
def test_invalid_hello(open_harvester, hello):
    with fake_camera(hello=hello) as address:
        assert open_harvester(address).device_info_list == []


@pytest.mark.parametrize("data", ids=range(15), argvalues=[
    b"garbage garbage", message(HELLO), message(FRAME, b"short"),
    frame(0, 0), frame(8, 0, size=0), frame(8, 4, size=60), frame(8, 4, pixel_format=0),
    frame(0xFFFFFFFF, 0xFFFFFFFF, size=8), frame(8, 4)[:-10],
    b"RGBD" + struct.pack("<HHI", FRAME, OK, 0xFFFFFFFF),
    # Encodings: unknown, not of an RGB8 image, empty, too large, without the right to be raw.
    frame(8, 4, RGB8, body=b"x" * 96, encoding=3), frame(8, 4, body=b"x" * 64, encoding=1),
    frame(8, 4, RGB8, body=b"", encoding=1), frame(0xFFFF, 0xFFFF, RGB8, body=b"x", encoding=2),
    frame(8, 4, RGB8, body=b"x" * 50, encoding=0),
])
def test_invalid_frame(open_harvester, data):
    with fake_camera(first_frame=data) as address:
        ia = open_harvester(address).create(0)
        ia.start()
        with pytest.raises(IoException):
            ia.fetch(timeout=5)
        ia.destroy()


def test_frame_larger_than_the_buffers(open_harvester):
    """The excess is dropped, never written past the end of the buffer."""
    with fake_camera(first_frame=frame(512, 512) + frame(8, 4)) as address:
        ia = open_harvester(address).create(0)
        ia.start()
        with ia.fetch(timeout=5) as buffer:  # Harvester skips the incomplete one
            assert buffer.payload.components[0].width == 8
        ia.destroy()


# --- Compressed colour --------------------------------------------------------

@pytest.fixture
def jpeg_server(cti_path):
    s = SimServer(cti_path, options=["--jpeg"])
    yield s
    s.kill()


def test_jpeg_colour(jpeg_server, open_harvester):
    ia = open_harvester(f"127.0.0.1:{jpeg_server.port}").create(0)
    ia.remote_device.node_map.ComponentSelector.value = "Intensity"
    ia.start()
    for _ in range(20):
        with ia.fetch(timeout=3) as buffer:
            component = buffer.payload.components[0]
            assert component.data_format == "RGB8"
            assert (component.width, component.height) == (960, 540)
            image = component.data.reshape(540, 960, 3).astype(int)
            expected = expected_image("Intensity", buffer.module.frame_id)
            assert np.abs(image - expected).mean() < 2  # a mirrored image is above 60
    ia.stop()
    # The other components are not compressed.
    ia.remote_device.node_map.ComponentSelector.value = "Range"
    ia.start()
    fetch_checked(ia)
    ia.destroy()


def capture_jpeg(server):
    """The body of a colour frame, as it travels."""
    with connect(server) as control, connect(server) as stream:
        token = ask(control, OPEN)[1][:8]
        assert ask(control, WRITE, struct.pack("<QI", 0x1000, 0))[0] == OK
        assert ask(stream, ATTACH, token)[0] == OK
        assert ask(control, WRITE, struct.pack("<QI", 0x2000, 1))[0] == OK
        _, _, data = receive_message(stream)
        assert struct.unpack_from("<IIII", data, 16) == (RGB8, 960, 540, 2)
        assert data[32:34] == b"\xff\xd8"
        return data[32:]


def test_damaged_jpeg_loses_only_its_frame(jpeg_server, open_harvester):
    jpeg = capture_jpeg(jpeg_server)
    noise = bytearray(jpeg)
    noise[2:2000] = bytes(1998)
    damaged = [jpeg[:len(jpeg) // 2], jpeg[:100], b"x", bytes(noise)]
    frames = b"".join(frame(960, 540, RGB8, body=body, encoding=2, frame_id=i + 1)
                      for i, body in enumerate(damaged))
    frames += frame(480, 270, RGB8, body=jpeg, encoding=2, frame_id=5)  # another size
    frames += frame(960, 540, RGB8, body=jpeg, encoding=1, frame_id=6)
    with fake_camera(first_frame=frames, payload=960 * 540 * 3) as address:
        ia = open_harvester(address).create(0)
        ia.num_buffers = 8  # the frames arrive all together
        ia.start()
        with ia.fetch(timeout=5) as buffer:  # Harvester skips the incomplete ones
            assert buffer.module.frame_id == 6
        ia.destroy()


def test_jpeg_larger_than_the_buffers(jpeg_server, open_harvester):
    jpeg = capture_jpeg(jpeg_server)
    frames = frame(960, 540, RGB8, body=jpeg, encoding=2) + frame(8, 4)
    with fake_camera(first_frame=frames) as address:
        ia = open_harvester(address).create(0)
        ia.start()
        with ia.fetch(timeout=5) as buffer:
            assert buffer.payload.components[0].width == 8
        ia.destroy()


def test_other_protocol_version_is_ignored(open_harvester):
    descriptor = struct.pack("<II", 1, 0) + b"".join(
        struct.pack("<H", len(s)) + s for s in (b"OLD", b"V", b"M", b"S", b"1"))
    with fake_camera(hello=message(HELLO, descriptor)) as address:
        assert open_harvester(address).device_info_list == []


# --- XML of the camera --------------------------------------------------------

@pytest.mark.parametrize("own", [False, True])
def test_camera_with_its_own_xml(cti_path, open_harvester, tmp_path, own):
    base = (Path(__file__).parents[2] / "xml" / "remote_device.xml").read_text("utf-8")
    end = "</RegisterDescription>"
    assert "<pFeature>Width</pFeature>" in base
    xml = (base.replace("<pFeature>Width</pFeature>",
                        "<pFeature>Width</pFeature><pFeature>OnlyHere</pFeature>", 1)
           .replace(end, '<Integer Name="OnlyHere" NameSpace="Custom"><Value>42</Value></Integer>\n'
                    f"<!-- {'x' * 100000} -->\n{end}")).encode()  # longer than one message
    path = tmp_path / "camera.xml"
    path.write_bytes(xml)
    server = SimServer(cti_path, options=["--xml", str(path)] if own else [])
    try:
        ia = open_harvester(f"127.0.0.1:{server.port}").create(0)
        node_map = ia.remote_device.node_map
        assert hasattr(node_map, "OnlyHere") == own
        url = ia.remote_device.port.url_info_list[0]
        # The name depends on the content: applications can cache the files by name.
        digest = hashlib.sha1(xml)
        assert (url.file_name == f"camera_{digest.hexdigest()[:8]}.xml") == own
        if own:
            assert node_map.OnlyHere.value == 42
            assert url.file_size == len(xml)
            sha1 = bytes(20)  # the binding writes into it
            url.get_file_sha1_hash(sha1)
            assert sha1 == digest.digest()
        ia.start()
        fetch_checked(ia)
        ia.destroy()
    finally:
        server.kill()


@pytest.mark.parametrize("size, xml", ids=["huge", "refused", "short"], argvalues=[
    (0xFFFFFFFF, None), (1000, None), (1000, b"<?xml"),
])
def test_unreadable_xml(open_harvester, size, xml):
    with fake_camera(xml_size=size, xml=xml) as address:
        h = open_harvester(address)
        with pytest.raises(Exception):
            h.create(0)
        h.update()  # the producer still works
        assert len(h.device_info_list) == 1
