# SPDX-License-Identifier: Apache-2.0
"""Network failures, and the protocol seen from an independent implementation.

The messages are written by hand from docs/protocol.md, on purpose.
"""
import contextlib
import multiprocessing
import socket
import struct
import threading
import time

import pytest
from genicam.gentl import IoException
from conftest import SimServer
from test_producer import check_sequence, fetch_checked

HELLO, OPEN, READ, WRITE, CLOSE, ATTACH, FRAME = range(1, 8)
OK, INVALID_ADDRESS, INVALID_VALUE, ACCESS_DENIED, BUSY, BAD_REQUEST, UNSUPPORTED = range(7)
VERSION = struct.pack("<I", 2)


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
        assert (status, version, busy) == (OK, 2, 0)
        assert data[10:10 + size] == b"RGBD-SIM-0001"

        assert ask(control, READ, struct.pack("<QI", 0x1008, 4))[0] == ACCESS_DENIED  # not open
        status, token = ask(control, OPEN)
        assert (status, len(token)) == (OK, 8)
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

def run_fake_camera(pipe, first_frame, hello):
    descriptor = VERSION + struct.pack("<I", 0) + b"".join(
        struct.pack("<H", len(s)) + s for s in (b"FAKE", b"V", b"M", b"S", b"1"))

    def serve(sock):
        with sock, contextlib.suppress(OSError):
            while True:
                kind, _, data = receive_message(sock)
                if kind == HELLO and hello is not None:
                    return sock.sendall(hello)
                reply = {HELLO: descriptor, OPEN: bytes(8)}.get(kind, b"")
                if kind == READ:
                    address, size = struct.unpack("<QI", data)
                    # A small payload: the frames below are allowed to be larger.
                    reply = struct.pack("<I", {0x1010: 64}.get(address, 0)).ljust(size, b"\0")[:size]
                sock.sendall(message(kind, reply))
                if kind == ATTACH:
                    sock.sendall(first_frame)
                    return time.sleep(0.2)

    with socket.create_server(("127.0.0.1", 0)) as listener:
        pipe.send(listener.getsockname()[1])
        while True:
            threading.Thread(target=serve, args=(listener.accept()[0],), daemon=True).start()


@contextlib.contextmanager
def fake_camera(first_frame=None, hello=None):
    """Answers like a camera, then sends `first_frame` and closes the stream.

    It needs its own process: the producer is called holding the lock of the
    Python interpreter, so a thread here could not answer.
    """
    context = multiprocessing.get_context("spawn")
    pipe, child = context.Pipe()
    process = context.Process(target=run_fake_camera, args=(child, first_frame, hello), daemon=True)
    process.start()
    try:
        assert pipe.poll(20), "the fake camera did not start"
        yield f"127.0.0.1:{pipe.recv()}"
    finally:
        process.kill()
        process.join()


def frame(width, height, pixel_format=0x01100007, size=None, body=None):
    size = width * height * 2 if size is None else size
    return message(FRAME, struct.pack("<QQIIII", 1, 1, pixel_format, width, height, 0) +
                   (bytes(size) if body is None else body))


@pytest.mark.parametrize("hello", ids=range(7), argvalues=[
    b"", b"garbage garbage", message(OPEN), message(HELLO, b"\1"), message(HELLO, bytes(28)),
    message(HELLO, VERSION + bytes(4) + b"\xff\xff"),
    b"RGBD" + struct.pack("<HHI", HELLO, OK, 0xFFFFFFFF),
])
def test_invalid_hello(open_harvester, hello):
    with fake_camera(hello=hello) as address:
        assert open_harvester(address).device_info_list == []


@pytest.mark.parametrize("data", ids=range(10), argvalues=[
    b"garbage garbage", message(HELLO), message(FRAME, b"short"),
    frame(0, 0), frame(8, 0, size=0), frame(8, 4, size=60), frame(8, 4, pixel_format=0),
    frame(0xFFFFFFFF, 0xFFFFFFFF, size=8), frame(8, 4)[:-10],
    b"RGBD" + struct.pack("<HHI", FRAME, OK, 0xFFFFFFFF),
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
