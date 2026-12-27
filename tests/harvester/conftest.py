# SPDX-License-Identifier: Apache-2.0
import os
import subprocess
from pathlib import Path

import pytest
from harvesters.core import Harvester

ROOT = Path(__file__).resolve().parents[2]


class SimServer:
    """The simulated camera published over TCP by network_sim_server."""

    def __init__(self, cti_path, port=0, options=()):
        name = "network_sim_server.exe" if os.name == "nt" else "network_sim_server"
        self.process = subprocess.Popen(
            [str(Path(cti_path).with_name(name)), *options, "127.0.0.1", str(port)],
            stdout=subprocess.PIPE, text=True)
        line = self.process.stdout.readline()  # listening on 127.0.0.1 port N
        assert line.startswith("listening"), "network_sim_server did not start"
        self.port = int(line.split()[-1])

    def kill(self):
        self.process.kill()
        self.process.wait()
        self.process.stdout.close()


@pytest.fixture(scope="session")
def cti_path():
    """The producer in RGBD_GENTL_CTI, or the most recent one below build*/."""
    configured = os.environ.get("RGBD_GENTL_CTI")
    if configured:
        path = Path(configured)
        assert path.is_file(), f"RGBD_GENTL_CTI does not exist: {path}"
        return str(path.resolve())
    found = sorted(ROOT.glob("build*/**/network_gentl_producer.cti"), key=lambda p: p.stat().st_mtime)
    assert found, "no network_gentl_producer.cti below build*/: build the project first"
    return str(found[-1])


@pytest.fixture(autouse=True)
def no_configured_camera(monkeypatch):
    monkeypatch.delenv("RGBD_GENTL_DEVICES", raising=False)


@pytest.fixture
def open_harvester(cti_path, monkeypatch):
    """Function that opens a Harvester on the given camera addresses."""
    opened = []

    def start(devices=""):
        monkeypatch.setenv("RGBD_GENTL_DEVICES", devices)
        h = Harvester()
        opened.append(h)
        h.add_file(cti_path, check_existence=True, check_validity=True)
        h.update()
        return h

    yield start
    for h in opened:
        h.reset()


@pytest.fixture(scope="session")
def shared_server(cti_path):
    server = SimServer(cti_path)
    yield server
    server.kill()


@pytest.fixture(params=["simulated", "network"])
def backend(request):
    """Every test using it runs in the process and through the network."""
    return request.param


@pytest.fixture
def harvester(backend, open_harvester, request):
    if backend == "simulated":
        return open_harvester()
    return open_harvester(f"127.0.0.1:{request.getfixturevalue('shared_server').port}")


@pytest.fixture
def acquirer(harvester):
    ia = harvester.create(0)
    yield ia
    ia.destroy()
