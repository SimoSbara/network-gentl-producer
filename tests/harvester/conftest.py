# SPDX-License-Identifier: Apache-2.0
import os
from pathlib import Path

import pytest
from harvesters.core import Harvester

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="session")
def cti_path():
    """The producer in RGBD_GENTL_CTI, or the most recent one below build*/."""
    configured = os.environ.get("RGBD_GENTL_CTI")
    if configured:
        path = Path(configured)
        assert path.is_file(), f"RGBD_GENTL_CTI does not exist: {path}"
        return str(path.resolve())
    found = sorted(ROOT.glob("build*/**/rgbd_gentl_producer.cti"), key=lambda p: p.stat().st_mtime)
    assert found, "no rgbd_gentl_producer.cti below build*/: build the project first"
    return str(found[-1])


@pytest.fixture
def harvester(cti_path):
    h = Harvester()
    h.add_file(cti_path, check_existence=True, check_validity=True)
    h.update()
    yield h
    h.reset()


@pytest.fixture
def acquirer(harvester):
    ia = harvester.create(0)
    yield ia
    ia.destroy()
