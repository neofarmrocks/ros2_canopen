#    Copyright 2026 Les Fermes Debout
#
#    Licensed under the Apache License, Version 2.0 (the "License");
#    you may not use this file except in compliance with the License.
#    You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#    Unless required by applicable law or agreed to in writing, software
#    distributed under the License is distributed on an "AS IS" BASIS,
#    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#    See the License for the specific language governing permissions and
#    limitations under the License.

"""A mandatory device is booted once it has sent its boot-up message, not before.

The master resets every device when it starts. An SDO sent before the device has
restarted can be answered, or lost: a Bonfiglioli ACU answers the first one, then
restarts, and its boot fails. The device is absent here, so it never sends a
boot-up message: nothing may be sent to it until its driver retries the boot.
"""

import importlib
from pathlib import Path
import socket
import struct
import sys
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
bus = importlib.import_module("cia402_system_harness")

CAN = "vcan_c402_mand"
RESET_ALL = (0x000, bytes([0x82, 0]))
RESET_NODE_2 = (0x000, bytes([0x81, 2]))  # the driver's first retry, after boot_timeout_ms
SDO_REQUEST = 0x602


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus with axis_2 mandatory and absent, recorded from before its start."""
    bus.make_vcan(CAN)
    trace = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    trace.bind((CAN,))
    filters = b"".join(struct.pack("=II", i, socket.CAN_SFF_MASK) for i in (0x000, SDO_REQUEST))
    trace.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
    trace.settimeout(60)
    nodes = bus.bus_description(CAN, {"axis_2": {"mandatory": True}})
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "trace": trace,
    }


class TestMandatory(unittest.TestCase):
    """Boot of a mandatory device."""

    def test_no_sdo_before_the_boot_up(self, trace: socket.socket) -> None:
        """Between the reset of all devices and the first retry, no SDO request."""
        frames = []
        with trace:
            while not frames or frames[-1] != RESET_NODE_2:
                can_id, size, data = struct.unpack("=IB3x8s", trace.recv(16))
                frames.append((can_id, data[:size]))
        assert RESET_ALL in frames, frames
        after = frames[frames.index(RESET_ALL) :]
        assert all(can_id != SDO_REQUEST for can_id, _ in after), after
