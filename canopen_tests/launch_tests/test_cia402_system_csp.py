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

"""SyncedMotor402 in cyclic synchronous position: mode 8, a target every SYNC, capped.

The canopen_fake_slaves CSP loop does not move (integer metres, 0x607D
limits at 0), so the test reads what the bus sends on the CAN instead of
the slave's position.
"""

import importlib
import itertools
from pathlib import Path
import socket
import struct
import sys
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
bus = importlib.import_module("cia402_system_harness")

CAN = "vcan_c402_csp"
CYCLIC_POSITION = 8
NODE = 3
RPDO1 = 0x200 + NODE  # controlword, modes of operation
RPDO2 = 0x300 + NODE  # target position, target velocity
# 0.5 m/s at 1000 counts/m and a 10 ms SYNC: 5 counts per SYNC.
MAX_STEP = 5


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus with the axis slave and axis_3 in csp mode, both present at boot."""
    axis = bus.FakeSlave(2, CAN)
    axis_3 = bus.FakeSlave(NODE, CAN)
    nodes = bus.bus_description(
        CAN,
        {
            "axis_3": {
                "arm_on_first_boot": True,
                "operation_mode": CYCLIC_POSITION,
                "max_step": MAX_STEP,
            },
        },
    )
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
        "axis_3_slave": axis_3,
    }


def rpdo_frames(duration: float) -> list[tuple[int, bytes]]:
    """(COB-ID, data) of axis_3's RPDO1 and RPDO2 frames seen for duration seconds."""
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
        s.setsockopt(
            socket.SOL_CAN_RAW,
            socket.CAN_RAW_FILTER,
            struct.pack("=IIII", RPDO1, 0x7FF, RPDO2, 0x7FF),
        )
        s.bind((CAN,))
        s.settimeout(0.1)
        frames = []
        end = time.monotonic() + duration
        while time.monotonic() < end:
            try:
                cob_id, dlc, data = struct.unpack("=IB3x8s", s.recv(16))
            except TimeoutError:
                continue
            frames.append((cob_id, data[:dlc]))
        return frames


def targets(frames: list[tuple[int, bytes]]) -> list[int]:
    """Return the 0x607A values of the RPDO2 frames, in order."""
    return [struct.unpack_from("<i", d)[0] for c, d in frames if c == RPDO2]


class TestCspDevice(unittest.TestCase):
    """axis_3 in mode csp, driven by a forward position controller."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_csp_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_01_enabled_in_mode_8(self) -> None:
        """Init enables the device in its configured mode, no mode switch needed."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 30)
        assert held, f"axis_3 never present: {b.state('axis_3')}"
        assert b.enable("axis_3", "cyclic_position_mode"), b.state("axis_3")

    def test_02_streams_the_target_every_sync(self) -> None:
        """Every SYNC carries 0x000F, mode 8 and the held target, no set-point bit."""
        frames = rpdo_frames(0.5)
        rpdo1 = [d for c, d in frames if c == RPDO1]
        assert len(rpdo1) >= 40, len(rpdo1)  # 50 SYNC in 0.5 s
        assert {struct.unpack_from("<Hb", d) for d in rpdo1} == {
            (0x000F, CYCLIC_POSITION),
        }, rpdo1[:5]
        assert len(set(targets(frames))) == 1, targets(frames)[:5]

    def test_03_step_limited_to_max_step(self) -> None:
        """A 0.5 m jump reaches the drive as a 5-count-per-SYNC ramp to 500."""
        start = targets(rpdo_frames(0.1))[-1]
        self.bus.command_position("axis_3_controller", start / 1000 + 0.5)
        sent = targets(rpdo_frames(1.5))
        steps = [b - a for a, b in itertools.pairwise(sent)]
        assert max(steps) == MAX_STEP, steps
        assert min(steps) >= 0, steps
        assert sent[-1] == start + 500, (start, sent[-5:])
