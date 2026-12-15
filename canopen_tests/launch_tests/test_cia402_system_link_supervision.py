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

"""Link supervision in Cia402System: a device whose PDOs stop while its heartbeat holds.

axis_2 is put in NMT Stopped: its heartbeat goes on, its PDOs stop, and the bus
must drop it within the 0.5 s PDO timeout, then reset its communication to get
it back, disarmed until re-armed. Last, its link is lost and it comes back in
Pre-operational, as a drive that lost the master's heartbeat meanwhile does.
"""

import importlib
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

CAN = "vcan_c402_safe"
NMT_STOP = 0x02
NMT_RESET_COMM = 0x82
PREOP = 0x7F  # heartbeat state


def nmt(command: int, node_id: int) -> None:
    """Send one NMT command frame on the test bus."""
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
        s.bind((CAN,))
        s.send(struct.pack("=IB3x8s", 0x000, 2, bytes([command, node_id])))


def reset_after_preop_heartbeats(node_id: int, timeout: float) -> bool:
    """Send node_id's heartbeats in Pre-operational; whether the bus resets its communication."""
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as s:
        s.bind((CAN,))
        nmt_only = struct.pack("=II", 0x000, socket.CAN_SFF_MASK)
        s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, nmt_only)
        s.settimeout(0.1)  # the heartbeat period
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            s.send(struct.pack("=IB3x8s", 0x700 + node_id, 1, bytes([PREOP])))
            try:
                frame = s.recv(16)
            except TimeoutError:
                continue
            if frame[8:10] == bytes([NMT_RESET_COMM, node_id]):
                return True
    return False


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus with the axis slave."""
    axis = bus.FakeSlave(2, CAN)
    nodes = bus.bus_description(CAN)
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
    }


class TestLinkSupervision(unittest.TestCase):
    """PDO freshness and communication recovery on axis_2."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_safety_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_01_axis_up(self) -> None:
        """Baseline: controllers active, axis present and enabled."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_2", "present") is True, 30)
        assert held, f"axis_2 never present: {b.state('axis_2')}"
        assert b.enable("axis_2"), b.state("axis_2")

    def test_02_stopped_pdos_drop_the_axis(self) -> None:
        """NMT Stopped: heartbeat on, PDOs off; absent and disarmed within the timeout."""
        b = self.bus
        nmt(NMT_STOP, 2)
        held = b.wait_for(lambda: b.flag("axis_2", "present") is False, 2)
        assert held, f"axis_2 still present: {b.state('axis_2')}"
        assert b.flag("axis_2", "armed") is False

    def test_03_recovered_axis_stays_disarmed_until_rearm(self) -> None:
        """The bus resets its communication: present again, disarmed; re-arm and init enable it."""
        b = self.bus
        held = b.wait_for(lambda: b.flag("axis_2", "present") is True, 5)
        assert held, f"axis_2 never back: {b.state('axis_2')}"
        disarmed = b.holds(lambda: b.flag("axis_2", "armed") is False, 1.0)
        assert disarmed, b.state("axis_2")
        assert b.enable("axis_2"), b.state("axis_2")
        b.command_position("axis_2_controller", 0.3)
        assert b.wait_for(lambda: b.at("axis_2", 0.3), 10), b.position("axis_2")

    def test_04_axis_back_in_preop_after_a_link_loss_is_reset(
        self,
        axis_slave: "bus.FakeSlave",
    ) -> None:
        """Heartbeat lost, then back in Pre-operational with no PDO: communication reset."""
        b = self.bus
        axis_slave.unplug()
        held = b.wait_for(lambda: b.flag("axis_2", "present") is False, 2)
        assert held, f"axis_2 still present: {b.state('axis_2')}"
        # The device's part is played here: a slave would send PDOs before it leaves Operational.
        assert reset_after_preop_heartbeats(2, 2.0), "communication never reset"
