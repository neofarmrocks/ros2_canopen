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

"""Cia402System boots on vcan with axis_3 absent, and the axis follows commands."""

import importlib
from pathlib import Path
import sys
import unittest

import launch
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
bus = importlib.import_module("cia402_system_harness")

CAN = "vcan_c402_boot"


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus with the axis slave running and no axis_3 slave."""
    axis = bus.FakeSlave(2, CAN)
    nodes = bus.bus_description(CAN)
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
    }


class TestBoot(unittest.TestCase):
    """Boot with a device absent, then motion on the present one."""

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_boot_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the probe node."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_01_absent_axis_3_does_not_stop_the_bus(self) -> None:
        """The axis boots present and armed while axis_3 is simply absent."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_2", "present") is True, 30)
        assert held, f"axis_2 never present: {b.state('axis_2')}"
        assert b.flag("axis_2", "armed") is True
        assert b.flag("axis_3", "present") is False
        assert b.flag("axis_3", "armed") is False
        assert b.wait_for(lambda: b.position("axis_3") is not None, 5)
        assert b.position("axis_3") == pytest.approx(0.0), b.position("axis_3")
        # Not switched on yet: an SDO write goes through (test_03: refused once enabled).
        assert b.sdo_write("axis_2", 0x6081, 0, 1000), "write refused before enable"

    def test_02_axis_reaches_a_commanded_position(self) -> None:
        """A position command moves the axis there (fake slave: 1 unit/s)."""
        b = self.bus
        assert b.enable("axis_2"), f"axis_2 not enabled: {b.state('axis_2')}"
        b.command_position("axis_2_controller", 0.5)
        assert b.wait_for(lambda: b.at("axis_2", 0.5), 10), b.position("axis_2")

    def test_03_sdo_write_refused_while_powered(self) -> None:
        """An enabled drive refuses SDO writes and NMT resets (test_01: accepted before)."""
        b = self.bus
        assert b.flag("axis_2", "enabled") is True, b.state("axis_2")
        assert not b.sdo_write("axis_2", 0x6081, 0, 1000), "write accepted while enabled"
        assert not b.driver_trigger("axis_2", "nmt_reset_node"), "reset accepted"

    def test_04_unplugging_the_axis_disarms_it(
        self,
        axis_slave: "bus.FakeSlave",
    ) -> None:
        """Losing the axis marks it absent and disarmed; the node keeps running."""
        b = self.bus
        axis_slave.unplug()
        held = b.wait_for(lambda: b.flag("axis_2", "present") is False, 3)
        assert held, f"axis_2 still present: {b.state('axis_2')}"
        assert b.flag("axis_2", "armed") is False
