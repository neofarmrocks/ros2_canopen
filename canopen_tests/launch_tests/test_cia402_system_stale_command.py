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

"""A reset controller must not replay, through Cia402System, the command it left."""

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

CAN = "vcan_c402_stale"


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus with the axis slave; the tests plug the axis_3 slave."""
    axis = bus.FakeSlave(2, CAN)
    nodes = bus.bus_description(CAN)
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
    }


class TestStaleCommand(unittest.TestCase):
    """A controller's reset across a device loss: deactivate, re-plug, activate, re-arm."""

    slave = None

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_stale_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Unplug axis_3, destroy the probe node."""
        if cls.slave is not None:
            cls.slave.unplug()
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_01_controllers_active(self) -> None:
        """Baseline: controllers active, axis present."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_2", "present") is True, 30)
        assert held, f"axis_2 never present: {b.state('axis_2')}"

    def test_02_armed_axis_3_follows_a_command(self) -> None:
        """A plugged and re-armed axis_3 moves to the command."""
        b = self.bus
        TestStaleCommand.slave = bus.FakeSlave(3, CAN)
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 15)
        assert held, f"axis_3 never present: {b.state('axis_3')}"
        assert b.enable("axis_3"), f"axis_3 not enabled: {b.state('axis_3')}"
        b.command_position("axis_3_controller", 0.6)
        assert b.wait_for(lambda: b.at("axis_3", 0.6), 10), b.position("axis_3")

    def test_03_reset_controller_does_not_replay_after_replug(self) -> None:
        """Deactivated during the loss, activated before re-arm: axis_3 stays put."""
        b = self.bus
        self.slave.unplug()
        held = b.wait_for(lambda: b.flag("axis_3", "present") is False, 3)
        assert held, f"axis_3 still present: {b.state('axis_3')}"
        assert b.switch([], ["axis_3_controller"]), "deactivate failed"
        TestStaleCommand.slave = bus.FakeSlave(3, CAN)
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 15)
        assert held, f"axis_3 never back: {b.state('axis_3')}"
        assert b.switch(["axis_3_controller"], []), "activate failed"
        assert b.enable("axis_3"), f"axis_3 not enabled: {b.state('axis_3')}"
        assert b.flag("axis_3", "armed") is True
        assert b.holds(lambda: b.at("axis_3", 0.0), 2.0), b.position("axis_3")

    def test_04_reset_controller_takes_a_new_command(self) -> None:
        """After the reset the controller drives axis_3 again."""
        b = self.bus
        b.command_position("axis_3_controller", 0.3)
        assert b.wait_for(lambda: b.at("axis_3", 0.3), 10), b.position("axis_3")
