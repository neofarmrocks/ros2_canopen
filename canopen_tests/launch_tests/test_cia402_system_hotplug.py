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

"""Hotplug on Cia402System: late boot, unplug, re-plug, and the disarm latch."""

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

CAN = "vcan_c402_plug"


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus with the axis slave; the tests plug the axis_3 slave."""
    axis = bus.FakeSlave(2, CAN)
    nodes = bus.bus_description(CAN)
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
    }


class TestHotplug(unittest.TestCase):
    """One axis_3 session, unplug, a second session; the axis must not notice."""

    slave = None

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_hotplug_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Unplug axis_3 if a test left it in, destroy the probe node."""
        if cls.slave is not None:
            cls.slave.unplug()
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_01_axis_2_up_axis_3_absent(self) -> None:
        """Baseline: controllers active, axis enabled, axis_3 absent."""
        b = self.bus
        assert b.wait_active(bus.CONTROLLERS, 60), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_2", "present") is True, 30)
        assert held, f"axis_2 never present: {b.state('axis_2')}"
        assert b.enable("axis_2"), f"axis_2 not enabled: {b.state('axis_2')}"
        assert b.flag("axis_3", "present") is False

    def test_02_late_axis_3_is_present_but_disarmed(self) -> None:
        """axis_3 booting after the master is present and disarmed."""
        b = self.bus
        TestHotplug.slave = bus.FakeSlave(3, CAN)
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 15)
        assert held, f"axis_3 never present: {b.state('axis_3')}"
        assert b.flag("axis_3", "armed") is False

    def test_03_disarmed_axis_3_ignores_commands(self) -> None:
        """Neither init nor a position command reaches a disarmed device."""
        b = self.bus
        assert not b.trigger("axis_3", "init"), "init enabled a disarmed axis_3"
        b.command_position("axis_3_controller", 0.3)
        assert b.holds(lambda: b.at("axis_3", 0.0), 2.0), b.position("axis_3")

    def test_04_rearm_applies_the_command(self) -> None:
        """Re-arm and enable: axis_3 then moves to the held command."""
        b = self.bus
        assert b.enable("axis_3"), f"axis_3 not enabled: {b.state('axis_3')}"
        assert b.flag("axis_3", "armed") is True
        assert b.wait_for(lambda: b.at("axis_3", 0.3), 10), b.position("axis_3")

    def test_05_unplug_disarms_within_the_heartbeat_window(self) -> None:
        """Killing axis_3 marks it absent and disarmed; the axis stays armed."""
        b = self.bus
        self.slave.unplug()
        held = b.wait_for(lambda: b.flag("axis_3", "present") is False, 3)
        assert held, f"axis_3 still present: {b.state('axis_3')}"
        assert b.flag("axis_3", "armed") is False
        assert b.flag("axis_2", "armed") is True

    def test_06_replug_stays_disarmed_and_does_not_replay(self) -> None:
        """The re-booted axis_3 (back at 0) is not driven to the controller's 0.6."""
        b = self.bus
        b.command_position("axis_3_controller", 0.6)
        TestHotplug.slave = bus.FakeSlave(3, CAN)
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 15)
        assert held, f"axis_3 never back: {b.state('axis_3')}"
        assert b.flag("axis_3", "armed") is False
        assert b.holds(lambda: b.at("axis_3", 0.0), 2.0), b.position("axis_3")

    def test_07_rearm_after_replug_applies_the_current_command(self) -> None:
        """After re-arm axis_3 follows the controller again."""
        b = self.bus
        assert b.enable("axis_3"), f"axis_3 not enabled: {b.state('axis_3')}"
        assert b.wait_for(lambda: b.at("axis_3", 0.6), 10), b.position("axis_3")
        assert b.flag("axis_2", "armed") is True
