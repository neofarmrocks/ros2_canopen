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

"""SyncedMotor402 in profile velocity: follows its command, NaN stops it, re-arm replays nothing.

A controller released while its device stays armed leaves NaN behind: it stops.
"""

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

CAN = "vcan_c402_vel"
PROFILE_VELOCITY = 3


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description() -> tuple[launch.LaunchDescription, dict]:
    """Bus with the axis slave and axis_3 in velocity mode; the tests plug axis_3."""
    axis = bus.FakeSlave(2, CAN)
    nodes = bus.bus_description(
        CAN,
        {"axis_3": {"operation_mode": PROFILE_VELOCITY}},
        config="velocity_controllers.yaml",
        extra=("axis_3_forward_controller",),
        inactive=("axis_3_forward_controller",),
    )
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        "axis_slave": axis,
    }


class TestVelocityDevice(unittest.TestCase):
    """axis_3 driven by a JointGroupVelocityController."""

    slave = None

    @classmethod
    def setUpClass(cls) -> None:
        """Create the probe node."""
        rclpy.init()
        cls.node = rclpy.create_node("cia402_velocity_probe")
        cls.bus = bus.SystemProbe(cls.node)

    @classmethod
    def tearDownClass(cls) -> None:
        """Unplug axis_3, destroy the probe node."""
        if cls.slave is not None:
            cls.slave.unplug()
        cls.node.destroy_node()
        rclpy.shutdown()

    def axis_3_at(self, value: float) -> bool:
        """Whether axis_3's velocity reads value (± 0.01)."""
        velocity = self.bus.velocity("axis_3")
        return velocity is not None and abs(velocity - value) < 0.01

    def plug_and_enable(self) -> None:
        """Plug the axis_3 slave, then re-arm and enable it in velocity mode."""
        b = self.bus
        TestVelocityDevice.slave = bus.FakeSlave(3, CAN)
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 15)
        assert held, f"axis_3 never present: {b.state('axis_3')}"
        assert b.enable("axis_3", "velocity_mode"), b.state("axis_3")

    def test_01_controllers_active(self) -> None:
        """Baseline: controllers active, axis present."""
        b = self.bus
        assert b.wait_active(
            bus.CONTROLLERS, 60, inactive=("axis_3_forward_controller",)
        ), "controllers not active"
        held = b.wait_for(lambda: b.flag("axis_2", "present") is True, 30)
        assert held, f"axis_2 never present: {b.state('axis_2')}"

    def test_02_velocity_follows_command(self) -> None:
        """An enabled velocity device runs at the commanded velocity."""
        b = self.bus
        self.plug_and_enable()
        b.command_position("axis_3_controller", 0.78)
        assert b.wait_for(lambda: self.axis_3_at(0.78), 1.0), b.velocity("axis_3")

    def test_03_zero_command_stops(self) -> None:
        """A 0 command stops the device; a NaN message never reaches it.

        The Kilted forward controllers drop non-finite messages, so stopping
        takes a 0. NaN = stop covers the interface's own NaN (activation,
        disarm): test_04, test_05 and Cia402.VelocityNoTargetIsZero.
        """
        b = self.bus
        b.command_position("axis_3_controller", 0.78)
        assert b.wait_for(lambda: self.axis_3_at(0.78), 1.0), b.velocity("axis_3")
        b.command_position("axis_3_controller", float("nan"))
        assert b.holds(lambda: self.axis_3_at(0.78), 0.3), b.velocity("axis_3")
        b.command_position("axis_3_controller", 0.0)
        assert b.wait_for(lambda: self.axis_3_at(0.0), 0.2), b.velocity("axis_3")

    def test_04_rearm_does_not_replay_velocity(self) -> None:
        """Deactivate, re-plug, activate, re-arm: the velocity before the loss never comes back."""
        b = self.bus
        b.command_position("axis_3_controller", 0.78)
        assert b.wait_for(lambda: self.axis_3_at(0.78), 1.0), b.velocity("axis_3")
        self.slave.unplug()
        held = b.wait_for(lambda: b.flag("axis_3", "present") is False, 3)
        assert held, f"axis_3 still present: {b.state('axis_3')}"
        assert b.switch([], ["axis_3_controller"]), "deactivate failed"
        TestVelocityDevice.slave = bus.FakeSlave(3, CAN)
        held = b.wait_for(lambda: b.flag("axis_3", "present") is True, 15)
        assert held, f"axis_3 never back: {b.state('axis_3')}"
        assert b.switch(["axis_3_controller"], []), "activate failed"
        assert b.enable("axis_3", "velocity_mode"), b.state("axis_3")
        assert b.holds(lambda: self.axis_3_at(0.0), 2.0), b.velocity("axis_3")

    def test_05_deactivated_controller_stops_the_device(self) -> None:
        """A controller deactivated while its device stays armed: the device stops.

        The stock velocity controller writes 0 itself; a forward controller
        leaves its last command, which Cia402System replaces with NaN (stop).
        """
        b = self.bus
        for controller in ("axis_3_controller", "axis_3_forward_controller"):
            if controller == "axis_3_forward_controller":
                assert b.switch([controller], []), "activate failed"
            b.command_position(controller, 0.78)
            assert b.wait_for(lambda: self.axis_3_at(0.78), 1.0), b.velocity("axis_3")
            assert b.switch([], [controller]), "deactivate failed"
            held = b.wait_for(lambda: self.axis_3_at(0.0), 0.2)
            assert held, (controller, b.velocity("axis_3"))
            assert b.flag("axis_3", "armed") is True, b.state("axis_3")
