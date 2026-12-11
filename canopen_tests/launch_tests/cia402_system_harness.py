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

"""Launch and probe helpers for the Cia402System launch tests.

Two CiA 402 fake slaves on a vcan interface (axis_2 always there, axis_3
plugged by the tests), canopen_ros2_control/Cia402System over them, one
forward position controller and one Cia402DeviceController per joint.
The vcan interface is created by the test: it needs CAP_NET_ADMIN.
"""

import atexit
from collections.abc import Callable
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from canopen_interfaces.srv import COTargetDouble
from controller_manager_msgs.srv import ListControllers, SwitchController
from control_msgs.msg import DynamicJointState
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import rclpy
from rclpy.client import Client
from rclpy.node import Node as RclpyNode
from rclpy.publisher import Publisher
import rclpy.task
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
import yaml

CONFIG_DIR = Path(__file__).resolve().parent.parent / "config" / "cia402_system_tests"
FAKE_SLAVE_CONFIG = Path(get_package_share_directory("canopen_fake_slaves")) / "config"
JOINTS = ("axis_2", "axis_3")
# Motor402 (polled, the upstream default) or SyncedMotor402 (synced): CMake
# registers a test once per engine it runs on.
ENGINE = os.environ.get("CIA402_ENGINE", "polled")
CONTROLLERS = [
    "joint_state_broadcaster",
    "axis_2_controller",
    "axis_3_controller",
    "axis_2_device",
    "axis_3_device",
]


def make_vcan(name: str) -> None:
    """Create and raise a vcan interface in this network namespace (idempotent)."""
    subprocess.run(
        ["ip", "link", "add", "dev", name, "type", "vcan"], capture_output=True, check=False
    )
    subprocess.run(["ip", "link", "set", "up", name], check=True)


def generate_dcf(bus_yml: Path, nodes: dict[str, dict] | None = None) -> Path:
    """Expand bus_yml with cogen and dcfgen into a fresh directory; return it.

    nodes: entries merged into bus_yml's nodes, e.g. {"axis_3": {"boot": false}}.
    """
    out = Path(tempfile.mkdtemp(prefix="cia402_system_dcf_"))
    # The drivers read their EDS from dcf_path: the dictionary goes there.
    shutil.copy(FAKE_SLAVE_CONFIG / "cia402_slave.eds", out)
    config = yaml.safe_load(
        bus_yml.read_text(encoding="utf-8")
        .replace("@BUS_CONFIG_PATH@", str(out))
        .replace("@CIA402_ENGINE@", ENGINE)
    )
    for name, entries in (nodes or {}).items():
        config["nodes"][name].update(entries)
    (out / "bus.in.yml").write_text(yaml.safe_dump(config), encoding="utf-8")
    subprocess.run(
        [
            "cogen",
            "--input-file",
            str(out / "bus.in.yml"),
            "--output-file",
            str(out / "bus.yml"),
        ],
        check=True,
    )
    subprocess.run(
        ["dcfgen", "-v", "-d", str(out), "-rS", str(out / "bus.yml")], check=True, cwd=out
    )
    return out


def system_urdf(can: str, dcf_dir: Path, joint_params: dict[str, dict] | None = None) -> str:
    """axis_2 and axis_3, prismatic, on canopen_ros2_control/Cia402System.

    joint_params: extra <param> per joint, e.g. {"axis_3": {"velocity_mode": 3}}.
    """
    params = joint_params or {}
    master_bin = dcf_dir / "master.bin"
    links = "".join(
        f'<link name="{n}_link"/><joint name="{n}" type="prismatic"><parent link="base_link"/>'
        f'<child link="{n}_link"/><axis xyz="1 0 0"/>'
        '<limit lower="-10" upper="10" effort="10" velocity="10"/></joint>'
        for n in JOINTS
    )
    joints = "".join(
        f'<joint name="{n}"><param name="node_id">{n[-1]}</param>'
        + "".join(f'<param name="{k}">{v}</param>' for k, v in params.get(n, {}).items())
        + "</joint>"
        for n in JOINTS
    )
    return "".join(
        (
            '<?xml version="1.0"?><robot name="cia402_system"><link name="base_link"/>',
            links,
            '<ros2_control name="cia402_system" type="system"><hardware>',
            "<plugin>canopen_ros2_control/Cia402System</plugin>",
            f'<param name="bus_config">{dcf_dir / "bus.yml"}</param>',
            f'<param name="master_config">{dcf_dir / "master.dcf"}</param>',
            f'<param name="can_interface_name">{can}</param>',
            f'<param name="master_bin">{master_bin if master_bin.exists() else ""}</param>',
            f"</hardware>{joints}</ros2_control></robot>",
        )
    )


def bus_description(
    can: str,
    nodes: dict[str, dict] | None = None,
    joint_params: dict[str, dict] | None = None,
    config: str = "controllers.yaml",
    extra: tuple[str, ...] = (),
    inactive: tuple[str, ...] = (),
) -> list[Node]:
    """Vcan up, DCF generated, then robot_state_publisher, ros2_control_node, spawners.

    nodes: as generate_dcf; joint_params: as system_urdf; config: the
    controller_manager file in this package's test config; extra: controllers
    spawned besides CONTROLLERS; those in inactive are only loaded and configured.
    """
    make_vcan(can)
    dcf = generate_dcf(CONFIG_DIR / "bus.yml", nodes)
    urdf = system_urdf(can, dcf, joint_params)
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[str(CONFIG_DIR / config)],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
        ),
        *[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    name,
                    "--controller-manager",
                    "/controller_manager",
                    *(["--inactive"] if name in inactive else []),
                ],
            )
            for name in (*CONTROLLERS, *extra)
        ],
    ]


class FakeSlave:
    """A canopen_fake_slaves CiA 402 slave in its own session: unplug kills the group."""

    def __init__(
        self, node_id: int, can: str, executable: str = "", params: dict | None = None
    ) -> None:
        """Start the slave; it boots about 1 s later.

        executable: a canopen_fake_slaves slave other than cia402_slave_node,
        e.g. home_in_place_slave_node; params: its launch arguments, e.g.
        {"fault_code": 0x8100}.
        """
        self.name = f"fake_slave_{node_id}_{can}"
        self._proc = subprocess.Popen(
            [
                "ros2",
                "launch",
                "canopen_fake_slaves",
                "cia402_slave.launch.py",
                f"node_id:={node_id}",
                f"node_name:={self.name}",
                f"can_interface_name:={can}",
                *([f"executable:={executable}"] if executable else []),
                *(f"{k}:={str(v).lower()}" for k, v in (params or {}).items()),
            ],
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        atexit.register(self.unplug)

    def unplug(self) -> None:
        """Kill the slave's process group, like cutting its power."""
        if self._proc.poll() is None:
            os.killpg(self._proc.pid, signal.SIGKILL)
            self._proc.wait(timeout=10)


class SystemProbe:
    """Test-side view of Cia402System: joint states, commands, device services."""

    def __init__(self, node: RclpyNode) -> None:
        """Subscribe to the joint states and create the command publishers."""
        self.node = node
        self._states: dict[str, dict[str, float]] = {}
        self._positions: dict[str, float] = {}
        node.create_subscription(DynamicJointState, "/dynamic_joint_states", self._on_dynamic, 10)
        node.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self._velocities: dict[str, float] = {}
        self._cmd: dict[str, Publisher] = {}
        self._home_clients: dict[str, Client] = {}

    def _on_dynamic(self, msg: DynamicJointState) -> None:
        for joint, values in zip(msg.joint_names, msg.interface_values, strict=True):
            self._states[joint] = dict(zip(values.interface_names, values.values, strict=True))

    def _on_joints(self, msg: JointState) -> None:
        self._positions.update(zip(msg.name, msg.position, strict=True))
        # velocity may be empty (sensor_msgs/JointState allows it).
        self._velocities.update(zip(msg.name, msg.velocity, strict=False))

    def state(self, joint: str) -> dict[str, float]:
        """Every state interface value last seen for joint (for failure messages)."""
        return dict(self._states.get(joint, {}))

    def flag(self, joint: str, interface: str) -> bool | None:
        """Whether joint/interface is set (> 0.5); None before the first message."""
        value = self._states.get(joint, {}).get(interface)
        return None if value is None else value > 0.5

    def position(self, joint: str) -> float | None:
        """Last position seen on /joint_states."""
        return self._positions.get(joint)

    def velocity(self, joint: str) -> float | None:
        """Last velocity seen on /joint_states."""
        return self._velocities.get(joint)

    def at(self, joint: str, value: float) -> bool:
        """Whether joint reads value (+/- 0.01)."""
        position = self.position(joint)
        return position is not None and abs(position - value) < 0.01

    def wait_for(self, pred: Callable[[], bool], timeout: float) -> bool:
        """Spin until pred() holds or timeout seconds pass; return whether it held."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if pred():
                return True
        return False

    def holds(self, pred: Callable[[], bool], duration: float) -> bool:
        """Spin for duration seconds; return whether pred() held throughout."""
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if not pred():
                return False
        return True

    def wait_active(
        self, controllers: list[str], timeout: float, inactive: tuple[str, ...] = ()
    ) -> bool:
        """Spin until every named controller is active and those in inactive configured.

        A controller spawned with --inactive is configured after the others on a busy
        host: a test switching to it must wait for it too.
        """
        client = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline:
                if client.wait_for_service(timeout_sec=0.5):
                    future = client.call_async(ListControllers.Request())
                    rclpy.spin_until_future_complete(self.node, future, timeout_sec=2)
                    result = future.result()
                    active = {
                        c.name
                        for c in (result.controller if result else [])
                        if c.state == "active"
                    }
                    configured = {
                        c.name
                        for c in (result.controller if result else [])
                        if c.state in ("inactive", "active")
                    }
                    if set(controllers) <= active and set(inactive) <= configured:
                        return True
                self.holds(lambda: True, 0.2)
            return False
        finally:
            self.node.destroy_client(client)

    def switch(self, activate: list[str], deactivate: list[str]) -> bool:
        """STRICT switch_controller; return whether the manager reports ok."""
        client = self.node.create_client(SwitchController, "/controller_manager/switch_controller")
        try:
            if not client.wait_for_service(timeout_sec=5):
                return False
            request = SwitchController.Request(
                activate_controllers=activate,
                deactivate_controllers=deactivate,
                strictness=SwitchController.Request.STRICT,
                activate_asap=True,
            )
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
            result = future.result()
            return bool(result and result.ok)
        finally:
            self.node.destroy_client(client)

    def command_position(self, controller: str, value: float) -> None:
        """Send a command to a forward controller, once it subscribes.

        Sent for 0.3 s, not once: under DDS the publisher can see the
        subscription before the subscription sees the publisher, and a lone
        message is lost. A forward controller holds its last command, so the
        repeats change nothing.
        """
        publisher = self._cmd.get(controller)
        if publisher is None:
            publisher = self.node.create_publisher(
                Float64MultiArray, f"/{controller}/commands", 10
            )
            self._cmd[controller] = publisher
        self.wait_for(lambda: publisher.get_subscription_count() > 0, 5)
        msg = Float64MultiArray(data=[value])
        deadline = time.monotonic() + 0.3
        while time.monotonic() < deadline:
            publisher.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def trigger(self, joint: str, service: str, timeout: float = 20) -> bool:
        """Call /<joint>_device/<service> (Cia402DeviceController); return success."""
        client = self.node.create_client(Trigger, f"/{joint}_device/{service}")
        try:
            if not client.wait_for_service(timeout_sec=5):
                return False
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
            result = future.result()
            return bool(result and result.success)
        finally:
            self.node.destroy_client(client)

    def home_async(self, joint: str, offset: float) -> rclpy.task.Future:
        """Call /<joint>_device/home (COTargetDouble) without waiting for the answer."""
        client = self._home_clients.get(joint)
        if client is None:
            client = self.node.create_client(COTargetDouble, f"/{joint}_device/home")
            self._home_clients[joint] = client
        assert client.wait_for_service(timeout_sec=5), f"no {joint}_device/home"
        return client.call_async(COTargetDouble.Request(target=offset))

    def home(self, joint: str, offset: float, timeout: float = 20) -> bool:
        """Home joint on its current position to read offset; return success."""
        future = self.home_async(joint, offset)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        result = future.result()
        assert result is not None, f"no answer from {joint}_device/home"
        return bool(result.success)

    def enable(self, joint: str, mode: str = "position_mode") -> bool:
        """Re-arm, init (enable), then the mode."""
        return all(self.trigger(joint, s) for s in ("rearm", "init", mode))
