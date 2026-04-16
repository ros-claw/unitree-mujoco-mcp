"""
Unitree MuJoCo MCP Server

MuJoCo-based simulation MCP Server for Unitree robots.
Supports: G1, Go2, Go2w, H1, H2, B2, B2w, A2, R1

Part of the ROSClaw Embodied Intelligence Operating System.

SDK Information:
    Name: unitree_mujoco
    Version: 1.0.0+
    Simulator: MuJoCo (https://mujoco.org/)
    Based on: https://github.com/unitreerobotics/unitree_mujoco
    Documentation: https://mujoco.readthedocs.io/
    License: BSD-3-Clause

Supported Robots:
    - G1: Humanoid (23/43 DOF)
    - Go2/Go2w: Quadruped (12 DOF)
    - H1/H2: Humanoid (20 DOF)
    - B2/B2w: Quadruped (12 DOF)
    - A2: Quadruped (12 DOF)
    - R1: Wheeled robot

Generated: 2026-04-15
"""

import asyncio
import threading
import time
import json
import os
from typing import Optional, Dict, Any, List, Tuple
from dataclasses import dataclass, field
from collections import deque

import numpy as np

# MCP
from mcp.server.fastmcp import FastMCP

# MuJoCo
import mujoco
import mujoco.viewer

# Robot configurations
from robot_configs import (
    RobotConfig,
    get_robot_config,
    list_supported_robots,
    ROBOT_CONFIGS,
)

# SDK Metadata
SDK_METADATA = {
    "name": "unitree_mujoco",
    "version": "1.0.0+",
    "simulator": "MuJoCo",
    "simulator_url": "https://mujoco.org/",
    "source_url": "https://github.com/unitreerobotics/unitree_mujoco",
    "doc_url": "https://mujoco.readthedocs.io/",
    "license": "BSD-3-Clause",
    "supported_robots": list(ROBOT_CONFIGS.keys()),
    "generated_at": "2026-04-15",
}

# Initialize MCP Server
mcp = FastMCP("unitree-mujoco")


@dataclass
class SimState:
    """Simulation state data"""
    timestamp: float
    robot_id: str
    sim_time: float
    step_count: int

    # Joint states (radians)
    joint_positions: Dict[str, float] = field(default_factory=dict)
    joint_velocities: Dict[str, float] = field(default_factory=dict)
    joint_torques: Dict[str, float] = field(default_factory=dict)

    # Body state
    body_position: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    body_velocity: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    # IMU data
    imu_quaternion: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    imu_gyroscope: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    imu_accelerometer: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class StateBuffer:
    """Thread-safe state buffer for simulation data"""
    max_size: int = 100
    _buffer: deque = field(default_factory=lambda: deque(maxlen=100))
    _lock: threading.Lock = field(default_factory=threading.Lock)

    def append(self, state: SimState):
        with self._lock:
            self._buffer.append(state)

    def get_latest(self) -> Optional[SimState]:
        with self._lock:
            return self._buffer[-1] if self._buffer else None

    def get_history(self, n: int = 10) -> List[SimState]:
        with self._lock:
            return list(self._buffer)[-n:]


class UnitreeMuJoCoSim:
    """
    Unitree MuJoCo Simulation Bridge

    Manages MuJoCo simulation for Unitree robots including:
    - Loading MJCF robot models
    - Running physics simulation
    - Exposing state data
    - Applying control commands
    """

    def __init__(
        self,
        robot_id: str,
        mjcf_path: Optional[str] = None,
        render: bool = True,
        headless: bool = False,
    ):
        self.robot_id = robot_id
        self.config = get_robot_config(robot_id)
        if self.config is None:
            raise ValueError(f"Unknown robot ID: {robot_id}")

        self.render = render and not headless
        self.headless = headless
        self.running = False
        self.paused = False

        # MuJoCo objects
        self.mj_model: Optional[mujoco.MjModel] = None
        self.mj_data: Optional[mujoco.MjData] = None
        self.viewer: Optional[Any] = None

        # Simulation thread
        self._sim_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

        # State buffer
        self.state_buffer = StateBuffer(max_size=1000)

        # Control input
        self._ctrl_targets: np.ndarray = np.zeros(self.config.dof)
        self._ctrl_lock = threading.Lock()

        # MJCF path resolution
        self.mjcf_path = mjcf_path or self._resolve_mjcf_path()

    def _resolve_mjcf_path(self) -> str:
        """Resolve MJCF file path"""
        # Try relative to unitree_mujoco repo
        paths_to_try = [
            f"/root/workspace/rosclaw/unitree_mujoco/{self.config.mjcf_path}",
            f"./unitree_mujoco/{self.config.mjcf_path}",
            f"../unitree_mujoco/{self.config.mjcf_path}",
            self.config.mjcf_path,
        ]

        for path in paths_to_try:
            if os.path.exists(path):
                return path

        # Return default if not found
        return self.config.mjcf_path

    def load_model(self) -> bool:
        """Load MuJoCo model from MJCF"""
        try:
            if not os.path.exists(self.mjcf_path):
                print(f"Error: MJCF file not found: {self.mjcf_path}")
                return False

            self.mj_model = mujoco.MjModel.from_xml_path(self.mjcf_path)
            self.mj_data = mujoco.MjData(self.mj_model)

            # Set timestep from config
            self.mj_model.opt.timestep = self.config.timestep

            print(f"✓ Loaded {self.config.name} model from {self.mjcf_path}")
            print(f"  - DOF: {self.config.dof}")
            print(f"  - Timestep: {self.mj_model.opt.timestep}s")
            print(f"  - Joints: {self.mj_model.njnt}")
            print(f"  - Actuators: {self.mj_model.nu}")

            return True

        except Exception as e:
            print(f"Error loading model: {e}")
            return False

    def start(self) -> bool:
        """Start simulation"""
        if self.mj_model is None:
            if not self.load_model():
                return False

        try:
            self.running = True
            self._stop_event.clear()

            # Launch viewer if rendering enabled
            if self.render:
                self.viewer = mujoco.viewer.launch_passive(
                    self.mj_model, self.mj_data
                )
                print(f"✓ Started MuJoCo viewer for {self.config.name}")

            # Start simulation thread
            self._sim_thread = threading.Thread(
                target=self._simulation_loop,
                name=f"{self.robot_id.upper()}Sim",
                daemon=True,
            )
            self._sim_thread.start()

            print(f"✓ Simulation started for {self.config.name}")
            return True

        except Exception as e:
            print(f"Error starting simulation: {e}")
            return False

    def stop(self):
        """Stop simulation"""
        self._stop_event.set()
        self.running = False

        if self._sim_thread and self._sim_thread.is_alive():
            self._sim_thread.join(timeout=2.0)

        if self.viewer:
            self.viewer.close()
            self.viewer = None

        print(f"✓ Simulation stopped for {self.config.name}")

    def _simulation_loop(self):
        """Main simulation loop"""
        print(f"{self.config.name} simulation loop started")

        while not self._stop_event.is_set():
            try:
                step_start = time.perf_counter()

                if not self.paused:
                    # Apply control targets
                    with self._ctrl_lock:
                        if self.mj_model.nu >= len(self._ctrl_targets):
                            self.mj_data.ctrl[: len(self._ctrl_targets)] = (
                                self._ctrl_targets
                            )

                    # Step physics
                    mujoco.mj_step(self.mj_model, self.mj_data)

                    # Record state
                    self._record_state()

                # Sync viewer
                if self.viewer and self.viewer.is_running():
                    self.viewer.sync()

                # Maintain timing
                elapsed = time.perf_counter() - step_start
                sleep_time = self.mj_model.opt.timestep - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

            except Exception as e:
                print(f"Simulation loop error: {e}")
                time.sleep(0.1)

        print(f"{self.config.name} simulation loop stopped")

    def _record_state(self):
        """Record current simulation state"""
        # Extract joint positions, velocities, and torques
        joint_pos = {}
        joint_vel = {}
        joint_torque = {}

        for i, name in enumerate(self.config.joint_names):
            if i < self.mj_model.nq:
                joint_pos[name] = float(self.mj_data.qpos[i])
            if i < self.mj_model.nv:
                joint_vel[name] = float(self.mj_data.qvel[i])
            # Torques require actuator mapping
            if i < self.mj_model.nu:
                joint_torque[name] = float(self.mj_data.ctrl[i])

        # Get body position (first body is usually base)
        if self.mj_model.nbody > 1:
            body_id = 1  # Skip world body
            body_pos = (
                float(self.mj_data.xpos[body_id][0]),
                float(self.mj_data.xpos[body_id][1]),
                float(self.mj_data.xpos[body_id][2]),
            )
        else:
            body_pos = (0.0, 0.0, 0.0)

        state = SimState(
            timestamp=time.time(),
            robot_id=self.robot_id,
            sim_time=float(self.mj_data.time),
            step_count=int(self.mj_data.time / self.mj_model.opt.timestep),
            joint_positions=joint_pos,
            joint_velocities=joint_vel,
            joint_torques=joint_torque,
            body_position=body_pos,
        )

        self.state_buffer.append(state)

    def set_joint_positions(self, positions: Dict[str, float]):
        """Set target joint positions (position control)"""
        with self._ctrl_lock:
            for name, value in positions.items():
                if name in self.config.joint_names:
                    idx = self.config.joint_names.index(name)
                    if idx < len(self._ctrl_targets):
                        self._ctrl_targets[idx] = value

    def set_ctrl(self, ctrl: np.ndarray):
        """Set raw control values"""
        with self._ctrl_lock:
            self._ctrl_targets = ctrl.copy()

    def reset(self):
        """Reset simulation to initial state"""
        if self.mj_data:
            mujoco.mj_resetData(self.mj_model, self.mj_data)
            print(f"✓ Reset {self.config.name} simulation")

    def get_latest_state(self) -> Optional[SimState]:
        """Get latest simulation state"""
        return self.state_buffer.get_latest()


# Global simulation instances (per robot)
_sims: Dict[str, UnitreeMuJoCoSim] = {}


def get_sim(robot_id: str) -> Optional[UnitreeMuJoCoSim]:
    """Get simulation for a specific robot"""
    return _sims.get(robot_id)


def require_sim(robot_id: str) -> UnitreeMuJoCoSim:
    """Get simulation or raise error if not running"""
    sim = get_sim(robot_id)
    if sim is None:
        raise RuntimeError(
            f"Simulation not running for {robot_id}. Call start_simulation first."
        )
    if not sim.running:
        raise RuntimeError(f"Simulation for {robot_id} stopped. Restart required.")
    return sim


# ============ MCP Tools ============


@mcp.tool()
async def get_sdk_info() -> str:
    """
    Get SDK metadata and version information.

    Returns:
        JSON string with SDK metadata including version,
        simulator info, source URL, and supported robots.
    """
    return json.dumps(SDK_METADATA, indent=2)


@mcp.tool()
async def list_robots() -> str:
    """
    List all supported Unitree robots for MuJoCo simulation.

    Returns:
        List of supported robot IDs and their details.
    """
    robots = []
    for robot_id, config in ROBOT_CONFIGS.items():
        robots.append(
            {
                "id": robot_id,
                "name": config.name,
                "type": config.robot_type,
                "dof": config.dof,
                "mjcf_path": config.mjcf_path,
            }
        )
    return json.dumps({"supported_robots": robots}, indent=2)


@mcp.tool()
async def get_robot_info(robot_id: str) -> str:
    """
    Get detailed information about a specific robot.

    Args:
        robot_id: Robot identifier (e.g., 'g1', 'go2', 'h1')

    Returns:
        JSON with robot configuration including joint limits and capabilities.
    """
    config = get_robot_config(robot_id)
    if config is None:
        return json.dumps({"error": f"Unknown robot: {robot_id}"})

    return json.dumps(
        {
            "id": config.robot_id,
            "name": config.name,
            "type": config.robot_type,
            "dof": config.dof,
            "mjcf_path": config.mjcf_path,
            "joint_names": config.joint_names,
            "joint_limits": config.joint_limits,
            "velocity_limits": config.velocity_limits,
            "capabilities": {
                "walking": config.support_walking,
                "arm_control": config.support_arm_control,
            },
            "simulation": {
                "timestep": config.timestep,
                "viewer_dt": config.viewer_dt,
            },
        },
        indent=2,
    )


@mcp.tool()
async def start_simulation(
    robot_id: str, render: bool = True, mjcf_path: Optional[str] = None
) -> str:
    """
    Start MuJoCo simulation for a robot.

    Args:
        robot_id: Robot identifier (e.g., 'g1', 'go2', 'h1')
        render: Whether to open visualization window (default: True)
        mjcf_path: Optional custom path to MJCF file

    Returns:
        Simulation start status message
    """
    global _sims

    # Validate robot ID
    config = get_robot_config(robot_id)
    if config is None:
        supported = ", ".join(list_supported_robots())
        return f"Error: Unknown robot '{robot_id}'. Supported: {supported}"

    # Stop existing simulation if any
    if robot_id in _sims:
        _sims[robot_id].stop()
        del _sims[robot_id]

    # Create and start simulation
    try:
        sim = UnitreeMuJoCoSim(
            robot_id=robot_id, mjcf_path=mjcf_path, render=render
        )

        if sim.start():
            _sims[robot_id] = sim
            render_str = "with visualization" if render else "headless"
            return f"✓ Started {config.name} MuJoCo simulation {render_str}"
        else:
            return f"✗ Failed to start simulation for {config.name}"

    except Exception as e:
        return f"✗ Simulation error: {str(e)}"


@mcp.tool()
async def stop_simulation(robot_id: str) -> str:
    """
    Stop simulation for a robot.

    Args:
        robot_id: Robot identifier

    Returns:
        Stop status message
    """
    global _sims

    if robot_id in _sims:
        _sims[robot_id].stop()
        del _sims[robot_id]
        return f"✓ Stopped simulation for {robot_id}"

    return f"No active simulation for {robot_id}"


@mcp.tool()
async def reset_simulation(robot_id: str) -> str:
    """
    Reset simulation to initial state.

    Args:
        robot_id: Robot identifier

    Returns:
        Reset status message
    """
    try:
        sim = require_sim(robot_id)
        sim.reset()
        return f"✓ Reset simulation for {robot_id}"
    except RuntimeError as e:
        return f"Error: {str(e)}"


@mcp.tool()
async def pause_simulation(robot_id: str) -> str:
    """
    Pause simulation.

    Args:
        robot_id: Robot identifier

    Returns:
        Pause status message
    """
    try:
        sim = require_sim(robot_id)
        sim.paused = True
        return f"✓ Paused simulation for {robot_id}"
    except RuntimeError as e:
        return f"Error: {str(e)}"


@mcp.tool()
async def resume_simulation(robot_id: str) -> str:
    """
    Resume paused simulation.

    Args:
        robot_id: Robot identifier

    Returns:
        Resume status message
    """
    try:
        sim = require_sim(robot_id)
        sim.paused = False
        return f"✓ Resumed simulation for {robot_id}"
    except RuntimeError as e:
        return f"Error: {str(e)}"


@mcp.tool()
async def set_joint_positions(
    robot_id: str, positions: Dict[str, float], duration: float = 0.0
) -> str:
    """
    Set joint positions for robot in simulation.

    Args:
        robot_id: Robot identifier
        positions: Dictionary of {joint_name: target_position}
        duration: Transition duration (0 = immediate)

    Returns:
        Command status message
    """
    try:
        sim = require_sim(robot_id)
        config = sim.config

        # Validate joints
        invalid_joints = [
            j for j in positions.keys() if j not in config.joint_names
        ]
        if invalid_joints:
            return f"Error: Invalid joints: {invalid_joints}"

        # Set positions
        sim.set_joint_positions(positions)

        if duration > 0:
            await asyncio.sleep(duration)

        return f"✓ Set {len(positions)} joint positions on {config.name}"

    except RuntimeError as e:
        return f"Error: {str(e)}"


@mcp.tool()
async def apply_control(robot_id: str, controls: List[float]) -> str:
    """
    Apply raw control values to simulation.

    Args:
        robot_id: Robot identifier
        controls: Array of control values (one per actuator)

    Returns:
        Command status message
    """
    try:
        sim = require_sim(robot_id)
        config = sim.config

        if len(controls) != config.dof:
            return f"Error: Expected {config.dof} controls, got {len(controls)}"

        sim.set_ctrl(np.array(controls))
        return f"✓ Applied control to {config.name}"

    except RuntimeError as e:
        return f"Error: {str(e)}"


@mcp.tool()
async def get_simulation_time(robot_id: str) -> str:
    """
    Get current simulation time.

    Args:
        robot_id: Robot identifier

    Returns:
        Simulation time in seconds
    """
    try:
        sim = require_sim(robot_id)
        state = sim.get_latest_state()
        if state:
            return f"Simulation time: {state.sim_time:.3f}s (step {state.step_count})"
        return "No state data available"
    except RuntimeError as e:
        return f"Error: {str(e)}"


# ============ MCP Resources ============


@mcp.resource("mujoco://{robot_id}/status")
async def get_sim_status(robot_id: str) -> str:
    """
    Get simulation current status.

    Returns simulation time, joint states, and body position.
    """
    sim = get_sim(robot_id)
    if sim is None:
        return f"No active simulation for {robot_id}"

    state = sim.get_latest_state()
    if state is None:
        return "No state data available"

    return f"""
{sim.config.name} Simulation Status:
  Sim Time: {state.sim_time:.3f}s
  Step: {state.step_count}
  Running: {sim.running}
  Paused: {sim.paused}

  Body Position:
    X: {state.body_position[0]:.3f} m
    Y: {state.body_position[1]:.3f} m
    Z: {state.body_position[2]:.3f} m

  Joint Positions (sample):
    {state.joint_positions.get(sim.config.joint_names[0], 0):.3f} rad ({sim.config.joint_names[0]})
"""


@mcp.resource("mujoco://{robot_id}/joints")
async def get_joint_info(robot_id: str) -> str:
    """Get information about all joints for a robot."""
    config = get_robot_config(robot_id)
    if config is None:
        return f"Unknown robot: {robot_id}"

    info = [f"{config.name} Joint Information:", "=" * 40]

    for joint, (min_val, max_val) in config.joint_limits.items():
        info.append(f"  {joint}: [{min_val:.2f}, {max_val:.2f}] rad")

    return "\n".join(info)


@mcp.resource("mujoco://simulations")
async def get_simulation_status() -> str:
    """Get status of all active simulations."""
    if not _sims:
        return "No active simulations"

    status = ["Active Simulations:", "=" * 40]
    for robot_id, sim in _sims.items():
        sim_status = "Running" if sim.running else "Stopped"
        paused_str = " (paused)" if sim.paused else ""
        status.append(f"  {robot_id}: {sim_status}{paused_str}")
        if sim.mj_data:
            status.append(f"    Time: {sim.mj_data.time:.2f}s")

    return "\n".join(status)


if __name__ == "__main__":
    mcp.run(transport="stdio")
