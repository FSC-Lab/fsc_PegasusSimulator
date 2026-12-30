#!/usr/bin/env python
"""
| File: 09_px4_t650_aerial_manipulator_lidar.py
| Description: OUTDOOR (GPS) flight of the T650 AERIAL MANIPULATOR with an RTX LIDAR: the arm-carrying counterpart
|   of application/px4_base/08_px4_single_drone_t650_lidar.py, for LIDAR localization.
|
|   The vehicle is 06's plant, unchanged (06 is loaded as a module and subclassed, as the 07 scenes do). What
|   differs from 06:
|     1. WHO FLIES: PX4 itself, on GPS (QGroundControl or `commander takeoff`). No external flight stack,
|        no mocap, no MicroXRCEAgent. PX4 needs this vehicle's own parameters, which the launcher sets.
|     2. THE ARM: held at home [0, 40, 40, 0] deg by 06's servo emulation, in POSITION mode by default, so it can be
|        moved with a plain ROS 2 message and no arm stack (see below).
|     3. THE SCENE: a stock NVIDIA environment plus a few boxes, real meshes, instead of the empty gridroom.
|     4. THE LIDAR, and one simulation clock for every topic.
|     5. THE LOOP: always renders, headless included. 06 does not render headless, and an RTX LIDAR is simulated
|        by the renderer. It also forces PEGASUS_PHYSX_USD_WRITE=1: with 0 the renderer sees a frozen vehicle.
|
|   ROS 2 interface (every stamp is SIMULATION time):
|     /clock                                       simulation time -> run every consumer with use_sim_time:=true
|     /uav_0/lidar/pointcloud                      PointCloud2 (x, y, z only), one per complete scan, frame "lidar"
|     /uav_0/lidar/laserscan                       LaserScan, 2D models only
|     /uav_0/sensors/imu                           IMU, frame uav__base_link_frd (FRD axes)
|     /uav_0/state/pose, twist...                  GROUND TRUTH, frame map
|     /tf                                          map -> uav__base_link (GROUND TRUTH: a localizer must not read it)
|     /tf_static                                   uav__base_link -> lidar (the true mounting)
|     /uav_0/isaacsim_manipulator/joint_states       arm state out
|     /uav_0/isaacsim_manipulator/position_commands  arm command in, radians, slewed at 0.5 rad/s:
|       ros2 topic pub --once /uav_0/isaacsim_manipulator/position_commands sensor_msgs/msg/JointState \
|         "{name: [joint1, joint2, joint3, joint4], position: [0.0, 0.5, 0.5, 0.0]}"
|     Keep the arm folded on the ground: unfolded, it reaches below the landing gear.
|
|   Environment overrides:
|     PEGASUS_LIDAR_MODEL / _VARIANT / _POS / _RPY / _FULL_SCAN / _LASERSCAN / _SCENE / _OBJECTS, PEGASUS_MOTION_BVH
|                               exactly as in 08
|     PEGASUS_SPAWN_POS         "x,y" metres (default 0,0); the vehicle is seated on the floor at z = 0
|     PEGASUS_SPAWN_YAW         degrees (default 0)
|     PEGASUS_AM_USD            vehicle USD (default: AM_xfwd.usda in this checkout's rotorcraft/assets)
|     PEGASUS_ARM_COMMAND_MODE  position (default here) or effort (06's torque interface, for the arm stack)
|     PEGASUS_ARM_SERVO_MODEL   ideal (default here) or current (motor current noise)
|
|   plus 06's plant knobs and the usual PEGASUS_HEADLESS / PEGASUS_STEPS / PEGASUS_PX4_LOCKSTEP.
"""

import importlib.util
import os
import sys
import time


def _env(name, default):
    """Environment value; an empty string counts as unset (the launcher forwards every variable)."""
    return os.environ.get(name) or default


LIDAR_MODEL = _env("PEGASUS_LIDAR_MODEL", "Example_Rotary")
LIDAR_VARIANT = _env("PEGASUS_LIDAR_VARIANT", None)
LIDAR_POS = [float(x) for x in _env("PEGASUS_LIDAR_POS", "0,0,0.15").split(",")]
LIDAR_RPY = [float(x) for x in _env("PEGASUS_LIDAR_RPY", "0,0,0").split(",")]
LIDAR_FULL_SCAN = _env("PEGASUS_LIDAR_FULL_SCAN", "1") == "1"
LIDAR_LASERSCAN = _env("PEGASUS_LIDAR_LASERSCAN", "1" if "2D" in LIDAR_MODEL else "0") == "1"
SCENE = _env("PEGASUS_LIDAR_SCENE", "Warehouse with Shelves")
OBJECTS = _env("PEGASUS_LIDAR_OBJECTS", "1") == "1"
MOTION_BVH = _env("PEGASUS_MOTION_BVH", "0") == "1"
SPAWN_XY = tuple(float(x) for x in _env("PEGASUS_SPAWN_POS", "0,0").split(",")[:2])
SPAWN_YAW = float(_env("PEGASUS_SPAWN_YAW", "0"))

# 06 reads its options when it loads, and some of its reads take an empty string literally (PEGASUS_STEPS would
# crash, PEGASUS_PX4_LOCKSTEP would switch lockstep OFF), so drop the empty ones first
for _name in [n for n, v in os.environ.items() if n.startswith("PEGASUS_") and not v]:
    del os.environ[_name]
os.environ["PEGASUS_ARM_COMMAND_MODE"] = _env("PEGASUS_ARM_COMMAND_MODE", "position")
os.environ["PEGASUS_ARM_SERVO_MODEL"] = _env("PEGASUS_ARM_SERVO_MODEL", "ideal")
os.environ["PEGASUS_PHYSX_USD_WRITE"] = "1"   # not optional: the LIDAR sees the poses in the USD stage

# ---------------------------------------------------------------------------
# Load 06. It starts the SimulationApp while it loads, so wrap the constructor: add Motion BVH, and put this
# checkout's extensions ahead of whichever ones are pip-installed in Isaac's Python before 06 imports them.
# ---------------------------------------------------------------------------
_HERE = os.path.dirname(os.path.realpath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(_HERE, "..", ".."))

import isaacsim

_SimulationApp = isaacsim.SimulationApp


def _start_app(config):
    app = _SimulationApp({**config, "enable_motion_bvh": MOTION_BVH})
    for extension in ("pegasus.simulator", "fsc_aerial_manipulation"):
        sys.path.insert(0, os.path.join(REPO_ROOT, "extensions", extension))
    return app


isaacsim.SimulationApp = _start_app
_spec = importlib.util.spec_from_file_location(
    "am06_plant", os.path.join(_HERE, "06_px4_t650_aerial_manipulator_free_flight.py"))
am06 = importlib.util.module_from_spec(_spec)
sys.modules["am06_plant"] = am06
_spec.loader.exec_module(am06)
isaacsim.SimulationApp = _SimulationApp

import carb
import numpy as np
import omni.usd
import rclpy
from geometry_msgs.msg import TransformStamped
from omni.isaac.core.objects import FixedCuboid
from pxr import UsdGeom
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.sensors.rtx import SUPPORTED_LIDAR_CONFIGS

from pegasus.simulator.logic.graphical_sensors.lidar import Lidar

BASE_FRAME = "uav__base_link"
LIDAR_NAME = "lidar"
RTF_REPORT_S = 10.0

# Added boxes, the same as 08's: (name, centre x, y relative to the spawn point, size x, y, z), metres
BOXES = [
    ("box_a", 4.0, 1.5, 0.8, 0.8, 2.0),
    ("box_b", 3.0, -3.0, 1.5, 0.5, 1.2),
    ("box_c", -2.5, 3.5, 0.5, 1.8, 2.4),
    ("box_d", -4.5, -2.0, 1.0, 1.0, 0.8),
    ("box_e", 0.5, 5.0, 0.4, 0.4, 2.8),
]


def sim_time() -> float:
    """Simulation time [s], from the source Isaac's ROS 2 LIDAR writer stamps the cloud with."""
    return SimulationManager._simulation_manager_interface.get_simulation_time_monotonic()


def sim_stamp():
    return Time(nanoseconds=int(round(sim_time() * 1e9))).to_msg()


def check_lidar_model(model, variant):
    """Isaac answers an unknown name with a warning and a GENERIC lidar, so refuse it here instead."""
    names = {}
    for path, variants in SUPPORTED_LIDAR_CONFIGS.items():
        vendor, stem = path.split("/")[3], path.rsplit("/", 1)[-1].rsplit(".", 1)[0]
        short = stem[len(vendor) + 1:] if stem.startswith(vendor) else stem
        names[stem] = names[short] = variants
    if model not in names:
        raise ValueError(f"Unknown LIDAR model '{model}'. Available: {sorted(names)}")
    if variant and variant not in names[model]:
        raise ValueError(f"Unknown variant '{variant}' of '{model}'. Available: {sorted(names[model])}")


class AmT650LidarOutdoor(am06.AmT650WholeBodyArmSim):
    """06's aerial manipulator, flown by PX4 on GPS, carrying an RTX LIDAR."""

    def __init__(self):
        check_lidar_model(LIDAR_MODEL, LIDAR_VARIANT)
        environments = am06.SIMULATION_ENVIRONMENTS
        if SCENE not in environments:
            raise ValueError(f"Unknown scene '{SCENE}'. Available: {sorted(environments)}")

        # 06's scene, asset and spawn are constants of its module; this copy of the module is ours alone
        am06.SIMULATION_ENVIRONMENTS = {**environments, "Curved Gridroom": environments[SCENE]}
        am06.USD_FILE = _env("PEGASUS_AM_USD", am06.USD_FILE)
        am06.SPAWN_POS = (*SPAWN_XY, am06.SPAWN_POS[2])
        am06.SPAWN_EULER = (0.0, 0.0, SPAWN_YAW)
        am06.TRAJ_VIZ = False   # draws the whole-body planner's plan, which does not run here
        if not os.path.isfile(am06.USD_FILE):
            raise FileNotFoundError(f"Vehicle asset not found: {am06.USD_FILE} (not in git; set PEGASUS_AM_USD)")

        super().__init__()

        self._tf_static = StaticTransformBroadcaster(self._support_node)
        self._publish_lidar_mount()
        print(f"[AM-LIDAR] code from {REPO_ROOT} | vehicle {am06.USD_FILE}\n"
              f"[AM-LIDAR] {'headless (RTX renders off screen)' if am06.HEADLESS else 'windowed'} | "
              f"scene '{SCENE}', {len(BOXES) if OBJECTS else 0} boxes, spawn {SPAWN_XY} yaw {SPAWN_YAW:.0f} deg\n"
              f"[AM-LIDAR] {LIDAR_MODEL}{' / ' + LIDAR_VARIANT if LIDAR_VARIANT else ''} at "
              f"{self.lidar._stage_prim_path} | {'full scans' if LIDAR_FULL_SCAN else 'one partial cloud per frame'} | "
              f"LaserScan {'on' if LIDAR_LASERSCAN else 'off'} | motion BVH {'on' if MOTION_BVH else 'off'}\n"
              f"[AM-LIDAR] PX4 flies on GPS; run every ROS 2 consumer with use_sim_time:=true", flush=True)

    def _spawn_am_px4_primary(self):
        """06 calls this after loading the environment and before world.reset(). Add the boxes, the simulation clock
        and the LIDAR, then let 06 spawn its vehicle with the LIDAR attached and the topics on simulation time."""
        if OBJECTS:
            for name, x, y, sx, sy, sz in BOXES:
                self.world.scene.add(FixedCuboid(
                    prim_path=f"/World/lidar_objects/{name}",
                    name=name,
                    position=np.array([SPAWN_XY[0] + x, SPAWN_XY[1] + y, sz / 2.0]),
                    scale=np.array([sx, sy, sz]),
                    size=1.0,
                    color=np.array([0.6, 0.45, 0.3]),
                ))

        self.lidar = Lidar(LIDAR_NAME, config={
            "sensor_configuration": LIDAR_MODEL,
            "variant": LIDAR_VARIANT,
            "position": np.array(LIDAR_POS),
            "orientation": np.array(LIDAR_RPY[::-1]),   # the wrapper takes ZYX = yaw, pitch, roll
            "full_scan": LIDAR_FULL_SCAN,
            "publish_laserscan": LIDAR_LASERSCAN,
        })

        backend_cls, config_cls = am06.ROS2Backend, am06.MultirotorConfig

        def ros2_backend(vehicle_id, config):
            return backend_cls(vehicle_id=vehicle_id, config={
                **config, "pub_sensors": True, "pub_graphical_sensors": True, "stamp_source": sim_time})

        def multirotor_config():
            config = config_cls()
            config.graphical_sensors = [self.lidar]
            return config

        am06.ROS2Backend, am06.MultirotorConfig = ros2_backend, multirotor_config
        try:
            drone_path = super()._spawn_am_px4_primary()
        finally:
            am06.ROS2Backend, am06.MultirotorConfig = backend_cls, config_cls

        # rclpy is initialized by the ROS 2 backend just created
        self._support_node = rclpy.create_node("am_lidar_sim_support")
        self._clock_pub = self._support_node.create_publisher(Clock, "/clock", 10)
        self.world.add_physics_callback("/am_lidar/clock", self._publish_clock)
        return drone_path

    def _publish_clock(self, dt):
        self._clock_pub.publish(Clock(clock=sim_stamp()))

    def _publish_arm_state(self, q, qdot, tau):
        """06's message, stamped with simulation time like every other topic here."""
        msg = self._JointState()
        msg.header.stamp = sim_stamp()
        msg.name = list(am06.ARM_ROS_JOINT_NAMES)
        msg.position = [float(v) for v in q]
        msg.velocity = [float(v) for v in qdot]
        msg.effort = [float(v) for v in tau]
        self._arm_state_pub.publish(msg)

    def _publish_lidar_mount(self):
        """Body -> LIDAR, read off the stage: vendor models nest the sensor inside their housing."""
        stage = omni.usd.get_context().get_stage()
        cache = UsdGeom.XformCache()
        sensor = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(self.lidar._stage_prim_path))
        body = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(self.drone_path + am06.BODY_PATH))
        # USD matrices act on row vectors: sensor->world, then world->body
        mount = sensor.RemoveScaleShear() * body.RemoveScaleShear().GetInverse()
        position, quat = mount.ExtractTranslation(), mount.ExtractRotationQuat()

        t = TransformStamped()
        t.header.stamp = sim_stamp()
        t.header.frame_id = BASE_FRAME
        t.child_frame_id = self.lidar._lidar_name   # the frame_id of the published cloud
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in position)
        t.transform.rotation.w = float(quat.GetReal())
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z) = (float(v) for v in quat.GetImaginary())
        self._tf_static.sendTransform(t)
        print(f"[AM-LIDAR] {BASE_FRAME} -> {t.child_frame_id}: {np.round(list(position), 4).tolist()} m", flush=True)

    def run(self):
        """08's loop with 06's arm control: every step renders, so the LIDAR always runs."""
        self.world.add_physics_callback("am_wb_arm_torque", self._control_step)
        self.timeline.play()
        steps = 0
        wall, sim = time.perf_counter(), sim_time()

        while am06.simulation_app.is_running() and not self.stop_sim and (
                not am06.STEP_LIMIT or steps < am06.STEP_LIMIT):
            self.world.step(render=True)
            steps += 1

            now = time.perf_counter()
            if now - wall >= RTF_REPORT_S:
                print(f"[AM-LIDAR] real-time factor {(sim_time() - sim) / (now - wall):.2f} "
                      f"(a 10 Hz LIDAR shows as 10 x this in `ros2 topic hz`)", flush=True)
                wall, sim = now, sim_time()

        carb.log_warn("[AM-LIDAR] Simulation App is closing.")
        self.timeline.stop()
        am06.simulation_app.close()


def main():
    AmT650LidarOutdoor().run()


if __name__ == "__main__":
    main()
