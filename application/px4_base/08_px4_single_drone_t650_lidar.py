#!/usr/bin/env python
"""
| File: 08_px4_single_drone_t650_lidar.py
| Description: LIDAR-localization BASELINE. One T650 (PX4 SITL, GPS profile) carrying an Isaac Sim RTX LIDAR
|   through a mesh scene (a stock NVIDIA warehouse plus a few boxes). PX4 flies on GPS; the LIDAR is passive,
|   so a localizer can be run against it and scored on the ground truth without affecting the flight.
|
|   This is the IDEAL-SENSOR baseline: no added noise, bias, dropouts, latency or mounting error, and no
|   localizer. Those belong in separate ROS 2 nodes downstream of /uav_0/lidar/pointcloud.
|
|   ROS 2 interface (every stamp is SIMULATION time, the clock Isaac stamps the cloud with):
|     /clock                       simulation time -> run every consumer with use_sim_time:=true
|     /uav_0/lidar/pointcloud      PointCloud2 (x, y, z only), one message per complete scan, frame "lidar"
|     /uav_0/lidar/laserscan       LaserScan, 2D models only
|     /uav_0/sensors/imu           IMU, frame uav__base_link_frd (FRD axes)
|     /uav_0/state/pose, twist...  GROUND TRUTH, frame map
|     /tf                          map -> uav__base_link (GROUND TRUTH: a localizer must not read it)
|     /tf_static                   uav__base_link -> lidar (the true mounting)
|
|   Environment overrides:
|     PEGASUS_LIDAR_MODEL       Isaac Sim LIDAR model name (default Example_Rotary)
|     PEGASUS_LIDAR_VARIANT     model variant, e.g. OS1_REV7_128ch10hz1024res for OS1 (default: none)
|     PEGASUS_LIDAR_POS         mounting position in body FLU, "x,y,z" metres (default 0,0,0.15)
|     PEGASUS_LIDAR_RPY         mounting roll,pitch,yaw in degrees (default 0,0,0)
|     PEGASUS_LIDAR_FULL_SCAN   "0" publishes the partial cloud of every rendered frame (default 1)
|     PEGASUS_LIDAR_LASERSCAN   "1"/"0" forces the LaserScan on/off (default: on if the model name has "2D")
|     PEGASUS_LIDAR_SCENE       a name from pegasus.simulator.params (default "Warehouse with Shelves")
|     PEGASUS_LIDAR_OBJECTS     "0" leaves out the added boxes (default 1)
|     PEGASUS_MOTION_BVH        "1" enables Isaac's Motion BVH, needed for motion effects WITHIN a rendered
|                               frame; costs VRAM and render time (default 0)
|     PEGASUS_SPAWN_POS         "x,y,z" metres (default 0,0,0.07)
|     PEGASUS_SPAWN_YAW         degrees (default 0)
|     PEGASUS_T650_USD          vehicle USD (default: the one in this checkout's rotorcraft/assets)
|
|   plus the usual PEGASUS_HEADLESS / PEGASUS_STEPS / PEGASUS_PX4_LOCKSTEP.
"""

# Imports to start Isaac Sim from this script
import os
import sys

import carb
from isaacsim import SimulationApp


def _env(name, default):
    """Environment value; an empty string counts as unset (the launcher forwards every variable)."""
    return os.environ.get(name) or default


HEADLESS = _env("PEGASUS_HEADLESS", "0") == "1"
STEP_LIMIT = int(_env("PEGASUS_STEPS", "0"))
PX4_LOCKSTEP = _env("PEGASUS_PX4_LOCKSTEP", "1") == "1"
LIDAR_MODEL = _env("PEGASUS_LIDAR_MODEL", "Example_Rotary")
LIDAR_VARIANT = _env("PEGASUS_LIDAR_VARIANT", None)
LIDAR_POS = [float(x) for x in _env("PEGASUS_LIDAR_POS", "0,0,0.15").split(",")]
LIDAR_RPY = [float(x) for x in _env("PEGASUS_LIDAR_RPY", "0,0,0").split(",")]
LIDAR_FULL_SCAN = _env("PEGASUS_LIDAR_FULL_SCAN", "1") == "1"
LIDAR_LASERSCAN = _env("PEGASUS_LIDAR_LASERSCAN", "1" if "2D" in LIDAR_MODEL else "0") == "1"
SCENE = _env("PEGASUS_LIDAR_SCENE", "Warehouse with Shelves")
OBJECTS = _env("PEGASUS_LIDAR_OBJECTS", "1") == "1"
MOTION_BVH = _env("PEGASUS_MOTION_BVH", "0") == "1"
SPAWN_POS = tuple(float(x) for x in _env("PEGASUS_SPAWN_POS", "0,0,0.07").split(","))
SPAWN_YAW = float(_env("PEGASUS_SPAWN_YAW", "0"))

# Must be created before any other Isaac import
simulation_app = SimulationApp({"headless": HEADLESS, "enable_motion_bvh": MOTION_BVH})

# -----------------------------------
# The actual script should start here
# -----------------------------------
# Use the extensions of the checkout this file is in, ahead of whichever one is pip-installed in Isaac's Python
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", ".."))
for _extension in ("pegasus.simulator", "fsc_aerial_manipulation"):
    sys.path.insert(0, os.path.join(REPO_ROOT, "extensions", _extension))

import numpy as np
import omni.timeline
import omni.usd
from omni.isaac.core.objects import FixedCuboid
from omni.isaac.core.world import World
from pxr import UsdGeom
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.sensors.rtx import SUPPORTED_LIDAR_CONFIGS

from pegasus.simulator.params import SIMULATION_ENVIRONMENTS
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
from pegasus.simulator.logic.graphical_sensors.lidar import Lidar

# Importing the spawn helper loads the ROS 2 backend, which enables the ROS 2 bridge: rclpy must come after it
from fsc_aerial_manipulation.rotorcraft import t650_bare_frame_utils

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

BASE_FRAME = "uav__base_link"
LIDAR_NAME = "lidar"

# Added boxes: (name, centre x, y relative to the spawn point, size x, y, z) in metres, standing on the floor.
# Deliberately asymmetric in size and spacing, so that no two views of the scene look alike.
BOXES = [
    ("box_a", 4.0, 1.5, 0.8, 0.8, 2.0),
    ("box_b", 3.0, -3.0, 1.5, 0.5, 1.2),
    ("box_c", -2.5, 3.5, 0.5, 1.8, 2.4),
    ("box_d", -4.5, -2.0, 1.0, 1.0, 0.8),
    ("box_e", 0.5, 5.0, 0.4, 0.4, 2.8),
]


def sim_time() -> float:
    """Simulation time [s], from the same source Isaac's ROS 2 LIDAR writer stamps the cloud with
    (IsaacReadSimulationTime with resetOnStop False = the monotonic clock). World.current_time is NOT the same:
    it restarts at world.reset()."""
    return SimulationManager._simulation_manager_interface.get_simulation_time_monotonic()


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


class FscLidarSim:
    """T650 SITL with an RTX LIDAR in a mesh scene, on one simulation clock."""

    def __init__(self):

        check_lidar_model(LIDAR_MODEL, LIDAR_VARIANT)
        if SCENE not in SIMULATION_ENVIRONMENTS:
            raise ValueError(f"Unknown scene '{SCENE}'. Available: {sorted(SIMULATION_ENVIRONMENTS)}")

        self.timeline = omni.timeline.get_timeline_interface()

        self.pg = PegasusInterface()
        self.pg._world = World(**self.pg._world_settings)
        self.world = self.pg.world

        # ---------- Scene: real meshes, so both the LIDAR and the physics see it ----------
        self.pg.load_environment(SIMULATION_ENVIRONMENTS[SCENE])
        if OBJECTS:
            for name, x, y, sx, sy, sz in BOXES:
                self.world.scene.add(FixedCuboid(
                    prim_path=f"/World/lidar_objects/{name}",
                    name=name,
                    position=np.array([SPAWN_POS[0] + x, SPAWN_POS[1] + y, sz / 2.0]),
                    scale=np.array([sx, sy, sz]),
                    size=1.0,
                    color=np.array([0.6, 0.45, 0.3]),
                ))

        # ---------- LIDAR ----------
        self.lidar = Lidar(LIDAR_NAME, config={
            "sensor_configuration": LIDAR_MODEL,
            "variant": LIDAR_VARIANT,
            "position": np.array(LIDAR_POS),
            "orientation": np.array(LIDAR_RPY[::-1]),   # the wrapper takes ZYX = yaw, pitch, roll
            "full_scan": LIDAR_FULL_SCAN,
            "publish_laserscan": LIDAR_LASERSCAN,
        })

        # ---------- Vehicle ----------
        t650_bare_frame_utils.T650_USD = _env("PEGASUS_T650_USD", t650_bare_frame_utils.T650_USD)
        self.drone_path = t650_bare_frame_utils.spawn_t650_with_mavlink(
            px4_path=self.pg.px4_path,
            px4_default_airframe=self.pg.px4_default_airframe,
            vehicle_id=0,
            spawn_pos=SPAWN_POS,
            spawn_euler=(0.0, 0.0, SPAWN_YAW),
            enable_lockstep=PX4_LOCKSTEP,
            graphical_sensors=[self.lidar],
            pub_graphical_sensors=True,
            pub_sensors=True,
            stamp_source=sim_time,
        )

        # ---------- Simulation clock ----------
        # rclpy is already initialized by the ROS 2 backend
        self.node = rclpy.create_node("lidar_sim_support")
        self.clock_pub = self.node.create_publisher(Clock, "/clock", 10)
        self.world.add_physics_callback("/lidar_sim/clock", self._publish_clock)

        self.world.reset()

        # ---------- LIDAR mounting transform ----------
        self.tf_static = StaticTransformBroadcaster(self.node)
        self._publish_lidar_mount()

        print(f"[lidar] extension code from {os.path.dirname(t650_bare_frame_utils.__file__)}\n"
              f"[lidar] {'headless (RTX renders off screen)' if HEADLESS else 'windowed'}", flush=True)
        print(f"[lidar] {LIDAR_MODEL}{' / ' + LIDAR_VARIANT if LIDAR_VARIANT else ''} at {self.lidar._stage_prim_path}\n"
              f"[lidar] {'one cloud per full scan' if LIDAR_FULL_SCAN else 'one partial cloud per frame'} | "
              f"LaserScan {'on' if LIDAR_LASERSCAN else 'off'} | motion BVH {'on' if MOTION_BVH else 'off'}\n"
              f"[lidar] scene '{SCENE}', {len(BOXES) if OBJECTS else 0} boxes, spawn {SPAWN_POS} yaw {SPAWN_YAW:.0f} deg\n"
              f"[lidar] run every consumer with use_sim_time:=true", flush=True)

    def _publish_clock(self, dt):
        self.clock_pub.publish(Clock(clock=Time(nanoseconds=int(round(sim_time() * 1e9))).to_msg()))

    def _publish_lidar_mount(self):
        """Body -> LIDAR, read off the stage: vendor models nest the sensor inside their housing, so its frame
        is not necessarily the configured mounting pose."""
        stage = omni.usd.get_context().get_stage()
        cache = UsdGeom.XformCache()
        sensor = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(self.lidar._stage_prim_path))
        body = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(self.drone_path + "/body"))
        # USD matrices act on row vectors: sensor->world, then world->body
        mount = (sensor.RemoveScaleShear() * body.RemoveScaleShear().GetInverse())
        position, quat = mount.ExtractTranslation(), mount.ExtractRotationQuat()

        t = TransformStamped()
        t.header.stamp = Time(nanoseconds=int(round(sim_time() * 1e9))).to_msg()
        t.header.frame_id = BASE_FRAME
        t.child_frame_id = self.lidar._lidar_name   # the frame_id of the published cloud
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in position)
        t.transform.rotation.w = float(quat.GetReal())
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z) = (float(v) for v in quat.GetImaginary())
        self.tf_static.sendTransform(t)
        print(f"[lidar] {BASE_FRAME} -> {t.child_frame_id}: {np.round(list(position), 4).tolist()} m", flush=True)

    def run(self):
        """Application main loop."""

        self.timeline.play()
        steps = 0

        while simulation_app.is_running() and (not STEP_LIMIT or steps < STEP_LIMIT):
            # ALWAYS render, headless included: an RTX LIDAR is simulated by the renderer
            self.world.step(render=True)
            steps += 1

        carb.log_warn("FscLidarSim Simulation App is closing.")
        self.timeline.stop()
        simulation_app.close()


def main():
    FscLidarSim().run()


if __name__ == "__main__":
    main()
