# Outdoor simulation launchers

These launchers run the standard PX4-owned single-drone Iris and calibrated
X650 scenarios intended for the outdoor GPS/magnetometer parameter profile.

```bash
./scripts/outdoor_sim/start_single_drone_sitl.sh fsc_lab_machine
./scripts/outdoor_sim/start_x650_single_drone.sh fsc_lab_machine
```

`start_t650_lidar.sh` is the LIDAR-localization baseline: the T650 with an Isaac Sim RTX LIDAR in a
mesh scene, flown on GPS, with ground truth, IMU, transforms and `/clock` on simulation time.

```bash
./scripts/outdoor_sim/start_t650_lidar.sh fsc_lab_machine [lidar_model] [lidar_variant]
rviz2 -d scripts/config/lidar_view.rviz --ros-args -p use_sim_time:=true
```

Without a display (plain SSH) it runs headless in the calling shell; RTX still renders off screen, so
the LIDAR works the same. RViz itself needs a display.

Topics and overrides: header of `application/px4_base/08_px4_single_drone_t650_lidar.py`.

`start_t650_aerial_manipulator_lidar.sh` is the same with the robotic arm: the 3.75 kg aerial
manipulator, flown by PX4 on GPS, arm held folded. Same arguments. It keeps its own PX4 parameter
profile (`rootfs_fsc_outdoor_am_t650`). Topics, arm command and overrides: header of
`application/robotic_arm/09_px4_t650_aerial_manipulator_lidar.py`.

For external-vision flight indoors, use the isolated profiles provided by
`scripts/indoor_sim/archive/start_single_drone_iris.sh` and
`scripts/indoor_sim/lib/start_single_drone_x650.sh` instead.

Shared configuration and helper scripts remain in the parent `scripts/`
directory.
