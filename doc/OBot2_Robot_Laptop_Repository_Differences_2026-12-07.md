# OBot-2 robot–laptop repository differences

Observed December 7, 2026, following the watchdog recovery correction deployment.

- Robot: `/home/pi/obot-robot`, `main` at `0c7ae0b366ee0633c35e31ceb371172e4d7fc274`.
- Laptop: `/home/ros/Workspaces/obot-robot`, `experiment/watchdog-can-timing` at `7a7aa7375fac66ca053a547006e1525142981bf9` before the correction commit.

The comparison included tracked and non-ignored untracked file contents. Ignored build/install output, runtime files, and system configuration were not included. Differences do not establish which side is authoritative. This is a point-in-time report, not a current inventory.

## Different on both (21)

```text
README.md
doc/BENCH_TEST_PROCEDURE.md
doc/DRAFT_ODrive_S1_Faults_Guide_Section.md
src/obot/package.xml
src/obot/setup.py
src/obot_bringup/config/twist_mux.yaml
src/obot_bringup/config/twist_mux_obot2.yaml
src/obot_bringup/launch/obot_base.launch.py
src/obot_bringup/package.xml
src/obot_description/CMakeLists.txt
src/obot_description/config/obot_controllers.yaml
src/obot_description/package.xml
src/obot_valve_controller/README.md
src/obot_valve_controller/config/valve_controller.yaml
src/obot_valve_controller/launch/ps4_valve_client.launch.py
src/obot_valve_controller/obot_valve_controller/ps4_valve_client.py
src/obot_valve_controller/test/test_valve_controller.py
src/obot_valve_interfaces/action/SprayValve.action
src/obot_watchdog/README.md
src/obot_watchdog/test/test_watchdog_node.py
systemd/obot2-watchdog.service
```

## Robot-only (4)

```text
src/obot/setup.py.before_click_drive
src/obot_description/urdf/obot.urdf.xacro.bak.20261121_230714
src/obot_msgs/CMakeLists.txt.before_click_drive
src/obot_watchdog/test/mux_lock_check.py
```

## Laptop-only (16)

```text
doc/Old_Guys_Manual_Clock_Dependency_Case_Study.md
doc/Old_Guys_Manual_Documentation_Inventory.md
doc/Old_Guys_Manual_Verify_Deployed_Environment_Case_Study.md
src/obot/launch/obot_cmd_motion.launch.py
src/obot/obot/obot_cmd_motion.py.before_click_drive
src/obot/rviz/obot_cmd_motion.rviz
src/obot/test/test_click_drive_manual.py
src/obot/test/test_click_drive_service.py
src/obot/test/test_obot_cmd_motion.py
src/obot_description/launch/sim.launch.py
src/obot_description/tools/map_to_gazebo.py
src/obot_description/worlds/map.sdf
src/obot_description/worlds/map2.sdf
src/obot_description/worlds/map3.sdf
src/obot_description/worlds/obot_empty.sdf
systemd/obot-clickdrive.service
```

The patched watchdog core, node, CAN protocol helper, watchdog configuration, and core test contents matched across the two working trees. The robot's README and node tests retained existing differences while incorporating this correction. The installed robot `twist_mux` configuration was not changed; it omits the watchdog lock that the laptop repository configuration still specifies.

## Outstanding development tasks

1. Investigate intermittent left ODrive `Get_Error` response delays and watchdog `NO_DATA` health warnings. The observed cause remains unconfirmed; do not treat the watchdog recovery correction as acceptance of this behavior.
2. Reconcile robot and laptop repository differences and establish a reproducible deployment procedure, preserving robot-local work and the deployed configuration until reviewed.

## Deployed watchdog identification

The robot's deployed `src/obot_watchdog/obot_watchdog/core.py` SHA-256 was `7d9d5527a347ebf35c84c52bd838fc5a7c193661db7fcd8c38b548fe5e15e5b8`. This matches that file in laptop commit `aa2cf9319994286d0325cf9e255f63eae294fa2d` (the robot checkout itself remained on `main` with local modifications).
