# OBot-2 Gate 3 deployment proposal

**For independent review only. No command below has been authorized or
executed.** Gate 1 and Gate 2 preparation were accepted, not robot deployment.
The [staged plan](OBot2_Staged_Deployment_and_Rollback_Plan.md) and
[reconciliation record](OBot2_Reconciliation_Implementation_Plan.md) apply.
Do not merge the branch as part of this proposal.

## Candidate and evidence

Robot candidate checkout: `/home/pi/obot2_candidate_ws/src/obot-robot` at
`f78a2820af937f37646b4abd7761c83d1856a3d7`; its 11-package build and
hardware-free tests are recorded in the reconciliation record. The original
operational checkout and `/home/pi/obot_ws` remain intact. On ros-24, raw
robot build output, 75 monitoring samples, provenance and the original
test-command transcript are in
`/home/ros/Workspaces/obot2_reconciliation_ws/observations/`.

The build used symlink install: launch and watchdog YAML resolve through
candidate `build` or `install` into candidate `src`; Python modules also
resolve into candidate `build`. Preserve **all** of candidate `src`, `build`
and `install`, their targets and recorded hashes. A Git commit alone does not
identify these mutable generated artifacts.

In a clean service-like environment on the robot, sourcing `/opt/ros/jazzy`
and then candidate `install/setup.bash` resolved `obot_bringup`,
`obot_description`, `obot`, `obot_valve_controller`, `obot_valve_interfaces`,
`obot_msgs`, `obot_watchdog`, `odrive_ros2_control` and `sllidar_ros2` to
candidate install prefixes. Inspected `AMENT_PREFIX_PATH`, `PYTHONPATH` and
`LD_LIBRARY_PATH` contained candidate and Jazzy paths, not `/home/pi/obot_ws`;
the tested Python module files resolved to candidate build/install. Candidate
setup chains Jazzy and its own local setup. The systemd manager did not report
the inspected prefix variables. This is a controlled simulation, not proof of
each restarted service's actual environment; repeat the check and inspect
the actual processes after a separately approved switch.

## Effective service comparison

Proposal: add three lexically late, separately named drop-ins, not replace
the existing fragments or their drop-ins. The following table describes the
observed effective configuration and proposed changes only; all omitted
properties stay as observed.

| Unit | Before | Proposed after |
|---|---|---|
| `obot.service` | `User=pi`, working directory `/home/pi/obot_ws`; source Jazzy and `/home/pi/obot_ws/install/setup.bash`, launch `obot_base.launch.py`. `ExecStartPre=/bin/sleep 15`; domain 5, CycloneDDS and host XML; `Requires=can0.service`. | Working directory `/home/pi/obot2_candidate_ws`; source candidate install instead, launch `obot2_base.launch.py`. Preserve delay, user, environment, restart policy and dependencies. |
| `obot2-watchdog.service` | Source Jazzy and old workspace; launch `obot2_watchdog.launch.py`. Domain 5, CycloneDDS and host XML; `After=obot.service`, but no `Requires` or `BindsTo`. | Source candidate install instead; same launch, environment, ordering and restart policy. Explicitly stop and start it: restarting bringup alone does not switch this independent service. |
| `obot-clickdrive.service` | Working directory old workspace; its existing `override.conf` resets `ExecStart` and adds `cmd_topic:=/cmd_vel_nav` and `max_viewer_linear_speed:=1.0`; domain 5, CycloneDDS and host XML. `Requires` and `After` bringup. | Working directory candidate workspace; a later drop-in resets `ExecStart` again and preserves both arguments, using candidate setup. Existing override and environment remain. |
| `can0.service` | 1 Mbit/s, `restart-ms 100`, currently active. | Unchanged; do not stop, restart, reload its configuration, or reconfigure CAN. |

The existing bringup `cyclonedds.conf` and `override.conf`, and ClickDrive
`override.conf`, remain in place. The candidate's checked-in unit templates
still select `/home/pi/obot_ws`; copying them unchanged does **not** make this
switch. Do not edit the existing base launch file: the candidate's
`obot2_base.launch.py` includes its common base with OBot-2 controller, mux
and valve profiles, and cameras, LiDAR and valve enabled.

## Open comparisons and acceptance prerequisites

- Compare the complete current and proposed resolved launch graph and all
  effective parameters, including defaults, remaps, controller and device
  names, before authorizing a switch. Selected intended values are wheel
  separation 0.486, radius 0.0854, separation multiplier 0.961 and
  left/right radius multipliers -1.0/1.0; mux joystick/test/navigation
  priorities 100/90/10, 0.5 s timeouts and no watchdog lock; valve
  circle/square/triangle 4/2/0 s, GPIO chip 4 line 22, active-high; and
  ClickDrive speed limit 1.0. Watchdog mask remains 134218496, retries 3,
  retry interval 5 s, stale interval 2 s and miss limit 5. These selected
  values are not proof that all runtime parameters are equal.
- Candidate and operational installed `SprayValve.action` definitions share
  SHA-256 `aa999d6f208a6edb5ea7fdaf1a9dc578a5f3dc14d5a353ab3e2d7844e050ca96`;
  `ClickDrive.srv` definitions share
  `79cf4296b8f08962e90a12e33a015676ec459bfd045b84492ff35f7549aa6fb2`.
  Candidate Python type support loaded, but textual equality and loading do
  not establish cross-host compatibility. The separate laptop viewer was
  present in the observed graph; inventory its active source, executable,
  generated interfaces, domain, DDS and clients and validate actual
  client/server interoperability. Nine viewer tests were skipped on the
  robot; laptop tests used viewer commit
  `b0845be8f52b671f9f41e53772c9b99080050a51`. The candidate PS4 client
  supports duration overrides absent in the captured robot checkout. No
  running robot PS4 client was identified; approve any client change
  separately, including the disabled triangle mapping.
- Refresh the inventory, clock comparison, current flags and service state;
  compare with Gate 1 and stop on unexplained drift. Repeat the clock test
  using the operator-approved 1,000 ms offset and 50 ms half-round-trip
  uncertainty bounds; record actual samples. Agree on a comparable
  post-switch five-minute stationary watchdog observation and acceptance
  criteria **before** switching. Baseline: 300 received, seven `NO_DATA`,
  six entries, zero estimated missing; this does not resolve `NO_DATA`.
- Independently back up and verify the then-current operational source,
  external sources and patches, workspace source links, build/install
  artifacts, systemd fragments/drop-ins and enablement, DDS and relevant
  host configuration; restore-test in a safe staging location. The December
  8 snapshot alone is incomplete. Record firmware/controller configuration
  and unresolved provenance or obtain explicit operator acceptance of gaps.
  The small service archive below is an additional switch-specific backup,
  not a substitute for this prerequisite.
- Confirm both workspace trees and all symlink targets exist, hash current
  candidate source/build/install against the approved Gate 2 manifest and
  preserve originals. Inventory every unit/drop-in and manager environment;
  if a later drop-in, inherited path, change in unit properties, unexpected
  symlink target or changed artifact invalidates this proposal, stop. Do not
  silently accept differences. Confirm sufficient space and backup access.
- The operator must approve this exact plan, backup/restore evidence,
  downtime, physical safety arrangements, switch, each reload/restart stage
  and any subsequent motion or valve actuation separately. Establish an
  E-stop and safe work area, hold the robot stationary and warn all users.
  Stop for unexpected faults, motion, actuation or safety concerns.

## Proposed commands: prepare and switch

These are **future commands for an operator-controlled shell on pi-bot-2**,
not executed during preparation. Do not run until all prerequisites and
specific permissions are satisfied. Run the blocks in order in the same
shell so `stage` remains set. Review every command and preflight output.
The `zz-obot2-candidate.conf` paths must not exist beforehand; verify no
other applicable drop-in sorts after them. No service is stopped in the
preparation block. The archive is local; copy it off-host and verify it before
proceeding.

```bash
set -e
stage=$(mktemp -d /home/pi/obot2-switch-XXXXXXXX)
chmod 700 "$stage"
printf 'Retain this path for rollback: %s\n' "$stage"
test ! -e /etc/systemd/system/obot.service.d/zz-obot2-candidate.conf
test ! -e /etc/systemd/system/obot2-watchdog.service.d
test ! -e /etc/systemd/system/obot-clickdrive.service.d/zz-obot2-candidate.conf
systemctl cat obot.service obot2-watchdog.service obot-clickdrive.service can0.service > "$stage/before-cat.txt"
systemctl show obot.service obot2-watchdog.service obot-clickdrive.service \
  -p FragmentPath -p DropInPaths -p ExecStart -p ExecStartPre -p Environment \
  -p WorkingDirectory -p User -p Requires -p After > "$stage/before-show.txt"
systemctl is-enabled obot.service obot2-watchdog.service obot-clickdrive.service can0.service > "$stage/before-enabled.txt"
systemctl is-active obot.service obot2-watchdog.service obot-clickdrive.service can0.service
sudo tar -C / -cpf "$stage/original-units.tar" \
  etc/systemd/system/obot.service etc/systemd/system/obot.service.d \
  etc/systemd/system/obot2-watchdog.service \
  etc/systemd/system/obot-clickdrive.service etc/systemd/system/obot-clickdrive.service.d \
  etc/systemd/system/can0.service
sudo chown pi:pi "$stage/original-units.tar"
sha256sum "$stage/original-units.tar" > "$stage/original-units.sha256"
tar -tf "$stage/original-units.tar"
sha256sum -c "$stage/original-units.sha256"

cat > "$stage/bringup.conf" <<'EOF'
[Service]
WorkingDirectory=/home/pi/obot2_candidate_ws
ExecStart=
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source /home/pi/obot2_candidate_ws/install/setup.bash && exec ros2 launch obot_bringup obot2_base.launch.py'
EOF
cat > "$stage/watchdog.conf" <<'EOF'
[Service]
ExecStart=
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source /home/pi/obot2_candidate_ws/install/setup.bash && exec ros2 launch obot_watchdog obot2_watchdog.launch.py'
EOF
cat > "$stage/clickdrive.conf" <<'EOF'
[Service]
WorkingDirectory=/home/pi/obot2_candidate_ws
ExecStart=
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source /home/pi/obot2_candidate_ws/install/setup.bash && exec ros2 run obot obot_cmd_motion --ros-args -p cmd_topic:=/cmd_vel_nav -p max_viewer_linear_speed:=1.0'
EOF
sha256sum "$stage/bringup.conf" "$stage/watchdog.conf" "$stage/clickdrive.conf"
```

Verify archive contents and restore into a separate staging directory; check
permissions, ownership, symlinks, checksums and effective unit comparison.
This is in addition to the complete backup and restore test above. Review
drop-in precedence and `before-cat.txt`/`before-show.txt`; stop on drift.
Secure an off-host verified copy of the archive and stage files.

After explicit switch and stop/reload authorization, with the robot safe:

```bash
sudo systemctl stop obot-clickdrive.service
sudo systemctl stop obot2-watchdog.service
sudo systemctl stop obot.service
systemctl is-active can0.service
sudo install -m 0644 "$stage/bringup.conf" /etc/systemd/system/obot.service.d/zz-obot2-candidate.conf
sudo install -D -m 0644 "$stage/watchdog.conf" /etc/systemd/system/obot2-watchdog.service.d/zz-obot2-candidate.conf
sudo install -m 0644 "$stage/clickdrive.conf" /etc/systemd/system/obot-clickdrive.service.d/zz-obot2-candidate.conf
sudo systemctl daemon-reload
systemctl cat obot.service obot2-watchdog.service obot-clickdrive.service
systemctl show obot.service obot2-watchdog.service obot-clickdrive.service \
  -p ExecStart -p ExecStartPre -p Environment -p WorkingDirectory \
  -p Requires -p After -p DropInPaths
```

Stop and compare the resulting effective units to the table and staged
files. Obtain explicit start authorization, then:

```bash
sudo systemctl start obot.service
systemctl is-active obot.service can0.service
sudo systemctl start obot2-watchdog.service
sudo systemctl start obot-clickdrive.service
systemctl is-active obot.service obot2-watchdog.service obot-clickdrive.service can0.service
```

`active` means systemd started the processes, not that ROS controllers or
devices are ready. `After=` is ordering, not a readiness check; monitor
readiness and logs. A failed or partial switch leaves the robot out of
operation and triggers an operator decision on rollback. Do not assume
stopping bringup stops its independent watchdog. Do not restart CAN.

**Downtime estimate:** reserve an operator-approved 5-10 minute switch
window, plus the separate five-minute health observation and functional
checks. This is a planning allowance, not a measured guarantee: the existing
15-second bringup pre-start delay is a hard part of startup, but controller,
camera, LiDAR and ROS discovery readiness and human checks are not timed.
Rollback has similar startup and verification overhead; failures may extend
the outage.

## Post-switch checks and approval

Before any movement or valve operation, inspect actual process environments
and package paths, full live launch graph and parameters, service status and
journal; compare against the pre-switch inventory. Check CAN, both ODrive
closed-loop states and active errors, fresh voltages, watchdog state, mux,
calibration, DDS, cameras, LiDAR, path recorder, valve state/completion
topics and action/service discovery. Verify the separate laptop viewer
client/server compatibility without commanding motion or the valve. Repeat
the bounded clock comparison. Repeat the five-minute health observation
with the same QoS, subscriber, domain, clock method and stationary
conditions; record raw timestamps, counts, transitions, run lengths, gaps,
restarts and discovery loss, and compare with baseline. Report gaps and
differences; do not infer missing states or investigate `NO_DATA`.

With **separate explicit functional-test approval**, safe area and E-stop
coverage, the operator verifies existing joystick, navigation, ClickDrive and
valve functions in agreed steps. Stop on any unexpected behavior. Record
unperformed tests as pending. The operator separately accepts or rejects
deployment after reviewing all passive and functional results.

## Proposed rollback

On failure, stop operation and obtain explicit rollback and restart approval.
Keep both workspaces unchanged; retain logs. In the same shell, with `stage`
still pointing to the verified preparation directory, stop ClickDrive,
watchdog, then bringup. Remove **only** the three added drop-ins after
checking their contents. If a drop-in differs, or the pre-existing watchdog
directory was not absent at preflight, stop for review rather than deleting
it. The commands below assume all three files were installed; for a partial
switch inspect and restore only the verified changes individually.

```bash
sudo systemctl stop obot-clickdrive.service
sudo systemctl stop obot2-watchdog.service
sudo systemctl stop obot.service
systemctl is-active can0.service
sudo cmp "$stage/bringup.conf" /etc/systemd/system/obot.service.d/zz-obot2-candidate.conf
sudo cmp "$stage/watchdog.conf" /etc/systemd/system/obot2-watchdog.service.d/zz-obot2-candidate.conf
sudo cmp "$stage/clickdrive.conf" /etc/systemd/system/obot-clickdrive.service.d/zz-obot2-candidate.conf
sudo rm /etc/systemd/system/obot.service.d/zz-obot2-candidate.conf
sudo rm /etc/systemd/system/obot2-watchdog.service.d/zz-obot2-candidate.conf
sudo rm /etc/systemd/system/obot-clickdrive.service.d/zz-obot2-candidate.conf
sudo rmdir /etc/systemd/system/obot2-watchdog.service.d
sudo systemctl daemon-reload
systemctl cat obot.service obot2-watchdog.service obot-clickdrive.service
systemctl show obot.service obot2-watchdog.service obot-clickdrive.service \
  -p ExecStart -p ExecStartPre -p Environment -p WorkingDirectory \
  -p Requires -p After -p DropInPaths
```

Compare against the saved effective configuration and archive. Only after
the operator authorizes restart:

```bash
sudo systemctl start obot.service
systemctl is-active obot.service can0.service
sudo systemctl start obot2-watchdog.service
sudo systemctl start obot-clickdrive.service
systemctl is-active obot.service obot2-watchdog.service obot-clickdrive.service can0.service
```

Repeat passive checks against the pre-switch baseline. Motion and valve
checks require separate approval even after rollback. If the original
workspace or unit state cannot be restored and verified, leave the robot out
of service and escalate; do not rebuild or restore individual files without
a separately approved procedure. CAN is not restarted.
