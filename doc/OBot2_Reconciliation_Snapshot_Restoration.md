# OBot-2 reconciliation snapshot: inspection and restoration

Status: **preparation only; restoration has not been performed or tested.**
The snapshot was captured on December 8, 2026 at:

```text
pi-bot-2:/home/pi/obot-deployment-backups/reconciliation-20261208-ZSRzA5
```

The operator copied the snapshot off-host to
`/home/ros/obot-deployment-backups/reconciliation-20261208-ZSRzA5` on ros-24.
All four checksums passed on ros-24, and the manifest SHA-256 matched the
operator-verified robot value:
`eddb4bc8d8206ac87aca5ab42c0e5214653c4bc354703e768ea04c58429313d7`.

## Contents and integrity

- `sources-and-configuration.tar.gz`: robot checkout including Git metadata,
  workspace source directories and symlinks, DDS file, and the captured
  bringup, watchdog, ClickDrive and CAN unit files and drop-ins.
- `installed-interface-evidence.tar.gz`: selected installed valve-interface,
  message-interface and ODrive-control artifacts and selected generated Python
  interface files.
- `build-provenance.tar.gz`: selected valve-interface, message-interface and
  ODrive build trees and watchdog install tree.
- `inventory.txt`: captured source paths, Git revisions and statuses,
  effective service definitions and states, and CAN statistics.
- `SHA256SUMS`: checksums of the four files above.

The original archives were listed and their checksums verified on the robot.
To repeat verification, run the following in the copied directory on ros-24:

```sh
sha256sum -c SHA256SUMS
sha256sum SHA256SUMS
```

Compare the manifest hash with `sha256sum SHA256SUMS` in the robot snapshot
directory over the trusted connection. Confirm all four checks pass and the
manifest hashes match. Keep both copies private: they include machine-specific
configuration and Git metadata.

## Inspect in an isolated staging directory

Only after verifying the copy, select a new, empty staging directory **outside
all live repositories and workspaces**. Inspect the archive listings and
symlinks before extraction; do not extract into `/`, `/home/pi`, `/etc`, or a
live workspace. For example, on ros-24, from the verified snapshot directory:

```sh
mkdir -m 700 /home/ros/obot-deployment-backups/restore-inspection-20261208
tar -tvzf sources-and-configuration.tar.gz
tar -tvzf installed-interface-evidence.tar.gz
tar -tvzf build-provenance.tar.gz
tar -xzf sources-and-configuration.tar.gz -C /home/ros/obot-deployment-backups/restore-inspection-20261208
tar -xzf installed-interface-evidence.tar.gz -C /home/ros/obot-deployment-backups/restore-inspection-20261208
tar -xzf build-provenance.tar.gz -C /home/ros/obot-deployment-backups/restore-inspection-20261208
```

The command intentionally fails if the staging directory already exists.
Archived absolute symlinks still point to the original `/home/pi` paths; **do
not follow them as though they point inside staging**. Inspect link targets
with `readlink` and compare the extracted files directly. The extracted Git
metadata contains the recorded tracked, staged and untracked state; inspect
it in staging before selecting any files for recovery.

## If restoration is needed

1. Stop and obtain operator approval for a separate, controlled restoration.
   Record the current robot state and take a fresh independent backup first.
   Do not assume the robot is stationary or that services may be stopped.
2. Verify both snapshot copies and inspect the staged contents. Compare each
   desired source file, Git state, symlink, unit, drop-in and DDS file against
   the current machine. Never blindly overlay the archive on a live system.
3. Agree on exact files, ownership, permissions, paths and rollback steps.
   Restore only approved items, respecting host-specific configuration. The
   checkout and three external source trees have independent Git states; the
   workspace symlinks and independent valve interface must be reconstructed
   deliberately. A source restore alone does not recreate a running workspace.
4. Decide whether missing dependencies require reinstallation and whether
   generated/install files need rebuilding. Preserve current operational
   parameters, and verify generated action/service type support on all
   participating nodes. A rebuild, unit reload or service restart requires
   separate approval and an appropriate stationary/E-stop procedure.
5. Before returning to operation, compare source and installed hashes, effective
   unit/drop-in configuration, live ROS parameters, interface compatibility,
   controller/CAN health and operator-visible behavior. Execute an approved
   rollback if validation fails. Do not induce faults or command motion without
   specific authorization.

## What this snapshot cannot restore on its own

- The complete ROS workspace: most `build`, `install` and `log` directories,
  workspace-level setup files, other generated artifacts and any dependencies
  outside the named archives were not captured. Selected installed files may
  link to uncaptured build targets or original absolute paths.
- The operating system, ROS Jazzy and system packages, package versions,
  firmware, ODrive/controller settings, hardware calibration, hardware state,
  device identities, networking and machine configuration outside the listed
  files. Service enablement links and complete systemd state are not archived;
  `inventory.txt` records active state, not enablement.
- The running processes, loaded binaries, in-memory parameters and transient
  ROS/CAN state. Captured sources and generated files do not prove what was
  loaded at snapshot time.
- Logs, operator data, other services and their configuration, credentials or
  other host files outside the captured paths. The snapshot is not a full
  disaster-recovery image, and no restore test has yet established completeness.
