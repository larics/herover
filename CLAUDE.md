# herover: notes for Claude Code

Drive stack for the herover mecanum robot. `docs/reference.md` is the full reference
(architecture, wire protocol, wiring, flashing, bring-up); read it before
changing anything that crosses a board boundary.

## Layout

`firmware/` is gitignored and not on GitHub: it exists only in local
checkouts. The tests that read it skip when it is missing.

| Path | What |
|---|---|
| `herover/cmd_vel_bridge.py` | ROS 2 node: `/<ns>/cmd_vel` Twist → UDP `CMD <id> vx vy wz` to each robot's ESP32 |
| `herover/joy_teleop.py`, `launch/joy_teleop.launch.py` | Gamepad (F710) teleop: `joy` → `cmd_vel`, hold LB to drive |
| `herover/joy_roulette.py`, `launch/joy_roulette.launch.py` | One gamepad for all robots, jumping between them by itself; no enable button; `startup/start_christmass.sh` starts it with the bridge |
| `herover/pose_filter.py` | Mocap relay (copied from hero_mrs_control_stack): `/poses` → `/<name>/pose` + `/<name>/odom` (body-frame twist) + TF `world` → `<name>` |
| `launch/herover.launch.py` | Bridge + pose_filter + (optional) gamepad teleop |
| `config/motion_capture.yaml` | OptiTrack settings for `motion_capture_tracking` (copy of icuas26_finals' file) |
| `scripts/christmass_music.py` | Plays `sounds/r2d2_frying.mp3` on the laptop (not in the container) during the roulette's show; `PLAY`/`STOP` over UDP 127.0.0.1:5006 |
| `config/christmass.yaml` | Roulette settings: robots, jump order and timing, speeds, gamepad indices |
| `config/robots.yaml` | Robot list for the bridge (id, namespace, ESP32 host), and the map `startup/start.sh` shows |
| `docs/` | Step-by-step build guides (motors, Uno robot, OpenRB robot) and their diagrams. They repeat `docs/reference.md` facts (pins, bauds, IDs, file names): update both |
| `test/` | pytest for the bridge and teleop (need a sourced ROS 2: they import `rclpy`), and for the firmware copies and Uno packets (no ROS) |
| `firmware/herover_esp32/` | ESP32 WiFi link: UDP → UART to the motor controller (OpenRB, or Uno with `OPENRB_BAUD 19200`) |
| `firmware/herover_openrb/` | OpenRB-150 motor controller: UART/USB lines → mecanum IK → 4× XL430 |
| `firmware/herover_openrb_motor_test/` | Bench test: each wheel forward/back in turn, no ESP32 |
| `firmware/herover_uno/` | Arduino Uno motor controller (same job, send-only motor bus on pin 1, ESP32 on pin 8) |
| `firmware/herover_uno_motor_test/` | Uno version of the wheel bench test |
| `firmware/herover_esp32_direct/`, `firmware/herover_esp32_motor_test/` | **Shelved** ESP32-only robot (ESP32 drives the motors from GPIO17). First test inconclusive (that ESP32 had a dead GPIO17); not maintained, not in the sync test, not in the reference steps |

## Commands

- Build: `colcon build --packages-select herover --symlink-install`
- Test: `colcon test --packages-select herover`, or `python3 -m pytest test/`
  with ROS 2 sourced.
- Firmware is built and flashed by the user in Arduino IDE 2 (boards
  OpenRB-150, Arduino Uno and ESP32 Dev Module). If you could not compile a
  firmware change, say so plainly; never imply it was built or tested. You
  can compile (never upload) with the arduino-cli inside the user's Arduino
  IDE AppImage; AltSoftSerial is not installed there, so `herover_uno` only
  compiles against a stub.
- `test/test_firmware_sync.py` and `test/test_dxl_tx.py` need only pytest
  (and a host `g++` for the latter), not ROS.

## Invariants

- The wire protocol table in `docs/reference.md` is the contract between host, ESP32
  and the motor controllers (OpenRB, Uno). A change to it touches all of
  them plus `docs/reference.md` and tests in one go.
- Units are SI, REP-103 body frame (x forward, y left, z CCW).
- Two kinds of robot share everything but the motor controller: an
  OpenRB-150 or an Arduino Uno. Keep both working; a change to one usually
  belongs in the other too. Each firmware is identical on every robot of its kind. The robot id
  lives only in the ESP32 sketch's `config.h` (`ROBOT_ID`) and
  `config/robots.yaml`.
- `herover_esp32`, `herover_openrb` and `herover_openrb_motor_test` are the
  original, working build. Do not change them to support another kind of
  robot: a new variant gets its own sketch folder, copying what it needs.
  (The Uno only needs a value change, `OPENRB_BAUD 19200`, in its robot's
  ESP32 `config.h`.)
- Each Arduino sketch is self-contained in a folder named like its `.ino`; it
  cannot include files from a sibling sketch. So geometry, motor IDs,
  `INVERT_*`, `DXL_BAUD`, `MAX_WHEEL_RPM`, `CMD_TIMEOUT_MS`, `mecanum.h` and
  `dxl_tx.h` are copied between `herover_openrb`, `herover_uno` and the two
  motor tests.
  `test/test_firmware_sync.py` checks the copies. `herover_uno/dxl_tx.h` is
  the master copy of `dxl_tx.h`.
- The Uno's motor bus is send-only: pin 1 drives the DATA line and nothing
  listens. Only broadcast writes and sync writes (no status reply) may go to
  the motors; a packet to a single ID makes that motor answer on the shared
  wire. See `firmware/herover_uno/dxl_tx.h`.
- `MAX_WHEEL_RPM` must stay below the XL430 Velocity Limit (60.7 rpm factory).

## Rules

These are safety nets. `.claude/settings.json` enforces some of them as
permission prompts; this list is the full set and applies even where no
prompt fires.

### Git and GitHub

- **Ask before every `git commit` and every `git push`**, each time. An
  earlier "commit and push" does not cover later commits. When asking, show
  the files, a short summary of the diff, the commit message, and the target
  remote and branch.
- Stage files by name. No `git add -A` / `git add .`.
- Never force-push, and never rewrite history that has been pushed (amend,
  rebase, reset, filter-branch). Never delete branches or tags.
- Never skip hooks (`--no-verify`) or commit signing.
- Never change git config or remotes.
- Ask before any GitHub write: PRs, issues, releases, comments, merges.
- Never commit build output (`build/`, `install/`, `log/`), secrets, or large
  binaries.

### Secrets

- Do not read, print, or edit `firmware/herover_esp32/secrets.h`, `.env`
  files, keys, or any other credential file. To check one exists, use `ls` or
  `git check-ignore`, never `cat`.
- Never put credentials in commits, code, logs, or chat.

### Robots and hardware

Firmware and commands here move real motors.

- Ask before flashing a board (`arduino-cli upload`, `esptool`, `bossac`).
- Ask before sending anything that can move a robot: UDP to a robot
  (`nc -u`, scripts), writes to serial ports (`/dev/ttyACM*`,
  `/dev/ttyUSB*`), `ros2 topic pub` on a `cmd_vel`, or running the bridge or
  teleop. The user confirms the robot is on blocks or has room first.
- Do not add code that writes DYNAMIXEL EEPROM settings (ID, baud rate,
  Velocity Limit, ...) beyond the Operating Mode the firmware already sets,
  without asking. These persist in the motors, which are shared with another
  course.
- Keep test speeds low. Ask before raising `MAX_WHEEL_RPM`, `TEST_RPM` (in
  either motor test), or other speed limits.

### Scope

- Stay inside this repository. Do not read, clone, or fetch other repos
  (including other organization repos) unless asked.
- No `sudo`, system package installs, or changes to the user's environment
  (udev rules, groups, IDE settings). Give the command for the user to run.
- Ask before deleting files.
