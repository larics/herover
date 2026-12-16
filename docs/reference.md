# herover: full reference

Drive stack for the herover mecanum robot: a ROS 2 bridge plus firmware for
the robot's boards. Every robot has an ESP32 WiFi link and four XL430
motors. What sits between them differs between robots; see
[Which board, which firmware](#which-board-which-firmware).

**Building a robot?** Follow the step-by-step guides in [`docs/`](README.md).

```
ROS 2 host ── /herover_N/cmd_vel (Twist) ──► cmd_vel_bridge           herover/cmd_vel_bridge.py
   ── WiFi, UDP unicast :5005 ── "CMD <id> <vx> <vy> <wz>\n" ──► ESP32, then one of:

   OpenRB robot:  ESP32 ── UART 115200 "CMD <vx> <vy> <wz>\n" ──► OpenRB-150  ──┐
   Uno robot:     ESP32 ── UART  19200 "CMD <vx> <vy> <wz>\n" ──► Arduino Uno ──┤  mecanum IK (SI) → rpm
                                                                                └─► DYNAMIXEL bus, Protocol 2.0,
                                                                                    1 Mbps ──► 4× XL430-W250
```

- The **motor controller** (OpenRB or Uno) owns the robot's kinematics. It
  runs the same firmware on every robot of its kind (it has no robot id).
- The **ESP32** is only the WiFi link: it forwards commands for its
  `ROBOT_ID` to the motor controller. It can be replaced by an RPi later
  (see below) without touching the controller.
- Every command is used. Nothing is suppressed for being identical to the
  previous one, so a datagram lost on WiFi is replaced by the next.
- The robots never reply: nothing is sent back over WiFi or the UART.
  Diagnostics go to each board's own USB serial.

## Which board, which firmware

Every robot has an ESP32 and four XL430s. There are two kinds:

- **OpenRB robot:** an OpenRB-150 drives the motors. The original build.
- **Uno robot:** an Arduino Uno R3 in the OpenRB's place (a clone, or a Nano,
  works the same: anything with an ATmega328P).

The host side (bridge, teleop, `robots.yaml`) is the same for both and
cannot tell them apart, so both kinds drive together.

| | OpenRB robot | Uno robot |
|---|---|---|
| ESP32 firmware | `firmware/herover_esp32` | `firmware/herover_esp32`, with `OPENRB_BAUD 19200` in its `config.h` |
| Controller firmware | `firmware/herover_openrb` | `firmware/herover_uno` |
| Motor test | `firmware/herover_openrb_motor_test` | `firmware/herover_uno_motor_test` |
| ESP32 → controller | GPIO17 → pin 13, 115200 baud | GPIO17 → pin 8, 19200 baud |
| Motors connect to | the OpenRB's DYNAMIXEL port | Uno pin 1 (data) and the battery (power) |
| Arduino IDE boards | OpenRB-150, ESP32 | Arduino Uno, ESP32 |
| Library to install | Dynamixel2Arduino | AltSoftSerial |
| Serial monitor for bench commands | OpenRB's USB, 115200 baud | Uno's USB, 1000000 baud |
| Wiring | [OpenRB-150](#wiring-openrb-150) | [Arduino Uno](#wiring-arduino-uno) |

The Uno sends to the motors but never hears them (listening would need
extra hardware). So, unlike the OpenRB, it:

- does not check at boot that the four motors answer. The OpenRB prints
  `DXL id N not found`; on the Uno a missing motor just does not turn.
- cannot report wheel speeds in the motor test: you watch the wheels.
- cannot set a motor up (ID, baud). Do that with an OpenRB or a U2D2 first
  (see [Flashing → Arduino Uno](#arduino-uno-firmwareherover_uno), step 2).

The motors are set up the same way on both kinds (IDs 3/4/1/2, 1 Mbps,
Protocol 2.0), so they can move between robots.

**Shelved: ESP32-only robot.** `firmware/herover_esp32_direct` and
`firmware/herover_esp32_motor_test` drive the motors straight from ESP32
GPIO17, with no controller board. In the first test (2026-11-26) no wheel
turned, but that test proves nothing: later the same day the ESP32 used was
found with a dead GPIO17 (it may have died before or after that test). To
retry, use an ESP32 whose GPIO17 reads 3.3 V when idle. If the motors still
ignore it, the XL430s do not read 3.3 V on their 5 V-logic DATA line; then
fit one gate of a 74AHCT125 between GPIO17 and DATA. The sketches are kept
but are not part of the steps below, and
they are not kept in sync with the others: check their geometry, ids and
`INVERT_*` against `firmware/herover_openrb/config.h` before reviving them.

## Building a robot, step by step

Put the robot on blocks for every step that powers the motors. For a Uno
robot, follow [Uno robot: start to finish](#uno-robot-start-to-finish)
below instead: the same steps, with every check.

1. **Motors.** Set the four XL430s up once with DYNAMIXEL Wizard: IDs, baud,
   protocol ([Flashing → OpenRB-150](#openrb-150-firmwareherover_openrb),
   step 2). For a Uno robot use an OpenRB or a U2D2 for this; the Uno
   cannot.
2. **Wiring.** [OpenRB-150](#wiring-openrb-150) or
   [Arduino Uno](#wiring-arduino-uno).
3. **Motor test.** Flash `herover_openrb_motor_test` or
   `herover_uno_motor_test`. Each wheel must turn on its own, in the order
   FL, FR, RL, RR, rolling the robot forward first
   ([Bring-up checklist](#bring-up-checklist), step 0).
4. **Controller firmware.** Flash `herover_openrb` or `herover_uno`
   ([Flashing](#flashing)) and drive it from the USB serial monitor
   (Bring-up step 1).
5. **ESP32.** Set `ROBOT_ID` (unique) in `firmware/herover_esp32/config.h`
   and flash it ([Flashing → ESP32](#esp32-firmwareherover_esp32)):
   - OpenRB robot: nothing else to change.
   - Uno robot: also set `OPENRB_BAUD` to `19200`.
6. **`robots.yaml`.** Add the robot ([Robot addressing](#robot-addressing)).
7. **Bring-up.** Steps 2 to 4 of the [Bring-up checklist](#bring-up-checklist).

### Uno robot: start to finish

The build as first done on 2026-11-26, with a check after each step so a
fault shows up where it happens. Robot on blocks throughout.

**You need:** an Arduino Uno R3 (or clone), an ESP32 (NodeMCU-32S), four
XL430s already set up (IDs 3/4/1/2, 1 Mbps, Protocol 2.0; see
[Flashing → Arduino Uno](#arduino-uno-firmwareherover_uno), step 2), one
X-series 3-pin cable for the motor lead, jumper wires, the battery and its
switch, and a multimeter.

**Once per laptop:** in Arduino IDE 2 install the **esp32** board package
and the **AltSoftSerial** library, and put `secrets.h` (WiFi) in
`firmware/herover_esp32` ([Flashing → ESP32](#esp32-firmwareherover_esp32)).
Arduino IDE 2 keeps one board selection for every sketch: switch between
**Arduino Uno** and **NodeMCU-32S** each time you change boards. A Uno
sketch built for the ESP32 stops with
`#error "herover_uno is for an Arduino Uno R3 ... select board Arduino Uno"`.

**A. Motors and Uno, no ESP32 yet**

1. **Motor lead.** Cut the cable in half. With the battery disconnected,
   find which wire is connector pin 1 (GND), 2 (VDD) and 3 (DATA) with the
   meter's beep mode, and label them.

   <img src="images/xl430_pinout.jpg" alt="XL430 connector pinout: pin 1 GND, pin 2 VDD, pin 3 DATA" width="460">

2. **Wire** (battery off):

   | From | To |
   |---|---|
   | Battery + (after the switch) | Uno VIN (or the barrel jack) and lead pin 2 |
   | Battery − | Uno GND and lead pin 1 |
   | Uno pin 1 (`TX→1`) | lead pin 3 |

3. **Motor test.** Battery on first, then the Uno's USB (the Uno picks its
   supply by itself, so both may stay connected). Board **Arduino Uno**,
   upload `firmware/herover_uno_motor_test`.
   - Check: after about 1.5 s the wheels go stiff. Then FL, FR, RL, RR each
     run 2 s forward and 2 s backward, each forward phase pushing the robot
     forward. The Uno's L LED blinks slowly when it is done.
4. **Uno firmware.** Upload `firmware/herover_uno`. Serial monitor at
   **1000000** baud, line ending Newline.
   - Check: `herover_uno ready: ESP32 on pin 8 at 19200 baud ...` (stray
     symbols before it are motor packets). `CMD 0.05 0 0` rolls forward for
     2 s, `CMD 0 0.05 0` strafes left, `CMD 0 0 0.5` turns left, `STOP`.

**B. ESP32**

5. **Robot id.** Pick an id that no other robot uses: every robot in
   `config/robots.yaml` has its own.
6. **Flash.** In `firmware/herover_esp32/config.h` set `ROBOT_ID` to that id
   and `OPENRB_BAUD` to `19200`. Board **NodeMCU-32S**, upload, with the
   ESP32 off the robot (or its VIN wire unplugged: one supply at a time).
   - Check: serial monitor at 115200 shows
     `WiFi up: herover-<id>  ip <addr>  udp port 5005`.
   - Afterwards put `config.h` back (`git restore firmware/herover_esp32/config.h`)
     so the change is not committed: the committed values are herover_1's.
7. **Check GPIO17 before wiring it.** With the ESP32 running on USB, measure
   the pin marked `TX2` (GPIO17) to ESP32 GND: about **3.3 V**. About 0 V
   or a wandering value means that ESP32's GPIO17 is dead: use another
   ESP32.

**C. ESP32 to Uno**

8. **Wire** (battery off, ESP32 USB unplugged):

   | From | To |
   |---|---|
   | ESP32 `TX2` (GPIO17) | Uno **pin 8**. Not pin 9 (see below) |
   | ESP32 GND | Uno GND |
   | ESP32 VIN (marked `5V` on some boards) | Uno 5V. Never the ESP32's 3V3 pin |

   **Pin 8, not pin 9.** They sit next to each other at the start of the
   Uno's upper header. Pin 9 is AltSoftSerial's transmit pin and sits at
   5 V, which pushes 5 V into the ESP32's GPIO17. On 2026-11-26 an ESP32
   whose wire had been in pin 9 was found with a dead GPIO17.
9. **Check the signal.** Battery on, measure Uno pin 8 to Uno GND: about
   **3.3 V**. About 5 V: switch off at once. Either the wire is in pin 9, or
   GPIO17 is dead and you are seeing the Uno's own pull-up on pin 8.

**D. Test**

10. **One command.** From the host:
    `echo "CMD <id> 0.05 0 0" | nc -u -w0 herover-<id>.local 5005`
    (or the ESP32's IP). The wheels roll forward for 2 s; the ESP32's blue
    LED and the Uno's L LED flash. Stop with `CMD <id> 0 0 0`.
11. **Link count, wheels still.** Plug the Uno into the laptop, open its
    monitor at 1000000 baud (this resets it: wait for `ready`), then send
    600 zero-speed commands:
    `for i in $(seq 600); do echo "CMD <id> 0 0 0" | nc -u -w0 herover-<id>.local 5005; sleep 0.05; done`.
    Every 5 s the Uno prints `link ok N bad M`. `bad` must stay 0. The `ok`
    values add up to about 600 (a few short is WiFi, not the wire).
12. **Drive.** Add the robot to `config/robots.yaml`
    ([Robot addressing](#robot-addressing)), run the bridge and teleop, and
    drive for 10 minutes with the Uno monitor open: `bad` stays 0. Then
    touch the Uno's regulator next to the barrel jack
    ([heat check](#wiring-arduino-uno)).
13. **Watchdog.** [Bring-up checklist](#bring-up-checklist), step 4.

If a check fails, see [Uno troubleshooting](#uno-troubleshooting).

## Wire protocol

All values are ASCII decimal, separated by spaces, one command per line /
datagram. Units follow REP-103: `vx`, `vy` in m/s and `wz` in rad/s, body
frame (x forward, y left, z counter-clockwise), exactly as in the Twist
(`linear.x`, `linear.y`, `angular.z`).

| Link | Format | Notes |
|---|---|---|
| host → ESP32 (UDP) | `CMD <id> <vx> <vy> <wz>\n` | ESP32 drops it unless `<id>` == its `ROBOT_ID` (guards against swapped IPs) |
| ESP32 → controller (UART) | `CMD <vx> <vy> <wz>\n` | 115200 baud to an OpenRB, 19200 to a Uno; exactly three numbers; a line with the id still in it is rejected |
| USB → controller (bench) | `CMD <vx> <vy> <wz>\n` or `STOP\n` | type into a serial monitor at 115200 (OpenRB) or 1000000 (Uno), line ending Newline |

Malformed lines (missing/extra fields, non-numbers, NaN/inf) are dropped.

**Watchdog.** If the motor controller gets no valid line (UART or USB) for
`CMD_TIMEOUT_MS` (2 s, in the controller's `config.h`), it stops the
wheels and prints `no command for 2000 ms: stopped` on its USB serial. A
sender therefore has to repeat its command to keep the robot moving. This
covers a crashed host, a stopped bridge, a lost WiFi link, and a crashed or
unplugged ESP32. The OpenRB repeats the stop until every motor has
acknowledged it; the Uno, which cannot hear acknowledgements, sends it three
times.

The bridge adds the other half: when a robot's `cmd_vel` has been quiet for
2 s (`cmd_timeout`), it sends zeros, so the robot also stops when the publisher
dies while the bridge keeps running. Publish faster than 1 Hz to keep a robot
moving; unlike in hero_sim, one `cmd_vel` message moves it for only 2 s.

After an outage (WiFi back, robot power-cycled) a robot drives again at once if
its publisher is still sending. Stop the publisher before handling it.

## Wiring

### Wiring: OpenRB-150

The XL430s daisy-chain into one of the OpenRB's DYNAMIXEL ports, which also
powers them from the battery.

![OpenRB-150 + ESP32 wiring](images/wiring_openrb.svg)

| ESP32 (NodeMCU-32S) | OpenRB-150 |
|---|---|
| GPIO17 (TX2) | pin 13 RX (`Serial3`) |
| GND | GND |

- Only one data wire is needed; ESP32 RX stays unconnected, and so does
  OpenRB pin 14 (TX). The separate 4-pin UART header (`Serial2`) works too:
  set `CMD_SERIAL` to `Serial2` in `firmware/herover_openrb/config.h` and
  match RX/GND by its silkscreen.
- Both boards use 3.3 V logic, so no level shifter is needed.
- Power the ESP32 from its own USB or a 5 V regulator. The OpenRB's 5 V pin
  is rated for 150 mA, below the ESP32's WiFi transmit peaks.
- **Power up the OpenRB first, then the ESP32.** A running ESP32 holds its
  TX line high and feeds current into the still-unpowered OpenRB through
  pin 13. The OpenRB then does not start cleanly and only runs after a
  press of its reset button.
- Other ESP32 chips work with the same sketch; only the UART pins differ.
  `config.h` picks the defaults per chip (ESP32: RX 16 / TX 17, S2/S3: 18 / 17,
  C3/C6: 4 / 5) and can override them. This applies to both kinds of robot.

### Wiring: Arduino Uno

The Uno has no DYNAMIXEL port: the motors get their power straight from the
battery and their data from Uno pin 1.

![Uno + ESP32 wiring](images/wiring_uno.svg)

| From | To | Note |
|---|---|---|
| Battery + (after the switch) | XL430 pin 2 (VDD) and the Uno barrel jack (or VIN pin) | 3S, 9.9–12.6 V: fine for both |
| Battery − | XL430 pin 1 (GND) and Uno GND | everything shares this ground |
| Uno pin 1 (TX→1) | XL430 pin 3 (DATA) | optionally through 220–470 Ω, see below |
| ESP32 GPIO17 (TX2) | Uno **pin 8**, not pin 9 | the only signal from ESP32 to Uno |
| ESP32 GND | Uno GND | the ESP32's ground, and its supply's when the Uno powers it |
| Uno 5V | ESP32 5V / VIN pin (one pin, named either way) | never its 3V3 pin; see the heat check below |

- **Pin 8, not pin 9.** Pin 9 is AltSoftSerial's transmit pin and sits at
  5 V: a wire there pushes 5 V into the ESP32's GPIO17, which can destroy
  it. With everything on, Uno pin 8 must read about 3.3 V to GND.

- **Motor lead.** The XL430s chain together exactly as on an OpenRB robot;
  each has two identical ports, so the order does not matter. Feed the free
  port at one end with a lead made from one X-series 3-pin cable cut in half.
  XL430 connector (JST EH, 3 pins): **pin 1 GND, pin 2 VDD, pin 3 DATA**.
  Cable colours vary, so go by the pin number marked on the connector, and
  check with a multimeter before connecting the battery.

  <img src="images/xl430_pinout.jpg" alt="XL430 connector pinout: pin 1 GND, pin 2 VDD, pin 3 DATA" width="460">

- **Series resistor (optional).** The motors never answer the Uno, so
  nothing but the Uno drives the DATA wire. A 220–470 Ω resistor in it only
  limits the current if that ever goes wrong: the code is changed to address
  a single motor (which then answers), or the Uno runs on USB while the
  motors have no power. It works without one.
- **ESP32 powered from the Uno.** With the Uno's 5V on the ESP32's 5V/VIN
  pin, one switch powers everything and the power-up order does not matter.
  The Uno's 5 V regulator is linear and turns the extra voltage into heat:
  with a full 3S battery and the ESP32 on WiFi about 1 W. That makes it too
  hot to touch but should keep it below its thermal shutdown (estimated, not
  measured). After 10 minutes of driving, touch the small regulator next to
  the barrel jack. If you cannot keep a finger on it, feed the ESP32 from a
  5 V buck converter on the battery instead. Before plugging the ESP32's
  USB in, unplug the wire on its VIN pin: Espressif's dev board guide says
  to power the board from one source at a time.
- **ESP32 on its own supply:** power the Uno first, then the ESP32, as on the
  OpenRB: a running ESP32 feeds current into an unpowered board through the
  TX wire. If the Uno does not start cleanly, press its reset button.
- **Only ESP32 → Uno.** 3.3 V from the ESP32 is enough for Uno pin 8 (it reads
  anything above 3.0 V as high). Never wire a Uno pin to the ESP32: its 5 V
  would damage the ESP32.
- Leave **pin 0** free (the USB chip brings serial-monitor commands in on it),
  and **pins 9 and 10** (AltSoftSerial uses pin 9 to transmit and takes away
  PWM on pin 10).
- Uploading works with everything connected. A Nano uses the same pin numbers.

## Robot dimensions

The motor controller needs three dimensions to turn m/s and rad/s into wheel
speeds. Set them in metres in `firmware/herover_openrb/config.h` **and**
`firmware/herover_uno/config.h`. Both files hold the same values, and
`test/test_firmware_sync.py` fails if they differ:

![herover dimensions: wheel diameter A, wheelbase B, track width C](robot_dimensions.svg)

| Measure (mm) | From → to | `config.h` (m) | Measured | Used in |
|---|---|---|---|---|
| **A**: wheel diameter | across the outside of the rollers | `WHEEL_RADIUS_M` = A / 2 / 1000 | 79 → `0.0395f` | `to_rpm = 60 / (2π · radius)`: every motion. Too small: robot moves faster than commanded |
| **B**: wheelbase | front axle centre → rear axle centre | `HALF_WHEELBASE_M` (lx) = B / 2 / 1000 | 122 → `0.061f` | `k = lx + ly`: turning only. Too small: robot turns slower than commanded |
| **C**: track width | middle of left wheel → middle of right wheel | `HALF_TRACK_M` (ly) = C / 2 / 1000 | 200 → `0.100f` | `k = lx + ly`: as for B |

The wheel speeds in rpm are then (`mecanumIK` in `mecanum.h`, identical in
`firmware/herover_openrb` and `firmware/herover_uno`):

```
FL = (vx − vy − k·wz) · to_rpm        FR = (vx + vy + k·wz) · to_rpm
RL = (vx + vy − k·wz) · to_rpm        RR = (vx − vy + k·wz) · to_rpm
```

- Measure A most carefully: 1 mm of radius on a 39.5 mm wheel is about
  2.5 % of speed. To check it, roll the robot straight for 10 wheel turns with the
  motors off: A = distance / (10 · π).
- Only lx + ly enters the kinematics, so 1-2 mm in B or C hardly matters.
- The easiest way to get C is outer edge to outer edge minus one wheel width.
- Seen from above, the rollers must form an X as drawn. Otherwise strafing or
  turning comes out wrong.
- The mocap rigid body should have its pivot at the robot centre and its x
  axis forward, so the yaw in `/<name>/pose` and `/<name>/odom` is the robot's
  heading.

## Flashing

### OpenRB-150 (`firmware/herover_openrb`)

1. The Boards Manager lists only Arduino's own boards until the ROBOTIS
   package URL is added. In Arduino IDE 2: **File → Preferences…** (Ctrl+,),
   and in **Additional boards manager URLs** at the bottom add
   `https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json`
   (one URL per line if the field already has one). Click **OK** and wait for
   the index download to finish, then install **OpenRB-150 by ROBOTIS** in the
   Boards Manager and **Dynamixel2Arduino** in the Library Manager.
2. Set the XL430s up once with DYNAMIXEL Wizard (they ship as ID 1): IDs
   **3 front-left, 4 front-right, 1 rear-left, 2 rear-right**, baud 1 Mbps
   (they ship at 57600), Protocol 2.0. A different baud works too if
   `DXL_BAUD` in every sketch that drives motors (OpenRB, Uno and both
   motor tests) matches it;
   `test/test_firmware_sync.py` checks that they agree.
3. Check the geometry in `config.h` (see
   [Robot dimensions](#robot-dimensions)) and set `MAX_WHEEL_RPM` for your
   supply voltage (keep it below the motors' Velocity Limit, 60.7 rpm by
   default).
4. Open `herover_openrb.ino`, select board **OpenRB-150** on its port
   (`/dev/ttyACM0` or similar on Linux), upload. On Linux, if the port is
   missing or the upload fails with "permission denied", run
   `sudo usermod -aG dialout $USER` and log out and back in.

At boot the OpenRB switches on the motor power (red `DXL` LED) and retries
any motor that does not answer for up to `DXL_BOOT_WAIT_MS` (3 s). Then the
USB serial prints `DXL id N not found` for any motor still missing and
`herover_openrb ready`. A missing motor is skipped until the next reset, and
commands are only read once this is done. If the board needs a reset press
after power-on, check the power-up order under
[Wiring: OpenRB-150](#wiring-openrb-150).

### Arduino Uno (`firmware/herover_uno`)

1. Arduino IDE 2 supports the Uno out of the box (**Arduino AVR Boards**). In
   the Library Manager install **AltSoftSerial** by Paul Stoffregen.
   Dynamixel2Arduino is not needed on the Uno.
2. Set the motors up **first**, exactly as in step 2 above, through an OpenRB
   or a U2D2. The Uno cannot do it: it never hears the motors, and motors
   fresh from the factory (ID 1, 57600 baud) ignore it.
3. `firmware/herover_uno/config.h` holds the same geometry, ids, `INVERT_*`
   and `MAX_WHEEL_RPM` as the OpenRB's `config.h`. Change them in both.
4. Open `herover_uno.ino`, select board **Arduino Uno** on its port
   (`/dev/ttyACM0`, or `/dev/ttyUSB0` for many clones), upload. The same
   `dialout` note as above applies.
5. In the robot's ESP32 sketch (`firmware/herover_esp32/config.h`) set
   `OPENRB_BAUD` to `19200` (see [ESP32](#esp32-firmwareherover_esp32)
   below).

At boot the Uno prints `herover_uno: setting up motors` and sends the motor
setup (velocity mode, torque on, speed 0) three times over about 2 s, in case
a motor boots late. Then it prints
`herover_uno ready: ESP32 on pin 8 at 19200 baud; motors are send-only and not checked`.
Commands are only read once this is done. While commands arrive from the
ESP32 it prints `link ok N bad M` every 5 s; `bad` should stay at or near 0.

The Uno's serial monitor runs at **1000000 baud**, because the USB chip
listens on the same pin that drives the motors. So the monitor also shows
the motor packets, as stray symbols between the lines; that is normal.
Opening the monitor resets the Uno: the wheels keep their last speed for
about a second (the Uno's bootloader waits that long after a reset), until
the restarted Uno stops them.

### ESP32 (`firmware/herover_esp32`)

1. Additional Boards Manager URL
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`, then
   install **esp32** by Espressif.
2. Copy `secrets.example.h` to `secrets.h` (gitignored) and set the WiFi
   SSID and password.
3. In `config.h` set `ROBOT_ID` (unique per robot, matches `id` in
   `config/robots.yaml`). Optionally set `USE_STATIC_IP`. Otherwise use DHCP
   and reserve the address on the router so `robots.yaml` stays valid.
4. **Uno robot only:** in `config.h` set `OPENRB_BAUD` to `19200` (the Uno
   cannot receive 115200). With the wrong baud the controller receives only
   garbage and the robot stays still. On an OpenRB robot leave it at 115200.
5. Board **NodeMCU-32S** (or your chip), upload.
6. Put `config.h` back afterwards
   (`git restore firmware/herover_esp32/config.h`): the committed values
   (`ROBOT_ID 1`, `OPENRB_BAUD 115200`) are herover_1's, and every other
   robot's are set only for its own flashing.

At connect the USB serial prints `WiFi up: herover-<ID>  ip <addr>  udp port 5005`.
Every 5 s while traffic flows it prints received / forwarded / bad /
wrong-id counts. The board also answers mDNS as `herover-<ID>.local`. The
onboard LED flashes for each command forwarded to the OpenRB or Uno (pin and
pulse length in `config.h`; `USE_STATUS_LED 0` turns it off).

## ROS 2

```bash
colcon build --packages-select herover --symlink-install && source install/setup.bash
ros2 run herover cmd_vel_bridge          # uses share/herover/config/robots.yaml
ros2 run herover cmd_vel_bridge --ros-args -p config_file:=/path/to/robots.yaml
```

With `--symlink-install` the installed `robots.yaml` is a symlink to
`config/robots.yaml`, so edits only need a bridge restart, not a rebuild
(rebuild only when adding new config files). If the package was previously
built without it, run `rm -rf build/herover install/herover` once first.

Set each robot's `host` (the ESP32 IP) in `config/robots.yaml`. The bridge
subscribes to `/<namespace>/cmd_vel`, which matches what the
hero_mrs_control_stack `Herover` agent publishes (`/herover_N/cmd_vel`). Each
Twist is sent immediately as one datagram. Between Twists the last one is
re-sent at `resend_rate` (default 10 Hz), which replaces lost datagrams. After
`cmd_timeout` (default 2 s) without a new Twist, zeros are sent for about 1 s
and then nothing. With `-p resend_rate:=0.0` neither happens and only the
robot's watchdog stops it. An unresolvable host is retried every 2 s, so robots
can come up after the bridge. The bridge logs a per-robot count of Twists sent
(re-sends not counted) every 5 s while they arrive.

### Robot addressing

ROS code only publishes to `/herover_N/cmd_vel`; it never talks to an ESP32
directly. Each `robots.yaml` entry ties the three together:

```
namespace herover_1 ──► id 1 ──► host 192.168.1.101 (UDP unicast)
```

Routing is by IP: each Twist goes only to its robot's `host`. The id is a
check. The ESP32 drops a datagram whose id is not its `ROBOT_ID` and counts
it as `wrong_id` on its USB serial, so swapped IPs leave the robots still
instead of driving the wrong one. The motor controller (OpenRB or Uno) has no
id. Per robot, these must match:

| `robots.yaml` | must equal |
|---|---|
| `namespace` | the topic namespace your ROS code publishes to |
| `id` | `ROBOT_ID` in the ESP32's `config.h` |
| `host` | that ESP32's IP (printed at connect), or `herover-<id>.local` |

To add a robot: flash its ESP32 with a new `ROBOT_ID`, reserve its IP on the
router, add the entry to `robots.yaml`, and restart the bridge.

**Finding the IPs.** `scripts/update_robot_ips.sh` looks up every robot in
`robots.yaml` as `herover-<id>.local` and writes its current IP into that
robot's `host`. It edits the `config/robots.yaml` of the copy it is run from,
so run it where the bridge runs (e.g. inside the Docker container), with the
laptop on the robots' WiFi, then restart the bridge:

```bash
/root/ros2_ws/src/herover/scripts/update_robot_ips.sh      # add -n for a dry run
```

It does its own mDNS lookup, so it needs no avahi, but a container must use
host networking (`--network host`). Robots that are not found keep their
`host`, and the script then exits with 1. It only looks names up and pings; it
sends no commands.

Manual driving, keyboard:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r __ns:=/herover_1 -p speed:=0.10 -p turn:=0.5
```

Manual driving, gamepad (Logitech F710, back switch on **X**):

```bash
ros2 launch herover joy_teleop.launch.py                        # herover_1
ros2 launch herover joy_teleop.launch.py namespace:=herover_2 joy_dev:=0
```

| Control | Does |
|---|---|
| LB (hold) | enable: nothing is sent unless it is held |
| RB (hold, with LB) | turbo: 0.17 m/s, 0.8 rad/s instead of 0.10 m/s, 0.5 rad/s |
| left stick | forward/back, strafe left/right |
| right stick, left/right | turn |

While LB is held, `joy_teleop` publishes at 20 Hz. On release, or if `joy`
goes quiet for 0.5 s, it sends zeros for 0.5 s and then nothing, so it does
not override other `cmd_vel` publishers. The zeros are repeated so a stop does
not depend on a single message. Speeds, axes and
buttons are node parameters (`speed`, `turn`, `speed_turbo`, `turn_turbo`,
`axis_vx`, `axis_vy`, `axis_wz`, `enable_button`, `turbo_button`). Check
another gamepad's indices with `ros2 topic echo /herover_1/joy`. In Docker
the container needs `/dev/input` (e.g. `-v /dev:/dev`).

### Gamepad roulette

One F710 (back switch on **X**) for all robots. It drives one at a time, and
control jumps to another by itself while you drive.

```bash
bash startup/start_christmass.sh                # all it needs, in tmux
bash startup/start_christmass.sh joy_dev:=1     # another gamepad
tmux kill-session -t herover                    # stop
```

It opens a tmux session like [`start.sh`](#start-script), with two panes: the
gamepad driver and `joy_roulette` on top, the robot IP lookup and the bridge
below. It starts no OptiTrack, map or RViz, so `hero_sim` is not needed. Any other
`name:=value` goes to `herover.launch.py`, e.g. `mocap:=true`. Only one of
`start.sh` and `start_christmass.sh` can run: the session has the same name.

To stop the robot at once, press Ctrl-C in the top pane first, as
`joy_roulette` then sends zeros. `tmux kill-session` alone ends the bridge too,
and a moving robot then stops by its watchdog within 2 s.

`ros2 launch herover joy_roulette.launch.py` starts the top pane's part alone:
the gamepad rumbles, but without a bridge no robot moves. With another settings
file: `roulette_config:=<file>`. To use it next to `start.sh`, start that with
`teleop:=false`, or `joy_teleop` drives `herover_1` with the same gamepad.

**There is no enable button: moving a stick moves a robot.** Every robot in the
list can be the one, so give all of them room. After a start, or when the
gamepad was gone for 0.5 s, nothing moves until both sticks were centred once.
With `crazy: true` **all** robots in the list also move by themselves, without
a stick, every time control jumps.

| Control | Does |
|---|---|
| right stick | forward/back, strafe left/right |
| left stick, left/right | turn |
| LB or RB (hold) | turbo |
| A | jump to another robot now; not within `swap_cooldown` of the last jump |
| X | who am I: gives it away. The robot wiggles in place (1.5 s), the gamepad rumbles its id and the terminal prints its name |

Use both sticks at once to drive a curve. If the left stick does nothing, press
the F710's MODE button: with its light on, the left stick and the D-pad are
swapped.

Settings, in `config/christmass.yaml` (after a change: Ctrl-C in the top pane,
up arrow, Enter):

| Setting | In the repo | What |
|---|---|---|
| `robots` | `[1, 2, 3, 4]` | ids from `robots.yaml` that take part, or `all` |
| `switch: order` | `random` | `random` (never the same robot twice in a row), or `linear`: the order of `robots`, then from the start again |
| `switch: delay`, `variation` | 5, 2 | control jumps after `delay` ± `variation` s of driving, drawn anew each time |
| `switch: pause`, `ramp` | 0.7, 1 | the new robot stands still for `pause` s, then speeds up over `ramp` s, as the sticks are usually not centred at a jump |
| `switch: rumble` | `true` | drum roll during the show, one buzz when the sticks work again |
| `switch: crazy`, `crazy_time` | `true`, 5 | at a jump all robots go crazy for `crazy_time` s |
| `switch: crazy_reach` | 0.35 | m a robot may get away from its spot meanwhile |
| `switch: swap_cooldown` | 2 | s after a jump in which A does nothing |
| `speed: normal`, `turbo` | 0.17, 0.75; 0.19, 1.1 | `drive` (m/s) and `turn` (rad/s) at full stick |
| `gamepad` | F710 | axis and button indices, for another gamepad; `-1` switches `swap_button` (A) or `who_button` (X) off |

- The time until a jump runs only while a stick is pushed.
- **Nobody is told which robot is next:** the robot that moves is the one. At a
  jump the gamepad buzzes once and the terminal says `go!`, without a name. X
  tells; `who_button: -1` switches that off. The bridge's pane still counts the
  commands it sent to each robot, every 5 s.
- **The show** (`crazy: true`): all robots stop, go crazy, and stop again; the
  sticks, A and X are ignored meanwhile. Each robot does its own random moves at
  the `turbo` speeds, not in sync with the others: mostly slides, also while
  turning, and some turns and shakes. Every move is undone, often only after
  others in between, so a robot stays within `crazy_reach` of its spot and ends
  about where it started. That is open loop: it does not see walls or other
  robots, and wheel slip is not corrected. Keep `crazy_reach` clear all around
  each robot, twice that between two of them. `pause` and `ramp` follow. There is no show for the first robot
  after a start.
- **Sound:** `scripts/christmass_music.py` plays `sounds/r2d2_frying.mp3` while
  the robots go crazy and cuts it when they freeze. Run it on the laptop, not in
  the container, in a terminal of its own; it needs `ffplay` (ffmpeg):

  ```bash
  python3 scripts/christmass_music.py          # play along with the game
  python3 scripts/christmass_music.py --try    # hear 5 s of it now
  python3 scripts/christmass_music.py ~/Music/song.mp3 --start 50   # another file, from 50 s
  ```

  Every show starts it at `--start` s; `--volume` is 0 to 100. `joy_roulette`
  sends `PLAY <seconds>` and `STOP` as UDP to `127.0.0.1:5006`, which reaches the
  laptop from a container with `--network host`. Without the script the game is
  just silent.
- **Rumble:** the gamepad's own vibration motors. `joy_roulette` publishes
  `JoyFeedback` on `/joy_roulette/joy/set_feedback` and `joy_node` plays it.
  Nothing to feel? Press the F710's VIBRATION button, which switches it on and
  off. In Docker, `joy_node` needs write access to `/dev/input`.
- While no robot moves it sends nothing, so it does not override other
  `cmd_vel` publishers.

### Mocap pose and odom

`pose_filter` is the hero_mrs_control_stack node of the same name, copied
here and extended with odometry. It needs `motion_capture_tracking` running
(OptiTrack → `/poses`), which `herover.launch.py` starts. For each rigid body
on `/poses`, except names starting with `cf` (Crazyflies), it publishes:

| Topic | Type | Content |
|---|---|---|
| `/<name>/pose` | `geometry_msgs/PoseStamped` | the mocap pose, as received |
| `/<name>/odom` | `nav_msgs/Odometry` | same pose, plus a body-frame twist |
| TF `world` → `<name>` | `/tf` | same pose, so the odom's `child_frame_id` is a TF frame (`publish_tf`) |

```bash
ros2 run herover pose_filter
ros2 run herover pose_filter --ros-args -p publish_pose:=false   # odom only
```

The OptiTrack rigid body must be named like the robot's namespace
(`herover_1`). Both topics keep the mocap header (frame `world`). The odom's
`child_frame_id` is the rigid-body name, and its twist is in that **body**
frame, as ROS odometry and `cmd_vel` are: `linear.x` forward, `linear.y` left,
`angular.z` CCW. The body frame is the rigid body's in Motive, so its x axis
must point to the robot's front (see [Robot dimensions](#robot-dimensions)):
if it is off by some angle, the odom velocity is rotated by that angle and the
yaw is off by the same. Check it by driving straight forward: `linear.y`
should stay near zero. The robots send nothing back, so the velocity comes
from differencing consecutive mocap
poses, low-pass filtered (`velocity_tau`, default 0.05 s). If a body is not
seen for over `max_gap` (0.5 s), the estimate starts again. Covariances are
zero. Parameters: `exclude_prefixes` (default `[cf]`), `publish_pose`,
`publish_tf` (default `true`), `velocity_tau`, `max_gap`.

Run only one node that publishes `/<name>/pose`. When the stack's
`multi_agent.launch.py` runs with `support:=true`, its own `pose_filter`
already does, so start this one with `publish_pose:=false` (odom only).

### Launch everything

```bash
ros2 launch herover herover.launch.py
ros2 launch herover herover.launch.py teleop:=false publish_pose:=false
```

Starts `cmd_vel_bridge`, `motion_capture_tracking` (unless `mocap:=false`),
`pose_filter` and, unless `teleop:=false`, the gamepad teleop. Arguments:
`config_file` (robots YAML, default the installed `robots.yaml`), `mocap`
(default `true`), `mocap_config` (mocap settings file, default the installed
`config/motion_capture.yaml`), `publish_pose` (default `true`), `publish_tf`
(default `true`), `teleop`
(default `true`), `namespace` (robot the gamepad drives, default `herover_1`),
`joy_dev`.

The mocap driver is the one crazyswarm2 uses. Run only one: pass `mocap:=false`
here when the crazyflie or icuas26_finals launch already starts it. Its settings
(driver type, OptiTrack IP, ...) are in `config/motion_capture.yaml`, a copy of
icuas26_finals' file; pass `mocap_config:=<file>` for others. With that
file the driver exits with `NatNetSDK Error 3` if it cannot reach the OptiTrack
computer; the rest keeps running, so relaunch once it is reachable.

That file names the driver's TF frames `<name>_mocap`, e.g. `herover_1_mocap`.
The names on `/poses`, and so the topics and the odom's `child_frame_id`, stay
`herover_1`; `pose_filter` broadcasts `world` → `herover_1` at the same pose, so
both frames exist. With a mocap file whose TF frames are the bare names, pass
`publish_tf:=false` so the frame is not published twice.

The bridge sends every `cmd_vel` to the robots, so put them on blocks or
give them room before launching.

### Start script

```bash
cd ~/ros2_ws/src/herover/startup
bash start.sh                             # the map in config/robots.yaml
bash start.sh hard_maze_4x4               # another of hero_sim's image maps, this run only
bash start.sh path/to/my_map.yaml         # any map .yaml (map_server format)
bash start.sh hard_maze_4x4 teleop:=false publish_pose:=false
tmux kill-session -t herover              # stop
```

Like hero_sim's `start.sh`, it opens a tmux session (needs `tmuxinator`), here
called `herover`, with three panes:

| Pane | Runs |
|---|---|
| stack | `scripts/update_robot_ips.sh`, then `herover.launch.py`: bridge to every robot in `robots.yaml`, `pose_filter`, gamepad |
| map | hero_sim's `octomap.launch.py`: `/octomap_binary`, `/projected_map`, ... and the 2D `/map`, frame `world` |
| rviz | RViz with hero_sim's `config/sim.rviz`: TF (`world` → `herover_N`), the octomap and `/map`. hero_sim's robot meshes are not drawn, as its simulator does not run |

- The map is set in `config/robots.yaml`, next to the robots:

  ```yaml
  map:
    name: simple_maze_4x4   # one of hero_sim's image maps, or a map .yaml path relative to robots.yaml
    wall_height: 0.1        # m (default 0.1)
  ```

  A map name or `wall_height:=` on the command line overrides it for that run.
  The bridge ignores this section.
- The maps and the RViz config are hero_sim's own (`hero_sim/maps/`, image
  maps only, and `hero_sim/config/sim.rviz`), so hero_sim must be built in the
  same workspace. Its simulator is not started. The walls
  are map data only: no robot stops at them by itself.
- Run it with the workspace sourced. Every pane sources that workspace's
  `install/setup.bash` again before its command, as a tmux server that is
  already running gives new panes its own environment, not the one you start
  from.
- Any other `name:=value` goes to `herover.launch.py`. As there, pass
  `publish_pose:=false` when the stack's own `pose_filter` runs, and
  `mocap:=false` when `motion_capture_tracking` already runs.
- The IPs found are written to a copy of `robots.yaml`,
  `/tmp/herover/robots.yaml`, which the bridge then uses. A robot that comes up
  later, or an edit to `config/robots.yaml`, needs the stack pane's command run
  again (Ctrl-C, up arrow, Enter).
- Stopping it sends no final zeros: a moving robot stops by its watchdog
  within 2 s.

The bridge sends every `cmd_vel` to the robots, so put them on blocks or give
them room before starting.

## Bring-up checklist

In steps 1 and 2 each command runs for 2 s and then the watchdog stops the
wheels; repeat it to keep them turning. Stop the bridge first, so it does not
send commands of its own in between.

The serial monitor runs at 115200 baud for an OpenRB and 1000000 for a Uno,
line ending Newline.

0. **Motors alone.** With the robot on blocks, upload the motor test:
   `firmware/herover_openrb_motor_test` or `firmware/herover_uno_motor_test`.
   After reset it runs each wheel forward then backward, one at a time (FL,
   FR, RL, RR), and then stops. Each wheel should roll the robot forward in
   its forward phase. The USB serial shows the wheel name (the OpenRB also
   shows the measured rpm; on the Uno, watch the wheels). The onboard LED
   blinks fast while the test runs and slowly once it is done. Re-flash the
   controller's normal firmware afterwards.
1. **Controller alone.** In the serial monitor send `CMD 0.05 0 0`: all
   four wheels roll forward. Try `CMD 0 0.05 0` (strafe left) and
   `CMD 0 0 0.5` (turn CCW), then `STOP`. If a wheel turns the wrong way, flip
   its `INVERT_*` in the controller's `config.h`, and keep the other copies
   in sync: `test/test_firmware_sync.py` lists them.
2. **ESP32 → controller.** From the host:
   `echo "CMD 1 0.05 0 0" | nc -u -w0 <esp32-ip> 5005`, then
   `echo "CMD 1 0 0 0" | nc -u -w0 <esp32-ip> 5005`. The ESP32's LED flashes
   for each command; so does a Uno's LED (pin 13).
3. **ROS 2.** Run the bridge and teleop as above, or
   `ros2 launch herover herover.launch.py`.
4. **Watchdog.** With the robot on blocks, drive it slowly and stop the bridge
   (Ctrl-C) while the wheels turn. They must stop within about 2 s. Repeat by
   cutting the ESP32's power (or, if a Uno powers it, unplugging the wire on
   Uno pin 8), and by stopping only the `cmd_vel` publisher.

### Uno troubleshooting

The Uno never hears the motors, so it cannot tell you what is wrong with
them. Go by what you see:

| Symptom | Check |
|---|---|
| No wheel moves, not even in the motor test | Battery on and switch closed (the Uno also runs from USB alone, the motors do not). DATA wire from Uno pin 1 to XL430 pin 3. Common GND. Motors set to 1 Mbps, Protocol 2.0, IDs 1–4: a factory motor (ID 1, 57600) ignores the Uno. |
| One wheel never moves | That motor's ID (the motor test shows which turn is missing) and the chain cables up to it. |
| Compile error `herover_uno is for an Arduino Uno R3 ...` | The IDE still has the ESP32 selected: choose board **Arduino Uno** and its port. |
| ESP32 LED flashes, Uno LED (pin 13) stays dark | Measure Uno pin 8 to Uno GND with everything on. **About 3.3 V:** the signal arrives; check `OPENRB_BAUD` is `19200` in the build on the ESP32. **About 0 V:** broken wire, wrong ESP32 pin, or no ESP32 GND → Uno GND. **About 5 V (4.8 V):** switch off. The wire is in pin 9, or the ESP32's GPIO17 is dead and the Uno's pull-up on pin 8 shows through. To tell: with the wire off the Uno, a working GPIO17 reads 3.3 V to ESP32 GND. A dead one: use another ESP32, or move the signal to GPIO25 (`OPENRB_TX_PIN 25`, and `OPENRB_RX_PIN 16`, in `config.h`). |
| No `link ok` line in the Uno monitor although commands are sent | Nothing readable arrives. This does not prove nothing arrives: a wrong baud gives garbage without line ends, which prints nothing either. Measure pin 8 as above. |
| `link ok … bad …` shows bad above 0 | Loose wire on pin 8, or the ESP32 not at 19200. If it only happens while driving: shorten the wire and run it next to the GND wire; failing that, one 74AHCT125 gate powered from 5 V between GPIO17 and pin 8. |
| The regulator next to the barrel jack is too hot to touch | Feed the ESP32 from its own 5 V buck converter ([Wiring: Arduino Uno](#wiring-arduino-uno)). |

## Units and speeds

Commands are real SI units now: `speed: 0.25` in a stack config means
0.25 m/s. The top speed is `MAX_WHEEL_RPM · 2π · WHEEL_RADIUS_M / 60`
(about 0.19 m/s with the 79 mm wheel at 45 rpm). Faster commands are
scaled down on all four wheels together, keeping the direction of travel.

## Replacing the ESP32 with a Raspberry Pi

The UART line protocol is the contract. An RPi wired to the same controller
pin (TX → RX, GND: OpenRB pin 13 or Uno pin 8) only has to write
`CMD <vx> <vy> <wz>\n` at the controller's baud (115200 for an OpenRB, 19200
for a Uno), e.g. a ROS 2 node on the RPi subscribing to `cmd_vel` and writing
to `/dev/serial0`. It must repeat the last command (10 Hz, like the bridge) or
the watchdog stops the robot. The controller firmware stays as it is.
