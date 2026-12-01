# OpenRB-150 + ESP32 robot

```
laptop ──WiFi──► ESP32 ──pin 13, 115200 baud──► OpenRB-150 ──DYNAMIXEL port──► 4× XL430
```

Robot **on blocks** whenever the battery is on.

## 0. You need

- [ ] ROBOTIS OpenRB-150
- [ ] ESP32 dev board (NodeMCU-32S)
- [ ] 4× XL430 set up (IDs 3/4/1/2, 1 Mbps): [motors.md](motors.md). This
      OpenRB can do that.
- [ ] 4 X-series 3-pin cables (as bought, not cut)
- [ ] 3S battery with a switch
- [ ] 5 V for the ESP32: USB power bank or a 5 V buck converter
- [ ] 2 jumper wires, multimeter

## 1. Laptop setup (once)

1. Install **Arduino IDE 2**.
2. **File → Preferences → Additional boards manager URLs**, add both (one
   per line):
   ```
   https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
   Click **OK** and wait for the download to finish.
3. **Boards Manager**: install **OpenRB-150** by ROBOTIS and **esp32** by Espressif.
4. **Library Manager**: install **Dynamixel2Arduino**.
5. Linux, once: `sudo usermod -aG dialout $USER`, then log out and in.
6. WiFi password file:
   ```bash
   cp firmware/herover_esp32/secrets.example.h firmware/herover_esp32/secrets.h
   ```
   Put the WiFi name and password in `secrets.h`. Never commit it.

> The IDE has one board selection for all sketches. **Re-select the board
> every time** you switch between OpenRB-150 and ESP32.

## 2. Wiring

![OpenRB-150 + ESP32 wiring](images/wiring_openrb.svg)

| # | From | To |
|---|---|---|
| 1 | Battery + / − (through the switch) | OpenRB **power input** (+ / − as marked on the board) |
| 2 | OpenRB **DYNAMIXEL port** | first XL430, with a standard X-series cable |
| 3 | XL430 | XL430 ══ XL430 ══ XL430 (daisy chain, any order) |
| 4 | ESP32 **TX2** (GPIO17) | OpenRB **pin 13** (RX) |
| 5 | ESP32 **GND** | OpenRB **GND** |
| 6 | 5 V supply (power bank / buck converter) | ESP32 **USB** or **VIN** |

The motor cables are standard (OpenRB and XL430 use the same connector), so
no pin work. For reference, the XL430 connector pins:

<img src="images/xl430_pinout.jpg" alt="XL430 connector pinout: pin 1 GND, pin 2 VDD, pin 3 DATA" width="460">

> ⚠️ **Power on the OpenRB first, then the ESP32.** Otherwise the OpenRB
> does not start cleanly and needs its reset button.
>
> ⚠️ **Don't power the ESP32 from the OpenRB's 5 V pin** (150 mA max, too
> little for WiFi).
>
> Leave ESP32 RX and OpenRB pin 14 (TX) unconnected. No level shifter: both
> boards are 3.3 V.

## 3. Flash and test

Do the steps in order. Each ends with a check: don't go on until it passes.

### Step 1: motor test (ESP32 not connected yet)

1. Wire rows **1 to 3** only.
2. Battery **on**, then plug the OpenRB into the laptop.
3. Open `firmware/herover_openrb_motor_test/herover_openrb_motor_test.ino`.
4. Board **OpenRB-150**, port `/dev/ttyACM0`. **Upload**. Open the
   **Serial Monitor** at **115200** right away.
   - ✅ `FL (id 3): ok`, `FR (id 4): ok`, `RL (id 1): ok`, `RR (id 2): ok`
   - ✅ Then **FL, FR, RL, RR** each turn 2 s forward and 2 s back, with
     `measured` close to 40 rpm. Each forward phase pushes the robot forward.
   - ❌ `not found, skipped`, wrong wheel, wrong direction:
     [motors.md, step 6](motors.md#6-test).

### Step 2: OpenRB firmware

1. Open `firmware/herover_openrb/herover_openrb.ino`. Board **OpenRB-150**. **Upload**.
2. **Serial Monitor**: **115200** baud, line ending **Newline**.
   - ✅ `herover_openrb ready`, and **no** `DXL id N not found` line.
3. Type each command (it runs for 2 s, then the robot stops by itself):

   | Send | Robot |
   |---|---|
   | `CMD 0.05 0 0` | ✅ drives forward |
   | `CMD 0 0.05 0` | ✅ strafes left |
   | `CMD 0 0 0.5` | ✅ turns left (CCW) |
   | `STOP` | ✅ stops |

### Step 3: ESP32 firmware

1. Pick a **robot id** that no robot in `config/robots.yaml` uses.
2. Edit `firmware/herover_esp32/config.h`:
   ```c
   #define ROBOT_ID 4           // your robot id
   #define OPENRB_BAUD 115200   // OpenRB robot: 115200
   ```
3. ESP32 on USB (not wired to the robot yet).
4. Open `firmware/herover_esp32/herover_esp32.ino`. Board **NodeMCU-32S**
   (or **ESP32 Dev Module**). **Upload**.
5. Serial Monitor at **115200**.
   - ✅ `WiFi up: herover-<id>  ip <addr>  udp port 5005`. Note the IP.
6. Undo your edit so it is not committed:
   ```bash
   git restore firmware/herover_esp32/config.h
   ```

### Step 4: connect ESP32 to OpenRB

1. Battery **off**, ESP32 unpowered.
2. Wire rows **4, 5, 6**.
3. Battery **on** (OpenRB), **then** the ESP32's 5 V.
   - ✅ OpenRB prints `herover_openrb ready` without a reset press.

### Step 5: drive over WiFi

Laptop on the robots' WiFi:

```bash
echo "CMD <id> 0.05 0 0" | nc -u -w0 herover-<id>.local 5005    # or the ESP32's IP
```

- ✅ Wheels roll forward for 2 s. The ESP32's blue LED flashes.

## 4. Add to ROS 2 and drive

1. Add the robot to `config/robots.yaml`:
   ```yaml
     - id: 4
       namespace: herover_4
       host: herover-4.local
   ```
   In Docker the `.local` names don't resolve: run
   `scripts/update_robot_ips.sh` there, or write the ESP32's IP as `host`.
2. Build and start (bridge + gamepad):
   ```bash
   colcon build --packages-select herover --symlink-install && source install/setup.bash
   ros2 launch herover herover.launch.py mocap:=false namespace:=herover_4
   ```
3. Gamepad (Logitech F710, back switch on **X**): **hold LB**, left stick
   drives, right stick turns. RB with LB = faster.
4. **Watchdog check:** while the wheels turn, stop the launch (Ctrl-C).
   - ✅ Wheels stop within about 2 s.

## Troubleshooting

| Problem | Check |
|---|---|
| `DXL id N not found` at boot | That motor's ID / baud ([motors.md](motors.md)), its cable, battery on. |
| OpenRB only runs after pressing reset | Power order: OpenRB first, then ESP32. |
| ESP32 LED flashes, robot doesn't move | `OPENRB_BAUD` was not `115200` when the ESP32 was flashed. Row 4 on pin 13, row 5 GND. |
| ESP32 LED doesn't flash | ESP32 Serial Monitor (115200): `rx 0` = wrong IP or laptop not on its WiFi; `wrong_id` rising = wrong id in the command. |
| Wheel turns the wrong way | [motors.md, step 6](motors.md#6-test). |

More detail: main [README](../README.md).
