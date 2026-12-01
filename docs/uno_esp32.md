# Uno + ESP32 robot

```
laptop ──WiFi──► ESP32 ──pin 8, 19200 baud──► Arduino Uno ──pin 1──► 4× XL430
```

Robot **on blocks** whenever the battery is on.

## 0. You need

- [ ] Arduino Uno R3 (a clone or a Nano works too)
- [ ] ESP32 dev board (NodeMCU-32S)
- [ ] 4× XL430 **already set up** (IDs 3/4/1/2, 1 Mbps): [motors.md](motors.md).
      The Uno cannot set them up.
- [ ] 4 X-series 3-pin cables: 1 to cut in half for the lead, 3 for the chain
- [ ] 3S battery with a switch, jumper wires, multimeter
- [ ] Optional: one 220–470 Ω resistor

## 1. Laptop setup (once)

1. Install **Arduino IDE 2**.
2. **File → Preferences → Additional boards manager URLs**, add:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. **Boards Manager**: install **esp32** by Espressif. (The Uno is built in.)
4. **Library Manager**: install **AltSoftSerial** by Paul Stoffregen.
5. Linux, once: `sudo usermod -aG dialout $USER`, then log out and in.
6. WiFi password file:
   ```bash
   cp firmware/herover_esp32/secrets.example.h firmware/herover_esp32/secrets.h
   ```
   Put the WiFi name and password in `secrets.h`. Never commit it.

> The IDE has one board selection for all sketches. **Re-select the board
> every time** you switch between Uno and ESP32.

## 2. Wiring

![Uno + ESP32 wiring](images/wiring_uno.svg)

| # | From | To |
|---|---|---|
| 1 | Battery + (after the switch) | Uno **VIN** (or barrel jack) |
| 2 | Battery + (after the switch) | XL430 lead **pin 2** (VDD) |
| 3 | Battery − | Uno **GND** |
| 4 | Battery − | XL430 lead **pin 1** (GND) |
| 5 | Uno **pin 1** (`TX→1`) | XL430 lead **pin 3** (DATA), optionally through 220–470 Ω |
| 6 | ESP32 **TX2** (GPIO17) | Uno **pin 8** |
| 7 | ESP32 **GND** | Uno **GND** |
| 8 | Uno **5V** | ESP32 **VIN** (marked `5V` on some boards) |

XL430 connector pins (both ports identical):

<img src="images/xl430_pinout.jpg" alt="XL430 connector pinout: pin 1 GND, pin 2 VDD, pin 3 DATA" width="460">

**The motor lead:** cut one X-series cable in half. Battery disconnected,
find which wire is connector pin 1, 2 and 3 with the multimeter's beep mode
and label them GND / VDD / DATA. Plug the connector into any free port of
the first motor, then chain the other three (any order).

> ⚠️ **Uno pin 8, NOT pin 9.** They are right next to each other. Pin 9
> puts 5 V on the ESP32's GPIO17 and kills it.
>
> ⚠️ **ESP32 VIN, never its 3V3 pin.**
>
> ⚠️ **Before plugging the ESP32's USB in**, unplug the wire on its VIN pin
> (one power source at a time).
>
> Keep Uno **pins 0, 9 and 10 free**.

## 3. Flash and test

Do the steps in order. Each ends with a check: don't go on until it passes.

### Step 1: motor test (ESP32 not connected yet)

1. Wire rows **1 to 5** only.
2. Battery **on**, then plug the Uno into the laptop.
3. Open `firmware/herover_uno_motor_test/herover_uno_motor_test.ino`.
4. Board **Arduino Uno**, port `/dev/ttyACM0` (clones: `/dev/ttyUSB0`). **Upload**.
   - ✅ Within about 2 s the wheels go stiff. 3 s later **FL, FR, RL, RR**
     each turn 2 s forward and 2 s back. Each forward phase pushes the robot
     forward. The Uno's **L** LED blinks slowly when done.
   - ❌ Wrong wheel / wrong direction / no wheel: [motors.md, step 6](motors.md#6-test).

### Step 2: Uno firmware

1. Open `firmware/herover_uno/herover_uno.ino`. Board **Arduino Uno**. **Upload**.
2. **Serial Monitor**: **1000000** baud, line ending **Newline**.
   - ✅ `herover_uno ready: ESP32 on pin 8 at 19200 baud ...`
     (stray symbols around it are motor packets: normal)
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
   #define ROBOT_ID 4          // your robot id
   #define OPENRB_BAUD 19200   // Uno robot: 19200
   ```
3. ESP32 **off the robot** (or its VIN wire unplugged), on USB.
4. Open `firmware/herover_esp32/herover_esp32.ino`. Board **NodeMCU-32S**
   (or **ESP32 Dev Module**). **Upload**.
5. Serial Monitor at **115200**.
   - ✅ `WiFi up: herover-<id>  ip <addr>  udp port 5005`. Note the IP.
6. Multimeter, ESP32 still on USB: pin **TX2** (GPIO17) to ESP32 **GND**.
   - ✅ about **3.3 V**
   - ❌ 0 V or jumping around: that GPIO17 is dead. Use another ESP32.
7. Undo your edit so it is not committed:
   ```bash
   git restore firmware/herover_esp32/config.h
   ```

### Step 4: connect ESP32 to Uno

1. Battery **off**, ESP32 USB **unplugged**.
2. Wire rows **6, 7, 8**. Double-check: **pin 8**, not pin 9.
3. Battery **on**. Multimeter: Uno **pin 8** to Uno **GND**.
   - ✅ about **3.3 V**
   - ❌ about **5 V**: **switch off now**. The wire is in pin 9, or GPIO17 is dead.
   - ❌ about **0 V**: broken wire, wrong ESP32 pin, or GND row 7 missing.

### Step 5: drive over WiFi

Laptop on the robots' WiFi:

```bash
echo "CMD <id> 0.05 0 0" | nc -u -w0 herover-<id>.local 5005    # or the ESP32's IP
```

- ✅ Wheels roll forward for 2 s. ESP32 blue LED and Uno **L** LED flash.

**Link check (recommended):** Uno on the laptop, Serial Monitor at 1000000
(opening it resets the Uno: wait for `ready`). Then send 600 zero commands:

```bash
for i in $(seq 600); do echo "CMD <id> 0 0 0" | nc -u -w0 herover-<id>.local 5005; sleep 0.05; done
```

- ✅ Every 5 s the Uno prints `link ok N bad 0`. `bad` stays **0**.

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
5. **Heat check:** after 10 minutes of driving, touch the small regulator
   next to the Uno's barrel jack.
   - ❌ Too hot to keep a finger on: power the ESP32 from its own 5 V buck
     converter instead of the Uno's 5V pin.

## Troubleshooting

| Problem | Check |
|---|---|
| No wheel moves, even in the motor test | Battery on and switch closed (the Uno runs on USB alone, the motors don't). Row 5 (pin 1 → DATA). Common GND. Motors set up ([motors.md](motors.md)). |
| One wheel never moves | That motor's ID, and the chain cables up to it. |
| Compile error `herover_uno is for an Arduino Uno R3 ...` | Board is still ESP32: select **Arduino Uno**. |
| ESP32 LED flashes, Uno **L** LED stays dark | Measure Uno pin 8 (step 4). If 3.3 V: `OPENRB_BAUD` was not `19200` when the ESP32 was flashed. |
| `link ok … bad …` with bad above 0 | Loose wire on pin 8, or ESP32 not at 19200. Shorten the wire and run it next to the GND wire. |
| Regulator next to the barrel jack too hot | Separate 5 V buck converter for the ESP32. |

More detail: main [README](../README.md#uno-troubleshooting).
