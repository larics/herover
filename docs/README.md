# herover build guides

Step-by-step instructions to build and flash a herover. For the why behind
each step, see the [full reference](reference.md).

## Do these in order

1. **[Motors](motors.md)**: set up the four XL430s (ID, baud) and mount them.
2. **Build the robot**, one of:
   - **[Uno + ESP32 robot](uno_esp32.md)**
   - **[OpenRB-150 + ESP32 robot](openrb_esp32.md)**
3. **Drive it with ROS 2**: last step of the robot guide.

## Which robot is it?

| Board between the ESP32 and the motors | Guide |
|---|---|
| Arduino Uno R3 (or clone, or Nano) | [uno_esp32.md](uno_esp32.md) |
| ROBOTIS OpenRB-150 | [openrb_esp32.md](openrb_esp32.md) |

Both kinds use the same motors, the same ESP32 sketch and the same ROS 2
side. They drive together.

## Rules for every guide

- **Robot on blocks** (wheels off the ground) whenever the battery is on.
- **Battery off** while you change wires.
- XL430 connector pins: **1 GND, 2 VDD, 3 DATA**. Go by pin number, not
  wire colour:

  <img src="images/xl430_pinout.jpg" alt="XL430 connector pinout: pin 1 GND, pin 2 VDD, pin 3 DATA" width="460">

- Every robot needs its **own robot id** (see `config/robots.yaml`).
- Never commit `firmware/herover_esp32/secrets.h` (WiFi password).
