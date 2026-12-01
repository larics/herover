# XL430 motors: IDs, baud, mounting, wiring

Do this **once per motor**, before building either kind of robot. The
settings are stored in the motor, so a set-up motor works in any herover.

## 1. Settings

| Setting | Value on herover | Factory value |
|---|---|---|
| Motor | XL430-W250-T | |
| ID | **3** FL, **4** FR, **1** RL, **2** RR | 1 |
| Baud rate | **1 Mbps** (register value `3`) | 57600 (value `1`) |
| Protocol | **2.0** | 2.0 |
| Operating mode | leave it: the firmware sets velocity mode at every boot | position |
| Velocity Limit | leave it | 265 (60.7 rpm) |

Change only **ID** and **Baud Rate**. Leave every other setting as it is.

## 2. Connector pinout

Every XL430 has two identical 3-pin ports (JST EH). Use either one; the
other passes power and data on to the next motor.

![XL430 pinout: pin 1 GND, pin 2 VDD, pin 3 DATA](images/xl430_pinout.jpg)

| Pin | Signal |
|---|---|
| 1 | GND |
| 2 | VDD (battery +) |
| 3 | DATA |

Wire colours differ between cables: always go by the pin number on the
connector, and check with a multimeter (beep mode) before powering up.

## 3. Set up each motor (DYNAMIXEL Wizard)

You need an **OpenRB-150** (or a U2D2), the battery, and one X-series cable.
**An Uno cannot do this**, so Uno robots need their motors set up here first.

**A. Turn the OpenRB into a USB adapter** (once)

1. Arduino IDE 2: board **OpenRB-150** (install it as in
   [openrb_esp32.md, step 1](openrb_esp32.md#1-laptop-setup-once)).
2. **File → Examples → OpenRB-150 → usb_to_dynamixel**. Upload.
3. Close the Arduino Serial Monitor (Wizard needs the port).

**B. Each motor, one at a time**

All new motors are ID 1, so **connect only one motor**.

1. Battery off. Plug **one** XL430 into the OpenRB's DYNAMIXEL port.
2. Battery on (USB alone does not power the motors). OpenRB on USB.
3. Open **DYNAMIXEL Wizard 2.0**
   ([download](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/)).
4. **Options** (gear icon) → Scan:
   - Protocol: **2.0**
   - Port: the OpenRB (`/dev/ttyACM0`)
   - Baud rate: tick **57600** and **1000000**
   - ID range: 0 to 10 (faster)
5. **Scan**. The motor shows up (new motor: ID 1 at 57600). Click it.
6. **Torque Enable** (address 64) must be **0**. Otherwise you cannot save.
7. **ID** (address 7): set the wheel's ID (FL 3, FR 4, RL 1, RR 2). **Save**.
8. **Baud Rate** (address 8): set **3** (1 Mbps). **Save**. The motor
   disappears from the list: normal.
9. **Scan** again.
   - ✅ Found at **1000000** with its new ID.
10. Put tape on the motor with its ID and wheel (e.g. `3 FL`). Next motor.

**C. Final check**: plug all four in a chain and scan at 1000000 only.
✅ IDs 1, 2, 3, 4 are all found.

## 4. Where each motor goes

![Motor IDs seen from above: FL 3, FR 4, RL 1, RR 2](images/motor_layout.svg)

- **FL = 3, FR = 4, RL = 1, RR = 2**, seen from above with the front up.
- Right-side motors are mounted **mirrored**. The firmware already flips them
  (`INVERT_FR`, `INVERT_RR` = `true`).
- Seen from above, the top rollers form an **X**: each points at the robot
  centre. If not, wheels are on the wrong corners: FL and RR are one type,
  FR and RL the other.
- Mount every robot the same way. All robots of a kind run the same
  firmware, so a different mounting means a wheel turning backward.

## 5. Wire the chain

```
controller ──► XL430 ══ XL430 ══ XL430 ══ XL430      (any order)
```

- The IDs address the motors, so the chain order does not matter.
- **OpenRB robot:** a standard X-series cable from the OpenRB's DYNAMIXEL
  port into the first motor. See [openrb_esp32.md](openrb_esp32.md#2-wiring).
- **Uno robot:** a lead made from half a cable. Pin 1 to GND, pin 2 to
  battery +, pin 3 to Uno pin 1 (pins as in the
  [pinout above](#2-connector-pinout)). See [uno_esp32.md](uno_esp32.md#2-wiring).

## 6. Test

Flash the motor test of your robot kind (in its guide). It turns **FL, FR,
RL, RR** in that order, each 2 s forward then 2 s back.

| You see | Fix |
|---|---|
| ✅ Each wheel in turn, its forward phase pushes the robot forward | done |
| The wrong wheel turns (e.g. RL when FL is announced) | Motor IDs swapped: swap the motors or redo their IDs |
| A wheel turns backward in its forward phase | Motor mounted the wrong way round: remount it like on the other robots |
| A wheel never turns | Its ID or baud is wrong (scan it), or a loose cable up to it |
| No wheel turns | Battery off, DATA wire, or motors still at factory settings (ID 1, 57600) |

## Changing the baud rate (don't)

Every motor-driving sketch has `DXL_BAUD 1000000`: `herover_openrb/config.h`,
`herover_uno/config.h` and both motor tests. To use another baud, change all
four. `test/test_firmware_sync.py` fails if they differ.
