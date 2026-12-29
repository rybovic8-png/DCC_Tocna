# DCC Turntable Decoder (ESP32 + 28BYJ-48 + ULN2003)

A DIY NMRA DCC accessory decoder for a TT-scale model railway turntable (up to 24 positions at 15° intervals), built on an **ESP32 (38-pin / D1 R32)** and a **28BYJ-48** stepper motor with a **ULN2003** driver.

Inspired by Paco Cañada's DCC projects (*TT-F9152* and his recent ESP32 designs).

## Documentation & Files
* **[User & Service Manual (English PDF)](./Manual_DCC_Tocna_ESP32_EN.pdf)** – Complete schematic, pinout, relay wiring, CV table, and Rocrail setup.
* **[Uživatelský a servisní manuál (Česky PDF)](./Manual_DCC_Tocna_ESP32_CZ.pdf)**
* **[Firmware (`DCC_Dekoder_Tocna_ESP32.ino`)](./DCC_Dekoder_Tocna_ESP32.ino)**

## Schematic
![Schematic](./Tocna%20ESP32.jpg)

## Key Features
* **Up to 24 Track Positions (15° spacing):** Select active tracks directly in the `trackBaseSteps[]` array; consecutive DCC accessory addresses are assigned automatically.
* **Flexible Mechanics:** Supports both gear-driven turntables with a slip ring (configurable tooth count in code) and direct 1:1 coupling.
* **Shortest Path & Anti-Backlash:** Always rotates via the shortest route (max 180°) and compensates for gearbox play when approaching counter-clockwise.
* **Automatic Bridge Polarity Reversal:** Drives a dual-coil latching relay (**Hongfa HFD2/005-S-L2-D**) with 50 ms pulses when rotating 180° (`Front` / `Back`).
* **Smart 3-Button Local Control:** Short press switches tracks or rotates 180°; long press enables single-step fine jogging or triggers homing via a **KY-003 Hall sensor**.
* **NMRA DCC & CV Direct:** Supports block accessory addressing (`CV1`/`CV9`), Rocrail *Multiport* protocol, and CV tuning (`CV240` Backlash, `CV241/242` Home offset, `CV243` Speed).

## Pinout (ESP32 38-pin / D1 R32)

| GPIO | Function | Connection |
| :--- | :--- | :--- |
| **GPIO 27** | `DCC_PIN` | 6N137 optocoupler output (pin 6) + 1.5kΩ pull-up to 3.3V |
| **GPIO 16, 17, 25, 26** | `MOTOR_IN1..4` | ULN2003 stepper driver (`IN1`–`IN4`) |
| **GPIO 13** | `HOME_SENSOR_PIN` | KY-003 Hall sensor (with 4.7kΩ pull-up to 3.3V + 10nF filter) |
| **GPIO 14 / 18** | `RELAY_FRONT / BACK` | Via 1kΩ + BC337 transistors to HFD2 latching relay coils |
| **GPIO 19 / 21 / 22** | `BUTTON_LEFT / RIGHT / TURN` | Manual pushbuttons (active LOW) |
| **GPIO 23** | `POSITION_LED` | Position reached indicator / S88 feedback output |
| **GPIO 2** | `ACK_TEST_LED` | Onboard LED (CV programming ACK blink) |

## Libraries Used
* `NmraDcc`
* `AccelStepper`
* `EEPROM` (ESP32 core)
