# Real-Time Force Feedback Mechatronic Control System for a Racing Simulator

> [!WARNING]
> **🚧 Documentation is under way.** This project is in active development and this README is incomplete. Some sections are placeholders, some details are still being confirmed against the hardware, and file names, wiring or code may change. Treat everything here as a work in progress.

A DIY direct-drive sim racing rig built from 3D-printed parts, a repurposed hoverboard motor, low-cost sensors and microcontrollers. It has four parts:

- **Direct-drive force-feedback base**: a 36 V hoverboard BLDC motor driven by an **ODESC V4.2** (ODrive-compatible) controller using field-oriented control, with an **AS5047P** 14-bit absolute encoder. There is no belt or gearbox.
- **Steering wheel**: a GT3-style wheel with interchangeable handles, two paddle shifters and a 1.3" OLED display, connected to the base by **CAN bus** through a custom **flat-cable clockspring**.
- **Pedal set**: a spring-loaded **throttle** that measures position (AS5600 magnetic encoder) and a **brake** that measures force (elastomer, two load cells and an HX711).
- **Control software**: Arduino firmware for the Pro Micro nodes, plus Python tools that set up the motor controller and run a real-time torque loop with force-feedback effects.

<p align="center">
  <img src="hardware/steering_wheel/media/steering_wheel_prototype.jpg" alt="GT3-style steering wheel prototype" width="80%">
</p>
<p align="center">
  <img src="hardware/force_feedback/media/force_feedback_prototype.jpg" alt="Direct-drive motor with wheel-side supports and encoder" width="30%">
  <img src="hardware/throttle/media/throttle_prototype_perspective.jpg" alt="Throttle pedal prototype" width="26%">
  <img src="hardware/brake/media/brake_prototype.png" alt="Brake pedal prototype" width="30%">
</p>
<p align="center"><em>Steering wheel (top). Force-feedback motor, throttle and brake (bottom).</em></p>

---

## Table of Contents

- [System Overview](#system-overview)
- [Repository Structure](#repository-structure)
- [Hardware](#hardware)
  - [Force-Feedback Base](#force-feedback-base)
  - [Steering Wheel](#steering-wheel)
  - [Throttle Pedal](#throttle-pedal)
  - [Brake Pedal](#brake-pedal)
- [Software](#software)
  - [Force-Feedback Control](#force-feedback-control)
  - [Sim Racing Manager Firmware](#sim-racing-manager-firmware)
- [Getting Started](#getting-started)
- [Project Status and Roadmap](#project-status-and-roadmap)

---

## System Overview

```mermaid
flowchart LR
    subgraph Wheel["Steering wheel (rotating)"]
        SW["2 × paddle shifter<br/>microswitches"] --> WOB["Pro Micro<br/>wheel_on_board"]
        OLED["1.3&quot; OLED (I²C)"] --- WOB
        WOB --> CAN1["MCP2515 + TJA1050"]
        ENC["AS5047P encoder"]
    end

    CS{{"FFC clockspring<br/>12 conductors"}}

    subgraph Base["Base (stationary)"]
        CAN2["MCP2515 + TJA1050"] --> BS["Pro Micro<br/>base_side"]
        HX["HX711 + 2 × load cells<br/>(brake)"] --> BS
        AS["AS5600<br/>(throttle)"] --> BS
        ODR["ODESC V4.2<br/>(FOC)"] --> MOT["36 V hoverboard<br/>BLDC motor"]
    end

    CAN1 -- "CAN 500 kbps" --> CS
    ENC -- "SPI" --> CS
    CS --> CAN2
    CS --> ODR
    BS -- "USB serial (CSV)" --> PC["PC"]
    PC -- "USB: torque commands" --> ODR
```

The motor's stator shaft is fixed to the base and the rotor turns the wheel. Everything on the wheel, including the encoder, rotates with it. A **12-conductor flat flexible cable (FFC) clockspring** carries the encoder SPI lines, power and CAN between the rotating and stationary sides, so no wires twist and there are no slip rings.

| Subsystem | Sensor / actuator | Controller | Interface |
| --- | --- | --- | --- |
| Force feedback | 36 V hoverboard BLDC + AS5047P (14-bit) | ODESC V4.2 | SPI (encoder), USB (PC) |
| Steering wheel | 2 × microswitches, 1.3" 128×64 OLED | Pro Micro (`wheel_on_board`) | GPIO, I²C, CAN to the base |
| Throttle | AS5600 magnetic rotary encoder (12-bit) | Pro Micro (`base_side`) | I²C |
| Brake | 2 × 50 kg load cells into HX711 (24-bit ADC) | Pro Micro (`base_side`) | HX711 2-wire clock/data |

---

## Repository Structure

```
.
├── hardware/
│   ├── force_feedback/
│   │   ├── force_feedback.md      # Motor mounts, clockspring, wiring
│   │   ├── media/
│   │   └── step/                  # CAD parts (STEP)
│   ├── steering_wheel/
│   │   ├── steering_wheel.md      # Hub, shifters, handles, electronics
│   │   ├── media/
│   │   └── step/
│   ├── throttle/
│   │   ├── throttle.md
│   │   ├── media/
│   │   └── step/
│   └── brake/
│       ├── brake.md
│       ├── media/
│       └── step/
└── software/
    ├── force_feedback/            # Python: controller setup, effects, torque loop
    │   ├── check_env.py
    │   ├── test_as5047.py
    │   ├── calibrate_motor.py
    │   ├── ffb_config.py
    │   ├── ffb_effects.py
    │   └── ffb_loop.py
    └── sim_racing_manager/
        └── firmware/
            ├── wheel_on_board/    # CAN sender in the steering wheel
            └── base_side/         # CAN receiver + pedal sensors, USB output
```

---

## Hardware

All structural parts are designed for 3D printing and provided as **STEP** files.

### Force-Feedback Base

<p>
  <img src="hardware/force_feedback/media/force_feedback_base_cad.png" alt="Base-side CAD view" width="48%">
  <img src="hardware/force_feedback/media/force_feedback_wheel_cad.png" alt="Wheel-side CAD view" width="48%">
</p>

A **direct-drive** unit built around a repurposed **36 V hoverboard hub motor**. Hub motors turn the usual layout inside out: the stator shaft stays still and the outer rotor spins. So the mounting works like this:

- **Base-side supports** are two blocks shaped to the stator shaft. They clamp the shaft to the base so it cannot turn under torque.
- **Wheel-side supports** bolt to the rotor, wrap around part of the motor housing, and pass torque straight to the steering wheel. They also provide the mounting interface for interchangeable wheels.
- **Encoder:** the stator shaft is extended through a hole on the wheel side and carries the encoder magnet. The **AS5047P** sensor rotates with the wheel on its own mount and measures the angle between rotor and stator.

#### Clockspring

<p>
  <img src="hardware/force_feedback/media/clockspring_assembly.png" alt="Clockspring assembly" width="48%">
  <img src="hardware/force_feedback/media/clockspring_exploded.png" alt="Clockspring exploded view" width="48%">
</p>

The rotating side needs power, CAN and encoder SPI, and normal wires would twist. A **clockspring cassette** solves this. The wheel supports form its rotating inner surface and the clockspring support forms its fixed outer surface. A 12-pin FFC is coiled in the ring-shaped gap between them, so it winds and unwinds as the wheel turns. There are no sliding contacts. The cable length sets the maximum steering rotation.

<p>
  <img src="hardware/force_feedback/media/clockspring_prototype_side.jpg" alt="Clockspring prototype, side view" width="42%">
  <img src="hardware/force_feedback/media/clockspring_prototype_perspective.jpg" alt="Clockspring with FFC adapter boards" width="48%">
</p>

| Clockspring group | Conductors | Signals |
| --- | --- | --- |
| AS5047P to ODESC | 6 | VCC, GND, CS, SCK, MISO, MOSI |
| Steering wheel power and CAN | 6 | GND, CANH, GND, CANL, GND, VCC |

Ground conductors sit between the CAN lines to reduce crosstalk.

| Part | Specification |
| --- | --- |
| Flat flexible cable | 12-pin, 1.0 mm pitch, 500 mm, Type A |
| Adapter boards (×2) | FFC/FPC to DIP, 12-pin, 1.0 mm to 2.54 mm |

#### Motor Controller and Encoder

<p>
  <img src="hardware/force_feedback/media/as5047p_encoder.png" alt="AS5047P encoder module" width="36%">
  <img src="hardware/force_feedback/media/odesc_v4_2.png" alt="ODESC V4.2 motor controller" width="46%">
</p>

The AS5047P gives **14-bit absolute position** (16,384 counts per revolution) to the **ODESC V4.2** over SPI. The ODESC uses it for **field-oriented control**, regulating motor current to produce torque in both directions. The same position reading is the steering angle used by the force-feedback effects.

| Component | CAD file |
| --- | --- |
| Left base support | [`wheel_base_left.step`](hardware/force_feedback/step/wheel_base_left.step) |
| Right base support | [`wheel_base_right.step`](hardware/force_feedback/step/wheel_base_right.step) |
| Left wheel support | [`wheel_support_left.step`](hardware/force_feedback/step/wheel_support_left.step) |
| Right wheel support | [`wheel_support_right.step`](hardware/force_feedback/step/wheel_support_right.step) |
| Encoder mount | [`encoder_fixer.step`](hardware/force_feedback/step/encoder_fixer.step) |
| Clockspring support | [`clock_spring_support.step`](hardware/force_feedback/step/clock_spring_support.step) |

📄 Full details: [`hardware/force_feedback/force_feedback.md`](hardware/force_feedback/force_feedback.md)

### Steering Wheel

<p>
  <img src="hardware/steering_wheel/media/steering_wheel_front_cad.png" alt="Steering wheel front CAD" width="48%">
  <img src="hardware/steering_wheel/media/steering_wheel_rear_cad.png" alt="Steering wheel rear CAD with hub and paddles" width="48%">
</p>

A **GT3-style wheel**, inspired by the Ferrari 296, made of a central **hub** and two **interchangeable handles**. The handles have no electronics and attach through a common interface, so you can fit a different wheel shape without changing the shifters, display or electronics.

**Paddle shifters:** each paddle is a lever pivoting on the hub with about **8° of travel**. A small spring returns it, and a microswitch registers the shift. The two paddles work independently, one for upshift and one for downshift.

<p>
  <img src="hardware/steering_wheel/media/wheel_hub_front_cad.png" alt="Wheel hub front CAD" width="48%">
  <img src="hardware/steering_wheel/media/wheel_hub_rear_cad.png" alt="Wheel hub rear CAD with shifter pivots" width="48%">
</p>

<p>
  <img src="hardware/steering_wheel/media/wheel_hub_prototype.jpg" alt="Printed hub with OLED, switches and wiring" width="58%">
  <img src="hardware/steering_wheel/media/wheel_hub_side_prototype.jpg" alt="Hub and shifter, side view" width="34%">
</p>

**Electronics:** an onboard Pro Micro reads the two microswitches, drives a **1.3" 128×64 OLED** over I²C (SDA pin 2, SCL pin 3), and talks to the base over CAN through the clockspring.

| Component | CAD file |
| --- | --- |
| Wheel hub | [`wheel_hub.step`](hardware/steering_wheel/step/wheel_hub.step) |
| Shifter paddle | [`shifter.step`](hardware/steering_wheel/step/shifter.step) |
| Left handle | [`handle_left.step`](hardware/steering_wheel/step/handle_left.step) |
| Right handle | [`handle_right.step`](hardware/steering_wheel/step/handle_right.step) |

📄 Full details: [`hardware/steering_wheel/steering_wheel.md`](hardware/steering_wheel/steering_wheel.md)

### Throttle Pedal

<p>
  <img src="hardware/throttle/media/throttle_assembly.png" alt="Throttle CAD assembly" width="38%">
  <img src="hardware/throttle/media/throttle_prototype_side.jpg" alt="Throttle prototype, side view" width="48%">
</p>

A hinged lever. The pedal pivots on the base and is held up by a telescoping arm with an **adjustable spring**, which resists pressing and returns the pedal. An **AS5600 magnetic encoder** at the pivot reads the absolute pedal angle without contact, using a magnet fixed to the pivot shaft.

<img src="hardware/throttle/media/throttle_encoder.png" alt="AS5600 encoder at the pedal pivot" width="45%">

| Component | CAD file |
| --- | --- |
| Base | [`throttle_base.step`](hardware/throttle/step/throttle_base.step) |
| Pedal | [`throttle_pedal.step`](hardware/throttle/step/throttle_pedal.step) |
| Upper support | [`throttle_top_support.step`](hardware/throttle/step/throttle_top_support.step) |
| Lower support | [`trottle_support_bottom.step`](hardware/throttle/step/trottle_support_bottom.step) |

📄 Full details: [`hardware/throttle/throttle.md`](hardware/throttle/throttle.md)

### Brake Pedal

<p>
  <img src="hardware/brake/media/brake_assembly.png" alt="Brake CAD assembly" width="40%">
  <img src="hardware/brake/media/brake_load_cell_prototype.jpg" alt="Load cell assembly with elastomer" width="40%">
</p>

The brake uses the same pedal and base as the throttle but measures **force instead of position**, which is closer to how a real brake is used. A compressible **elastomer** gives progressive, tunable resistance, and **two load cells** measure the force passed through it.

<p>
  <img src="hardware/brake/media/brake_load_cell_side.png" alt="Load cell assembly, side view" width="45%">
  <img src="hardware/brake/media/brake_load_cell_perspective.png" alt="Load cell assembly, perspective view" width="45%">
</p>

The load cells are supported at their ends so their centers can flex. A platform presses on them and is limited to one axis of motion with about **1 mm of travel**, which spreads the load evenly and stops sideways movement.

**Electronics:** 2 × 50 kg three-wire load cells wired as a full Wheatstone bridge into an **HX711** (24-bit ADC, 10 or 80 SPS).

| HX711 terminal | Load cell 1 | Load cell 2 |
| --- | --- | --- |
| E+ | White | Black |
| E− | Black | White |
| A+ | Red | — |
| A− | — | Red |

| Component | CAD file |
| --- | --- |
| Base | [`brake_base.step`](hardware/brake/step/brake_base.step) |
| Pedal | [`brake_pedal.step`](hardware/brake/step/brake_pedal.step) |
| Upper brake support | [`brake_support_top.step`](hardware/brake/step/brake_support_top.step) |
| Lower brake support | [`brake_support_bottom.step`](hardware/brake/step/brake_support_bottom.step) |
| Upper elastomer support | [`elastomer_support_top.step`](hardware/brake/step/elastomer_support_top.step) |
| Lower elastomer support | [`elastomer_support_bottom.step`](hardware/brake/step/elastomer_support_bottom.step) |
| Elastomer support fixer | [`elastomer_support_fixer.step`](hardware/brake/step/elastomer_support_fixer.step) |

> 🚧 **Elastomer design** (geometry, tuning and printed sets) is not documented yet.

📄 Full details: [`hardware/brake/brake.md`](hardware/brake/brake.md)

---

## Software

### Force-Feedback Control

Python tools in [`software/force_feedback/`](software/force_feedback/) for setting up the ODESC and developing force-feedback effects. They target **ODrive 0.5.x-style firmware** and need the `odrive` Python package (`pip install odrive`).

#### Setup sequence

| Step | Script | What it does | Moves the motor? |
| --- | --- | --- | --- |
| 1 | [`check_env.py`](software/force_feedback/check_env.py) | Connects over USB, prints serial, firmware version, bus voltage and errors | No |
| 2 | [`test_as5047.py`](software/force_feedback/test_as5047.py) | Sets up the AS5047P over SPI (CS on GPIO 6) and streams readings while you turn the rotor by hand | No |
| 3 | [`calibrate_motor.py`](software/force_feedback/calibrate_motor.py) | Sets bus and motor limits, runs full motor and encoder calibration | **Yes** |
| 4 | [`ffb_config.py`](software/force_feedback/ffb_config.py) | Switches the controller to **torque control**, sets current and torque limits, and enables a **0.2 s watchdog**. Add `--save` to store the settings. | No |
| 5 | [`ffb_loop.py`](software/force_feedback/ffb_loop.py) | Runs the real-time torque loop (see below) | **Yes** |

#### Effects engine: `ffb_effects.py`

Effect calculations that don't depend on any hardware. They work in degrees, deg/s and N·m, so they can be tested without a motor and later moved to a microcontroller.

| Effect | Torque |
| --- | --- |
| Constant | fixed torque from the game |
| Spring | −k × (angle − center), with an adjustable deadband |
| Damper | −c × velocity |
| Friction | −F × tanh(velocity / v₀), smoothed so it doesn't chatter near zero |
| Inertia | −J × filtered acceleration |
| Soft stops | spring plus damper past ±½ lock-to-lock (default 900°). Not scaled by the master gain. |

A **mixer** adds up the effects, applies the master gain and soft stops, clips to `torque_max`, and limits how fast torque can change (default 200 N·m/s).

#### Torque loop: `ffb_loop.py`

Every cycle (default **500 Hz**) the loop reads the encoder, checks for overspeed and axis errors, works out the torque, sends it to the ODESC and feeds the watchdog. When it exits, for any reason, it **always sets torque back to zero**.

```bash
python ffb_loop.py --sim              # no hardware: simulated wheel, checks the logic
python ffb_loop.py --demo spring      # real ODESC: centering spring
python ffb_loop.py --demo damper
python ffb_loop.py --demo friction
```

> [!NOTE]
> Python over USB has 1–3 ms of timing jitter. That is fine for tuning effects but not for the final product, which will run the same loop at about **1 kHz on a microcontroller**.

> [!CAUTION]
> `calibrate_motor.py` and `ffb_loop.py` **move the motor and draw current.** Clamp the motor, leave the wheel off for the first runs, keep clear of the shaft, and keep a hand on the power switch. Read and edit every value at the top of each script first to match **your** motor, wiring and power supply, especially `POLE_PAIRS`, `CS_GPIO`, `BRAKE_RESISTANCE_OHM`, the DC current limits and `MOTOR_KV_RPM_PER_V`, which is currently a placeholder. If the wheel runs away instead of centering, set `TORQUE_SIGN = -1`.

### Sim Racing Manager Firmware

Two Arduino sketches for the **SparkFun Pro Micro** (ATmega32U4, 5 V / 16 MHz). The nodes talk over CAN using **MCP2515 + TJA1050** modules.

**Required libraries** (Arduino Library Manager):
- [`mcp_can`](https://github.com/coryjfowler/MCP_CAN_lib) by coryjfowler
- [`HX711`](https://github.com/bogde/HX711) by Bogdan Necula (bogde)
- `Wire`, `SPI` (built in)

#### `wheel_on_board` (CAN sender, in the steering wheel)

Reads the two debounced paddle switches and sends their state in a CAN frame. It sends right away when a switch changes, and every **100 ms** as a heartbeat.

| CAN frame | Value |
| --- | --- |
| ID | `0x100` (standard 11-bit) |
| Bit rate | 500 kbps |
| DLC | 2 |
| Byte 0 | bit 0 = switch 1, bit 1 = switch 2 (1 = pressed) |
| Byte 1 | rolling counter 0–255, used to detect lost frames |

> 🚧 OLED display code is not in this sketch yet.

#### `base_side` (CAN receiver + pedal sensors)

Reads the CAN link, two local switches, the brake load cell (HX711) and the throttle angle (AS5600). It prints one CSV line over USB serial (**115200 baud, 20 Hz**):

```
t_ms,link,rsw1,rsw2,rcnt,lost,lsw1,lsw2,load_raw,load_units,angle_raw,angle_deg,mag
```

- `link` drops to `0` if no CAN frame arrives for 300 ms. The remote switches are then forced off as a fail-safe.
- `lost` counts missed frames, worked out from gaps in the rolling counter.
- `mag` reports the AS5600 magnet status: `OK`, `WEAK`, `STRONG`, `NONE` or `ERR`.
- Send `t` over serial to **tare** the load cell.

**Pin map (both nodes):**

| Function | Pro Micro pin |
| --- | --- |
| MCP2515 CS / INT | 10 / 7 |
| Switch 1 / Switch 2 (to GND, internal pull-up) | 4 / 5 |
| I²C SDA / SCL (AS5600 on base, OLED on wheel) | 2 / 3 |
| HX711 DOUT / SCK (`base_side` only) | 8 / 9 |
| SPI SCK / MISO / MOSI | 15 / 14 / 16 |

> [!NOTE]
> `CAN_CLOCK` defaults to `MCP_8MHZ`. Change it to `MCP_16MHZ` if your MCP2515 module has a 16 MHz crystal. Set `LOAD_CAL_FACTOR` in `base_side.ino` after calibrating with a known weight.

---

## Getting Started

1. **Print the parts.** Load the STEP files from `hardware/*/step/` into your slicer.
2. **Build the hardware.** Follow the design notes for the [force-feedback base](hardware/force_feedback/force_feedback.md), [steering wheel](hardware/steering_wheel/steering_wheel.md), [throttle](hardware/throttle/throttle.md) and [brake](hardware/brake/brake.md).
3. **Flash the firmware.** Open each sketch in the Arduino IDE, install the libraries above, select *SparkFun Pro Micro (5 V, 16 MHz)* and upload.
4. **Check the pedals and CAN link.** Open a serial monitor at 115200 baud on the `base_side` board and watch the CSV output. Send `t` to tare the brake.
5. **Bring up the motor.** Run steps 1 to 4 of the [force-feedback setup](#setup-sequence) in order.
6. **Try the effects.** Run `ffb_loop.py --sim` first, then the hardware demos with low gains.

---

## Project Status and Roadmap

| Area | Status |
| --- | --- |
| Throttle pedal: mechanics, sensing | ✅ Prototype built, documented |
| Brake pedal: mechanics, load cells | ✅ Prototype built, documented |
| Brake elastomer design | 🚧 Documentation pending |
| Force-feedback base: motor mounts, clockspring | ✅ Prototype built, documented |
| Steering wheel: hub, shifters, handles | ✅ Prototype built, documented |
| CAN link: wheel → base | ✅ Firmware written |
| Pedal / button readout over USB serial | ✅ Firmware written (CSV, for testing) |
| Steering wheel OLED firmware | 🚧 Not in the repo yet |
| ODESC setup and calibration | ✅ Scripts written |
| Force-feedback effects and torque loop (host, Python) | 🚧 Working skeleton with simulator and demos |
| Torque loop on a microcontroller (~1 kHz) | ⏳ Planned |
| USB game controller / PC game integration | ⏳ Planned |

Planned documentation:

- [ ] Elastomer design and tuning
- [ ] Full wiring diagram and bill of materials
- [ ] Pedal calibration guide
- [ ] Motor KV / torque constant measurement
- [ ] Force-feedback tuning guide and control architecture
- [ ] Game integration

---

<p align="center"><em>🚧 This README is a work in progress and will be expanded as the project develops.</em></p>
