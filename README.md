# Real-Time Force Feedback Mechatronic Control System for a Racing Simulator

A completed DIY direct-drive sim racing rig built from 3D-printed parts, a repurposed hoverboard motor, low-cost sensors and microcontrollers. The completed hardware and supporting control tools are organized into five subsystems:

- **Direct-drive force-feedback base**: a 36 V hoverboard BLDC motor driven by an **ODESC V4.2** (ODrive-compatible) controller using field-oriented control, with an **AS5047P** 14-bit absolute encoder. There is no belt or gearbox.
- **Steering wheel**: a GT3-style wheel with interchangeable handles, two paddle shifters and a 1.3" OLED display, connected to the base by **CAN bus** through a custom **flat-cable clockspring**.
- **Pedal set**: a spring-loaded **throttle** that measures position (AS5600 magnetic encoder) and a **brake** that measures force (elastomer, two load cells and an HX711).
- **Sequential shift lever**: a standalone spring-loaded lever with two switches for upshifts and downshifts.
- **Control software**: Arduino firmware for the Pro Micro nodes and Python tools for motor calibration, torque control and real-time force-feedback effects, plus a modular **C++17 game-to-torque engine** that reads Assetto Corsa feedback, incorporates encoder measurements and calculates bounded motor torque demands.

<p align="center">
  <img src="hardware/steering_wheel/media/steering_wheel_prototype.jpg" alt="GT3-style steering wheel" width="80%">
</p>
<p align="center">
  <img src="hardware/force_feedback/media/force_feedback_prototype.jpg" alt="Direct-drive motor with wheel-side supports and encoder" width="30%">
  <img src="hardware/throttle/media/throttle_prototype_perspective.jpg" alt="Throttle pedal" width="26%">
  <img src="hardware/brake/media/brake_prototype.png" alt="Brake pedal" width="30%">
</p>
<p align="center">
  <img src="hardware/shift_lever/media/shift_lever.jpg" alt="Sequential shift lever" width="45%">
</p>
<p align="center"><em>Steering wheel (top); direct-drive base, throttle and brake (middle); sequential shift lever (bottom).</em></p>

---

## Table of Contents

- [System Overview](#system-overview)
- [Repository Structure](#repository-structure)
- [Hardware](#hardware)
  - [Force-Feedback Base](#force-feedback-base)
  - [Steering Wheel](#steering-wheel)
  - [Throttle Pedal](#throttle-pedal)
  - [Brake Pedal](#brake-pedal)
  - [Sequential Shift Lever](#sequential-shift-lever)
- [Software](#software)
  - [Force-Feedback Control](#force-feedback-control)
  - [Sim Racing Manager Firmware](#sim-racing-manager-firmware)
  - [C++ Game-to-Torque Interface](#c-game-to-torque-interface)
- [Getting Started](#getting-started)
- [Project Summary](#project-summary)

---

## System Overview

```mermaid
flowchart LR
    subgraph Wheel["Steering wheel (rotating)"]
        SW["2 × paddle shifter<br/>microswitches"] --> WOB["Pro Micro<br/>wheel_on_board"]
        OLED["1.3-inch OLED (I²C)"] --- WOB
        WOB --> CAN1["MCP2515 + TJA1050"]
        ENC["AS5047P encoder"]
    end

    CS{{"FFC clockspring<br/>12 conductors"}}

    subgraph Base["Base (stationary)"]
        CAN2["MCP2515 + TJA1050"] --> BS["Pro Micro<br/>base_side"]
        HX["HX711 + 2 × load cells<br/>(brake)"] --> BS
        AS["AS5600<br/>(throttle)"] --> BS
        SH["2 × shift lever switches"] --> BS
        ODR["ODESC V4.2<br/>(FOC)"] --> MOT["36 V hoverboard<br/>BLDC motor"]
    end

    CAN1 -- "CAN 500 kbps" --> CS
    ENC -- "SPI" --> CS
    CS --> CAN2
    CS --> ODR
    subgraph Host["PC"]
        INPUT["Peripheral input acquisition"]
        PY["Python FFB tools"]
        GAME["Assetto Corsa"]
        CPP["C++ game-to-torque engine"]
        LOG["Torque command preview / CSV log"]
        GAME -- "Shared-memory FFB" --> CPP
        CPP --> LOG
    end
    BS -- "USB serial (CSV)" --> INPUT
    INPUT -. "Mapped steering / pedal / shift inputs" .-> GAME
    ODR -. "Steering angle / velocity" .-> INPUT
    ODR -- "USB: encoder / motor state" --> PY
    PY -- "USB: torque commands" --> ODR
    ODR -- "ASCII encoder feedback" --> CPP
    CPP -. "Live torque output interface" .-> ODR
```

Solid lines represent the hardware, data acquisition and implemented software interfaces. Dashed lines represent the intended game-controller input mapping and live C++ torque-output path. The C++ engine computes and logs torque demands; the Python tools provide the existing motor-control and calibration interface. The C++ encoder reader requires compatible ODESC ASCII firmware.

The motor's stator shaft is fixed to the base and the rotor turns the wheel. Everything on the wheel, including the encoder, rotates with it. A **12-conductor flat flexible cable (FFC) clockspring** carries the encoder SPI lines, power and CAN between the rotating and stationary sides, so no wires twist and there are no slip rings.

| Subsystem | Sensor / actuator | Controller | Interface |
| --- | --- | --- | --- |
| Force feedback | 36 V hoverboard BLDC + AS5047P (14-bit) | ODESC V4.2 | SPI (encoder), USB (PC) |
| Steering wheel | 2 × microswitches, 1.3" 128×64 OLED | Pro Micro (`wheel_on_board`) | GPIO, I²C, CAN to the base |
| Throttle | AS5600 magnetic rotary encoder (12-bit) | Pro Micro (`base_side`) | I²C |
| Brake | 2 × 50 kg load cells into HX711 (24-bit ADC) | Pro Micro (`base_side`) | HX711 2-wire clock/data |
| Sequential shift lever | 2 × switches | Pro Micro (`base_side`) | GPIO |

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
│   ├── brake/
│   │   ├── brake.md
│   │   ├── media/
│   │   └── step/
│   └── shift_lever/
│       └── media/
│           └── shift_lever.jpg
└── software/
    ├── force_feedback/            # Controller setup, effects and game-to-torque control
    │   ├── check_env.py
    │   ├── test_as5047.py
    │   ├── calibrate_motor.py
    │   ├── ffb_config.py
    │   ├── ffb_effects.py
    │   ├── ffb_loop.py
    │   └── cpp/                   # C++17 game-to-torque engine
    │       ├── main.cpp
    │       ├── ac_shared_memory.hpp
    │       ├── torque_engine.hpp
    │       ├── odrive_ascii.hpp
    │       ├── tests.cpp
    │       ├── CMakeLists.txt
    │       └── README.md
    └── sim_racing_manager/
        └── firmware/
            ├── wheel_on_board/    # CAN sender in the steering wheel
            └── base_side/         # CAN receiver + pedals + local switches, USB output
```

---

## Hardware

All structural parts are designed for 3D printing with CAD files provided in **STEP** format where available.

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
  <img src="hardware/force_feedback/media/clockspring_prototype_side.jpg" alt="Clockspring, side view" width="42%">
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

**Electronics:** an onboard Pro Micro reads the two microswitches and communicates with the base over CAN through the clockspring. The **1.3" 128×64 OLED** connects over I²C (SDA pin 2, SCL pin 3).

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
  <img src="hardware/throttle/media/throttle_prototype_side.jpg" alt="Throttle, side view" width="48%">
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

📄 Full details: [`hardware/brake/brake.md`](hardware/brake/brake.md)

### Sequential Shift Lever

<p align="center">
  <img src="hardware/shift_lever/media/shift_lever.jpg" alt="Completed spring-loaded sequential shift lever" width="62%">
</p>

The standalone sequential shift lever provides an alternative to the steering wheel's paddle shifters. It combines a pivoting lever, a pair of springs and two switches to produce a mechanical shifting feel and discrete upshift/downshift inputs.

- **Mechanical feedback:** as the lever moves, its lower end presses against one of the horizontally arranged springs. The spring resists the motion and returns the lever toward its neutral position when released.
- **Shift detection:** a switch associated with each direction registers the corresponding gear-change command. This separates the tactile mechanism from the electrical sensing.
- **Input interface:** the two shift signals correspond to the local switch channels (`lsw1` and `lsw2`) on the stationary-side Pro Micro, alongside the throttle and brake inputs. The host can map them to the game's upshift and downshift controls independently of the wheel-mounted paddles.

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

Hardware-independent effect calculations in degrees, deg/s and N·m. The effects can be tested without a motor and serve as a reference for the C++ game-to-torque interface.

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

Every cycle (default **500 Hz**) the loop reads the encoder, checks for overspeed and axis errors, calculates the torque, sends it to the ODESC and feeds the watchdog. The shutdown logic commands zero torque; the controller watchdog provides additional protection if host communication stops.

```bash
python ffb_loop.py --sim              # no hardware: simulated wheel, checks the logic
python ffb_loop.py --demo spring      # real ODESC: centering spring
python ffb_loop.py --demo damper
python ffb_loop.py --demo friction
```

> [!NOTE]
> The Python loop is used for calibration, stand-alone effect testing and tuning. USB and operating-system scheduling introduce timing jitter, so the nominal loop frequency is not a guaranteed real-time deadline.

> [!CAUTION]
> `calibrate_motor.py` and `ffb_loop.py` **move the motor and draw current.** Clamp the motor, leave the wheel off for the first runs, keep clear of the shaft, and keep a hand on the power switch. Read and edit every value at the top of each script first to match **your** motor, wiring and power supply, especially `POLE_PAIRS`, `CS_GPIO`, `BRAKE_RESISTANCE_OHM`, the DC current limits and `MOTOR_KV_RPM_PER_V`, which must be set for the actual motor. Verify encoder and torque direction at low torque; if the wheel accelerates unexpectedly, stop the test, disable torque and correct the sign configuration before retrying.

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

#### `base_side` (CAN receiver + pedal sensors)

Reads the CAN link, two local switch channels for the sequential shift lever, the brake load cell (HX711) and the throttle angle (AS5600). It prints one CSV line over USB serial (**115200 baud, 20 Hz**):

```
t_ms,link,rsw1,rsw2,rcnt,lost,lsw1,lsw2,load_raw,load_units,angle_raw,angle_deg,mag
```

- `link` drops to `0` if no CAN frame arrives for 300 ms. The remote switches are then forced off as a fail-safe.
- `lost` counts missed frames, worked out from gaps in the rolling counter.
- `lsw1` and `lsw2` carry the local shift lever switch states; `rsw1` and `rsw2` carry the remote paddle states.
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

### C++ Game-to-Torque Interface

The [C++17 force-feedback module](software/force_feedback/cpp/) translates Assetto Corsa steering feedback into a signed motor torque demand in N·m. It separates game-data acquisition, encoder feedback, torque calculation and controller communication, allowing the control law to be evaluated independently of a specific game or hardware transport.

#### Control architecture

```mermaid
flowchart LR
    GAME["Assetto Corsa"] --> SHM["Shared memory<br/>finalFF and packet status"]
    SHM --> MIX["C++ torque engine"]
    ODR["ODESC V4.2"] -- "Read-only ASCII feedback" --> MIX
    MIX --> LIMIT["Torque and slew-rate limits"]
    LIMIT --> CMD["Signed torque command"]
    CMD --> LOG["CSV log / command preview"]
    CMD -. "Live torque output" .-> ODR
    ODR -. "FOC current control" .-> MOT["BLDC motor / steering wheel"]
    MOT --> ENC["AS5047P encoder"]
    ENC -- "SPI" --> ODR
```

The solid data paths represent the implemented calculation and read-only acquisition interfaces. The dashed path represents the intended live motor-output interface.

| Component | Function |
| --- | --- |
| [`main.cpp`](software/force_feedback/cpp/main.cpp) | Control-loop timing, acquisition, orchestration and logging |
| [`ac_shared_memory.hpp`](software/force_feedback/cpp/ac_shared_memory.hpp) | Game feedback and packet freshness from Windows shared memory |
| [`torque_engine.hpp`](software/force_feedback/cpp/torque_engine.hpp) | Hardware-independent filtering, torque calculation, effect mixing and limits |
| [`odrive_ascii.hpp`](software/force_feedback/cpp/odrive_ascii.hpp) | Read-only encoder queries and torque-command formatting |
| [`tests.cpp`](software/force_feedback/cpp/tests.cpp) | Unit tests for numerical calculations, validation and protocol handling |

#### Game-to-torque control law

Assetto Corsa publishes the raw force-feedback signal (`finalFF`) through shared memory. The engine normalizes it using a configurable full-scale value, applies a first-order low-pass filter, and scales it into physical torque:

$$
u=\operatorname{clip}\left(\frac{f_{\mathrm{AC}}}{f_{\mathrm{scale}}},-1,1\right),
\qquad
\tau_{\mathrm{game}}=sG\tau_{\max}\hat{u}
$$

Here $s$ is the direction sign, $G$ is the gain, and $\hat{u}$ is the filtered normalized signal. The optional local damping and virtual soft-stop effects use encoder-derived wheel angle and velocity. The total torque is saturated and rate-limited before formatting:

$$
\tau_{\mathrm{target}}=\operatorname{clip}\left(
\tau_{\mathrm{game}}+\tau_{\mathrm{damper}}+\tau_{\mathrm{stop}},
-\tau_{\max},\tau_{\max}\right)
$$

The nominal host loop runs at 100 Hz and uses the actual elapsed time for each calculation. Invalid or stale feedback, overspeed, travel-limit crossings and excessive loop delays reset the filter and produce zero calculated torque demand. The configured limits are calculation parameters, not independently validated hardware safety ratings.

The ODESC is responsible for the inner field-oriented current-control loop. At the motor level, torque is approximately related to q-axis current by $\tau=K_t I_q$, where $K_t$ is the calibrated torque constant.

#### Implementation scope and validation

The module calculates and logs the signed torque setpoint and its ODrive ASCII command representation. A compatible ASCII serial interface also supports read-only encoder position and velocity acquisition. Live torque transmission and axis arming are outside this module's current implementation; the Python tools provide the existing hardware-control interface.

The portable C++ control engine passed 24 unit tests, including torque saturation, slew-rate limiting and invalid-data rejection. In a six-second simulation with 596 logged samples, all 100 simulated stale-data samples produced zero calculated torque. The Windows-specific interfaces and physical live torque output have not been validated on the actual hardware.

📄 Full program structure, data flow and control equations: [`software/force_feedback/cpp/README.md`](software/force_feedback/cpp/README.md)


---

## Getting Started

1. **Print the parts.** Load the STEP files from `hardware/*/step/` into your slicer.
2. **Build the hardware.** Follow the design notes for the [force-feedback base](hardware/force_feedback/force_feedback.md), [steering wheel](hardware/steering_wheel/steering_wheel.md), [throttle](hardware/throttle/throttle.md) and [brake](hardware/brake/brake.md). Install the sequential shift lever alongside the pedal set.
3. **Flash the firmware.** Open each sketch in the Arduino IDE, install the libraries above, select *SparkFun Pro Micro (5 V, 16 MHz)* and upload.
4. **Check the pedals, shift lever and CAN link.** Open a serial monitor at 115200 baud on the `base_side` board and watch the CSV output. Send `t` to tare the brake.
5. **Bring up the motor.** Run steps 1 to 4 of the [force-feedback setup](#setup-sequence) in order.
6. **Try the effects.** Run `ffb_loop.py --sim` first, then the hardware demos with low gains.

---

## Project Summary

The completed hardware brings together a direct-drive BLDC force-feedback base, a modular steering wheel, contactless throttle sensing, a force-sensing brake and a standalone sequential shift lever. The distributed Pro Micro firmware provides the peripheral input interface, while the ODESC and Python control tools handle motor calibration and torque-effect testing.

The C++17 module extends the control architecture with Assetto Corsa game-data acquisition, encoder-feedback processing, torque-effect calculation, command limits and diagnostic logging. It complements the Python motor-control tools by translating simulator feedback into a controller-facing torque demand.

