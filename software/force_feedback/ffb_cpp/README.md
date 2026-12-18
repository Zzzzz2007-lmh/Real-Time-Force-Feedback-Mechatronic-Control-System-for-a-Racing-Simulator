# C++ Force-Feedback Control System

The C++ force-feedback module translates steering feedback from Assetto Corsa into a signed motor torque demand for the direct-drive racing simulator. It connects the game's vehicle dynamics to the physical steering system through a modular control architecture consisting of game-data acquisition, encoder feedback, torque calculation and a motor-controller interface.

The module is written in **C++17** and is designed around the **ODESC V4.2**, **AS5047P absolute encoder** and **36 V BLDC motor**. The host computes the desired steering torque in N·m, while the ODESC is responsible for the inner field-oriented current-control loop.

The current implementation calculates and logs torque commands without actuating the motor. Encoder acquisition is read-only; the motor-command transmission path is represented by the controller-facing command format.

## System Architecture

```mermaid
flowchart TD
    GAME["Assetto Corsa<br/>Vehicle physics and FFB"]
    SHM["Shared memory<br/>Physics and graphics"]
    AC["AcReader<br/>GameSample"]
    ENC["AS5047P encoder"]
    ODR["ODESC V4.2"]
    WHEEL["OdriveFeedback<br/>WheelSample"]
    LOOP["Main control loop"]
    ENGINE["TorqueEngine<br/>Signal processing and torque calculation"]
    RESULT["Result<br/>Torque demand and status"]
    ASCII["ASCII command formatter"]
    LOG["CSV log"]

    GAME --> SHM --> AC --> LOOP
    ENC -- "SPI" --> ODR
    ODR -- "Position and velocity" --> WHEEL --> LOOP
    LOOP --> ENGINE --> RESULT
    RESULT --> ASCII --> LOG
    RESULT --> LOG
    ASCII -. "Live output interface" .-> ODR
    ODR -. "FOC torque control" .-> MOTOR["BLDC motor"]
```

Solid lines represent the implemented acquisition, calculation and logging paths. Dashed lines represent the intended live torque-output path; the C++ module does not energize the motor.

## Program Structure

```text
cpp/
├── main.cpp
├── ac_shared_memory.hpp
├── torque_engine.hpp
├── odrive_ascii.hpp
├── tests.cpp
└── CMakeLists.txt
```

| File | Responsibility |
| --- | --- |
| [`main.cpp`](main.cpp) | Coordinates input acquisition, control-loop timing, torque calculation and data logging. |
| [`ac_shared_memory.hpp`](ac_shared_memory.hpp) | Reads Assetto Corsa telemetry and monitors game-state validity and packet freshness. |
| [`torque_engine.hpp`](torque_engine.hpp) | Implements the hardware-independent force-feedback control law and torque limits. |
| [`odrive_ascii.hpp`](odrive_ascii.hpp) | Acquires encoder position and velocity through a compatible ODESC ASCII serial interface and formats torque commands. |
| [`tests.cpp`](tests.cpp) | Verifies numerical calculations, limiting behavior, data validation and protocol formatting. |
| [`CMakeLists.txt`](CMakeLists.txt) | Defines the application and unit-test build targets. |

The game and hardware interfaces are separated from the torque engine. A game-specific adapter supplies a `GameSample`, a hardware adapter supplies a `WheelSample`, and the engine returns a `Result`. The calculation therefore has no dependency on Windows APIs, serial communication or a particular motor controller.

## Data Acquisition

### Game Feedback

`AcReader` accesses two read-only Windows shared-memory mappings published by the original Assetto Corsa:

| Mapping | Data |
| --- | --- |
| `Local\acpmf_physics` | Physics update counter and the game's calculated force-feedback signal, `finalFF`. |
| `Local\acpmf_graphics` | Graphics update counter and simulation status. |

The physics reader uses the AC 1.x structure layout, in which `finalFF` is located at byte offset 308. Packet counters and repeated reads provide a freshness check and a best-effort consistency check. Feedback is accepted only during a live session with current physics and graphics data.

The resulting `GameSample` contains the raw game force, live-session status and freshness flag. Game force is treated as an uncalibrated scalar rather than assumed to be normalized.

### Physical Steering Feedback

`OdriveFeedback` requests encoder position and velocity from a compatible ODrive-style ASCII serial interface. The read-only command `f 0` returns motor position in turns and velocity in turns per second.

The measurements are converted into radians and radians per second:

$$
\theta = 2\pi(p-p_0), \qquad \omega = 2\pi v
$$

where $p$ is the encoder position, $p_0$ is the calibrated steering center, and $v$ is the encoder velocity. Both quantities are represented in the motor coordinate system.

This produces a `WheelSample` containing steering angle, angular velocity and measurement validity.

## Torque Calculation

`TorqueEngine::update()` evaluates the control law using the current game sample, wheel sample and measured loop interval $\Delta t$.

### 1. Signal Normalization and Filtering

The raw game force $f_{\mathrm{AC}}$ is normalized using a configurable full-scale value $f_{\mathrm{scale}}$:

$$
u_n=\operatorname{clip}\left(\frac{f_{\mathrm{AC}}}{f_{\mathrm{scale}}},-1,1\right)
$$

A first-order low-pass filter reduces abrupt variations while retaining the game-generated force-feedback waveform:

$$
\alpha=1-e^{-2\pi f_c\Delta t},
\qquad
\hat{u}_n=\hat{u}_{n-1}+\alpha(u_n-\hat{u}_{n-1})
$$

### 2. Game Torque

The filtered force signal is converted into physical torque:

$$
\tau_{\mathrm{game}}=sG\tau_{\max}\hat{u}_n
$$

Here $s$ is the game-to-motor direction sign, $G$ is the force-feedback gain, and $\tau_{\max}$ is the configured command limit.

### 3. Wheel-Dependent Effects

Optional local damping opposes steering velocity:

$$
\tau_{\mathrm{damper}}=-c\omega
$$

Virtual soft stops add restoring torque near the configured steering travel boundary. With $\theta_s$ denoting the angle at which the soft-stop region begins,

$$
\tau_{\mathrm{stop}}=
-\operatorname{sgn}(\theta)
\left[k_s(|\theta|-\theta_s)+c_s
\max(0,\operatorname{sgn}(\theta)\omega)\right]
$$

within the soft-stop region; elsewhere the term is zero. Damping and soft-stop gains default to zero, leaving the game's feedback as the main torque source.

### 4. Torque Mixing and Limiting

The torque contributions are combined and saturated:

$$
\tau_{\mathrm{target}}=
\operatorname{clip}(\tau_{\mathrm{game}}+\tau_{\mathrm{damper}}+
\tau_{\mathrm{stop}},-\tau_{\max},\tau_{\max})
$$

A slew-rate limiter bounds torque changes between successive iterations:

$$
\tau_n=\tau_{n-1}+
\operatorname{clip}(\tau_{\mathrm{target}}-\tau_{n-1},
-R_{\max}\Delta t,R_{\max}\Delta t)
$$

The resulting command is bounded again by $\pm\tau_{\max}$ and returned with the intermediate torque components for logging.

## Control Loop

The host loop executes at a configurable nominal frequency (100 Hz by default). Each iteration measures its actual elapsed time instead of assuming a fixed timestep.

```mermaid
flowchart TD
    A["Acquire wheel state"]
    B["Read game data"]
    C["Calculate elapsed time"]
    D{"Valid inputs and<br/>operating conditions?"}
    E["Normalize and filter game FFB"]
    F["Calculate and mix torque effects"]
    G["Apply torque and slew-rate limits"]
    H["Reset filter and set<br/>torque demand to zero"]
    I["Format command and log result"]
    J["Wait for next cycle"]

    A --> B --> C --> D
    D -- Yes --> E --> F --> G --> I
    D -- No --> H --> I
    I --> J --> A
```

The engine rejects stale game data, inactive sessions, invalid or non-finite measurements, excessive angular velocity, travel-limit crossings and excessive loop intervals. These conditions bypass the slew-rate limiter, reset the filter state and produce a zero torque demand immediately.

The limits are configurable calculation parameters, not independently validated hardware safety ratings. A zero calculated demand is not a physical emergency stop.

## Motor-Controller Interface

The final torque demand is formatted according to the legacy ODrive ASCII protocol:

```text
c 0 <torque in N·m>
```

In the intended live control path, the ODESC receives the signed torque setpoint and regulates the torque-producing motor current through field-oriented control using the AS5047P rotor-position feedback. The C++ module does not generate phase voltages or PWM.

The separation between host-side torque computation and embedded current control also allows the transport layer to be changed without modifying the torque engine. ASCII serial compatibility depends on the ODESC firmware; native USB/Fibre is a separate transport.

## Simulation and Validation

The program supports synthetic game and wheel signals, live game data with an assumed centered wheel, and live game data accompanied by read-only encoder feedback. Each iteration records game data, wheel state, filtered force, individual torque contributions, target torque, final command and validation status in a CSV log.

The portable calculation passed 24 unit tests covering scaling, direction, filtering, saturation, slew-rate limiting, wheel limits, stale-data handling and protocol formatting. A six-second simulated run produced 596 samples; all 100 samples during the simulated loss of game data returned zero torque demand. The Windows-specific readers and physical motor-output path have not been validated on the actual system.

## References

- [Assetto Corsa shared-memory reference](https://labs.assettocorsa.jp/documents/reference/shared_memory)
- [Assetto Corsa 1.x physics layout](https://github.com/mdjarv/assettocorsasharedmemory/blob/master/Physics.cs)
- [ODrive ASCII protocol](https://github.com/odriverobotics/ODrive/blob/master/docs/ascii-protocol.rst)
