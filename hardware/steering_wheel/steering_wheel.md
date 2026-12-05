# Steering Wheel Design

## Mechanical Design

<p>
  <img src="media/steering_wheel_front_cad.png" alt="GT3 steering wheel front view" width="48%">
  <img src="media/steering_wheel_rear_cad.png" alt="GT3 steering wheel rear view with hub and paddle shifters" width="48%">
</p>

The steering wheel mounts to the wheel-side interface of the [force feedback assembly](/force_feedback). It consists of a central wheel hub, a pair of paddle shifters, a 1.3-inch OLED display and interchangeable handles. An onboard Arduino Pro Micro processes shifter inputs, controls the display and communicates with the base-side electronics through CAN.

| Component | CAD file |
| --- | --- |
| Wheel hub | [wheel_hub.step](step/wheel_hub.step) |
| Shifter paddle | [shifter.step](step/shifter.step) |
| Left handle | [handle_left.step](step/handle_left.step) |
| Right handle | [handle_right.step](step/handle_right.step) |

### Wheel Hub and Paddle Shifters

<p>
  <img src="media/wheel_hub_front_cad.png" alt="Front view of wheel hub and shifters" width="48%">
  <img src="media/wheel_hub_rear_cad.png" alt="Rear view of wheel hub and shifter pivots" width="48%">
</p>

*CAD views of the wheel hub and paddle shifter mechanism.*

The wheel hub supports the shifter mechanisms, OLED display and onboard electronics, and provides a mechanical mounting interface for the interchangeable handles.

Each paddle shifter operates as a lever with a pivot fixed to the hub and a finger-contact paddle at the opposite end. The lever has one rotational degree of freedom with approximately 8° of angular travel. A small spring on the base-facing side of the hub provides a restoring force, while a microswitch on the wheel-facing side detects paddle actuation. The two shifters operate independently to register upshift and downshift inputs.

<p>
  <img src="media/wheel_hub_prototype.jpg" alt="Printed wheel hub with OLED, switches and onboard wiring" width="58%">
  <img src="media/wheel_hub_side_prototype.jpg" alt="Side view of the installed hub and shifter mechanism" width="34%">
</p>

*Physical implementation of the hub, shifters and onboard electronics.*

### Interchangeable Handles

The handles are purely mechanical components and contain no electronics. Both halves attach to the hub through a common mounting interface, allowing different steering wheel geometries to be used for different racing applications without redesigning the shifters, display or electronics.

The current GT3-style configuration is inspired by the Ferrari 296 steering wheel design. The left and right handles form the front plate and integrated grips, with a central opening for the OLED display.

<img src="media/steering_wheel_prototype.jpg" alt="Assembled orange 3D-printed GT3 steering wheel" width="70%">

*Assembled GT3-style steering wheel prototype.*

## Electronics

The onboard Arduino Pro Micro reads the two paddle shifter microswitches as digital inputs and drives the Alinan 1.3-inch, 128 × 64 OLED display through I2C. A wheel-side CAN interface provides bidirectional communication with the base-side signal-processing electronics.

| Component | Interface | Function |
| --- | --- | --- |
| Paddle shifter microswitches | Digital GPIO | Upshift and downshift inputs |
| 1.3-inch OLED (128 × 64) | I2C | Display output |
| CAN bus interface | SPI to Pro Micro; CANH/CANL to base | Bidirectional communication |

The OLED uses four connections: VCC, GND, SDA (Pro Micro pin 2) and SCL (Pro Micro pin 3). The wheel-side CAN module interfaces the microcontroller with the differential CAN bus. Power, ground and CAN signals pass through the FFC clockspring, maintaining the electrical connection as the steering wheel rotates.

```text
Paddle switches ── GPIO ──┐
                         ├── Pro Micro ── SPI ── CAN interface
OLED display ───── I2C ──┘                            │
                                               CANH / CANL
                                                     │
                                                Clockspring
                                                     │
                                              Base-side electronics
```

See the [wheel-side firmware](/software/sim_racing_manager/firmware/board_on_side) for GPIO assignments and communication logic, and the [force feedback documentation](/force_feedback) for clockspring wiring and the wheel-side mounting interface.
