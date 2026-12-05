# Force Feedback Design

## Mechanical Design

<p>
  <img src="media/force_feedback_base_cad.png" alt="Base-side view of the force feedback assembly" width="48%">
  <img src="media/force_feedback_wheel_cad.png" alt="Wheel-side view of the force feedback assembly" width="48%">
</p>

The direct-drive force feedback (FFB) unit uses a repurposed 36 V hoverboard BLDC motor, an ODESC V4.2 motor controller and an AS5047P magnetic rotary encoder. The mechanical assembly consists of stationary base-side supports, rotating wheel-side supports and an FFC clockspring that maintains electrical connections between the two sides of the motor.

| Component | CAD file |
| --- | --- |
| Left base support | [wheel_base_left.step](step/wheel_base_left.step) |
| Right base support | [wheel_base_right.step](step/wheel_base_right.step) |
| Encoder mount | [encoder_fixer.step](step/encoder_fixer.step) |
| Left wheel support | [wheel_support_left.step](step/wheel_support_left.step) |
| Right wheel support | [wheel_support_right.step](step/wheel_support_right.step) |
| Clockspring support | [clock_spring_support.step](step/clock_spring_support.step) |

### Base-Side Support and Clockspring

<p>
  <img src="media/clockspring_assembly.png" alt="Assembled base-side support and clockspring" width="48%">
  <img src="media/clockspring_exploded.png" alt="Exploded view of base-side support and clockspring" width="48%">
</p>

*Assembly and exploded views of the base-side support and clockspring.*

The base-side support consists of two blocks shaped to match the geometry of the motor's stationary stator shaft. The blocks secure the shaft to the base and prevent the stator from rotating under motor torque.

A clockspring is required to carry power and bidirectional CAN communication to the steering wheel's onboard Pro Micro, as well as SPI communication between the rotating AS5047P encoder and the stationary ODESC. Due to the motor geometry, the encoder magnet is mounted on the stator shaft while the sensor itself rotates with the wheel. Direct wiring would twist as the wheel rotates.

The left and right wheel supports form the rotating inner surface of the clockspring cassette, while the clockspring support forms its stationary outer surface. A flat flexible cable (FFC) is wound into several loops within the annular space and routed through slit openings on both sides. As the wheel rotates, the cable winds and unwinds within the cassette rather than twisting around its longitudinal axis. The continuous electrical connection avoids sliding contacts, while the cassette guides the cable and confines its movement. The available cable length and cassette geometry limit the permissible steering rotation.

| Component | Specification |
| --- | --- |
| Flat flexible cable | MECCANIXITY FFC, 12-pin, 1.0 mm pitch, 500 mm, Type A |
| FFC adapter boards | MTCELL FFC/FPC-to-DIP adapters, 12-pin, 1.0 mm to 2.54 mm pitch |

An adapter board at each end of the FFC provides access to all 12 conductors for the encoder and steering wheel electronics.

<p>
  <img src="media/clockspring_prototype_side.jpg" alt="Side view of the physical clockspring assembly" width="42%">
  <img src="media/clockspring_prototype_perspective.jpg" alt="Clockspring with FFC adapter boards" width="48%">
</p>

*Physical implementation of the clockspring, shaft supports and FFC connections.*

### Wheel-Side Support

The two wheel-side supports attach to the motor's existing rotor structure and partially enclose the motor housing. They rotate with the rotor and transfer motor torque directly to the steering wheel without a belt or gear transmission.

A hole is drilled on the wheel side to accommodate an extension of the stationary stator shaft, on which the encoder magnet is mounted. The AS5047P is secured to the rotating wheel-side support by a dedicated encoder mount, allowing it to measure the relative angular position between the rotor and stator.

The wheel-side support also provides a mechanical mounting interface for interchangeable steering wheel designs. See the [steering wheel documentation](/steering_wheel) for the onboard assembly.

<img src="media/force_feedback_prototype.jpg" alt="Physical motor assembly with orange wheel-side supports and AS5047P mount" width="65%">

*Wheel-side prototype with the magnetic encoder installed.*

## Electronics

### Motor Control and Encoder

<p>
  <img src="media/as5047p_encoder.png" alt="Autoro AS5047P V1.0 magnetic encoder module" width="38%">
  <img src="media/odesc_v4_2.png" alt="ODESC V4.2 56 V brushless motor controller" width="48%">
</p>

*AS5047P encoder module (left) and ODESC V4.2 motor controller (right).*

The AS5047P provides 14-bit absolute angular feedback (16,384 positions per revolution) to the ODESC V4.2 through SPI. The ODESC uses the rotor position for field-oriented control (FOC), regulating motor current to generate bidirectional steering torque. The encoder also provides the steering position feedback used by the force feedback system.

The three motor phases connect directly to the ODESC, while the encoder's six connections pass through the clockspring. See the [force feedback software](/software/force_feedback) for motor control and software implementation.

### Clockspring Wiring

The 12-conductor FFC carries two groups of electrical connections:

| Connection group | Conductors | Signals |
| --- | --- | --- |
| AS5047P to ODESC V4.2 | 6 | VCC, GND, CS, SCK, MISO, MOSI |
| Steering wheel power and CAN | 6 | GND, CANH, GND, CANL, GND, VCC |

The three ground conductors in the steering wheel connection group provide shared reference and return paths. Ground conductors interleaved with the CAN signals help reduce coupling between adjacent conductors, while CAN's differential signaling provides resistance to common-mode interference. The VCC conductor supplies power to the wheel-side electronics.

The CAN connection carries bidirectional data between the wheel-side Pro Micro and the base-side signal-processing Pro Micro. An MCP2515 CAN bus module with a TJA1050 transceiver interfaces the CAN bus to the base-side Pro Micro. The MCP2515 communicates with the microcontroller through SPI, while the TJA1050 converts the controller's logic-level CAN signals to the differential CANH and CANL bus signals.

| MCP2515 module connection | Destination |
| --- | --- |
| CANH, CANL | Clockspring CANH, CANL |
| VCC, GND | Base-side power and ground |
| SCK, SI (MOSI), SO (MISO), CS | Base-side Pro Micro SPI interface |

See the [software directory](/software) for GPIO assignments and communication logic.

The tables document signal allocation rather than numbered FFC connector positions.
