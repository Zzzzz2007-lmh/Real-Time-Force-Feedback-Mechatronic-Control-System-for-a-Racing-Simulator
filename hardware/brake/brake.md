# Brake Design

## Mechanical Design

![Brake CAD assembly](media/brake_assembly.png)

The brake pedal uses the same basic lever mechanism, pedal and base as the [throttle](../throttle/throttle.md). However, instead of a spring and an AS5600 magnetic encoder, it uses a compressible elastomer and a pair of load cells, requiring a more complex telescoping support arm.

While throttle input is typically proportional to pedal displacement, braking is better represented by pedal force. The elastomer provides progressive resistance that can be tuned to approximate the feel of a real brake pedal, while the load cells measure the applied force rather than the angular position of the pedal.

The assembly consists of seven main structural parts:

| Component | CAD file |
| --- | --- |
| Base | [brake_base.step](step/brake_base.step) |
| Pedal | [brake_pedal.step](step/brake_pedal.step) |
| Upper brake support | [brake_support_top.step](step/brake_support_top.step) |
| Lower brake support | [brake_support_bottom.step](step/brake_support_bottom.step) |
| Upper elastomer support | [elastomer_support_top.step](step/elastomer_support_top.step) |
| Lower elastomer support | [elastomer_support_bottom.step](step/elastomer_support_bottom.step) |
| Elastomer support fixer | [elastomer_support_fixer.step](step/elastomer_support_fixer.step) |

### Load Cell Assembly

<p>
  <img src="media/brake_load_cell_side.png" alt="Side view of the load cell assembly" width="48%">
  <img src="media/brake_load_cell_perspective.png" alt="Perspective view of the load cell assembly" width="48%">
</p>

*Side and perspective views of the load cell assembly.*

The load cell unit consists of two interconnected load cells supported at their ends by the lower brake support, allowing their central sections to deform under load. The lower elastomer support acts as a platform that transfers the compressive force from the elastomer to the load cells.

The platform is constrained by the elastomer support fixer to a single axial degree of freedom, with approximately 1 mm of available travel. This allows force to be transmitted to the load cells while limiting lateral motion. The platform geometry is designed to improve structural strength and distribute the applied force evenly between the two sensors.

The upper brake support slides through the central openings of the lower brake support and lower elastomer support, forming a telescoping mechanism similar to that of the throttle. The upper elastomer support is attached to the upper brake support, enclosing the elastomer between the two platforms. As the pedal is depressed, the elastomer is compressed and the resulting force is transmitted to the load cells.

### Elastomer Design

**NEEDS DOCUMENTATION**

<!-- Add details on the designed, fine-tuned and 3D-printed elastomer sets here. -->

## Physical Prototype

<img src="media/brake_load_cell_prototype.jpg" alt="Physical prototype of the load cell assembly" width="55%">

*Load cell assembly with the elastomer installed.*

<img src="media/brake_prototype.png" alt="Assembled brake pedal prototype" width="60%">

*Complete brake pedal prototype.*

## Electronics

The brake uses two 50 kg three-wire load cells connected to an HX711. The load cells form a full Wheatstone bridge, converting the applied force into a differential voltage. The HX711 amplifies and digitizes this signal using its 24-bit ADC.

### Load Cell Wiring

| HX711 terminal | Load cell 1 | Load cell 2 |
| --- | --- | --- |
| E+ | White | Black |
| E- | Black | White |
| A+ | Red | — |
| A- | — | Red |

The red wires are the center taps of the two half-bridges. The black and white wires are cross-connected to combine their force measurements. Verify the center taps by resistance measurement before connecting replacement sensors.

### HX711 and Pro Micro

| HX711 pin | Pro Micro connection |
| --- | --- |
| VCC | VCC |
| GND | GND |
| DT (DOUT) | Digital input |
| SCK | Digital output |

The HX711 communicates with the Pro Micro through its dedicated two-wire clock/data interface and supports sampling rates of 10 or 80 SPS. The Pro Micro tares and calibrates the measured signal, then maps it to the brake axis.

See the [software directory](../software/) for firmware and GPIO assignments.

**References:** [HX711 datasheet](https://cdn.sparkfun.com/assets/b/f/5/a/e/hx711F_EN.pdf) · [Load cell wiring](https://circuitjournal.com/50kg-load-cells-with-HX711)
