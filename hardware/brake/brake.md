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

The two load cells are electrically interconnected to measure the force transmitted through the lower elastomer support. As the load cells deform, their strain-sensitive elements produce an electrical signal that varies with the applied force.

The load cell signal must be amplified and digitized before it can be processed by the Arduino Pro Micro. The firmware can tare the unloaded reading and map the calibrated force range to a normalized brake input for the racing simulator.

The exact load cell wiring, signal-conditioning module and calibration procedure are to be documented in the [software directory](../software/).
