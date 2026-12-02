# Throttle Design

## Mechanical Design

![Throttle CAD assembly](media/throttle_assembly.png)

The throttle pedal uses a simple lever mechanism consisting of four main structural parts:

| Component | CAD file |
| --- | --- |
| Base | [throttle_base.step](step/throttle_base.step) |
| Pedal | [throttle_pedal.step](step/throttle_pedal.step) |
| Upper support | [throttle_support_top.step](step/throttle_support_top.step) |
| Lower support | [throttle_support_bottom.step](step/throttle_support_bottom.step) |

The base and pedal form a hinged lever, supported by a telescoping arm assembled from the upper and lower support parts. An adjustable spring provides resistance as the pedal is depressed and returns the pedal toward its resting position when released.

## Physical Prototype

<p>
  <img src="media/throttle_prototype_side.jpg" alt="Side view of the throttle prototype" width="48%">
  <img src="media/throttle_prototype_perspective.jpg" alt="Perspective view of the throttle prototype" width="48%">
</p>

*Side and perspective views of the assembled throttle pedal.*

## Electronics

![AS5600 magnetic encoder mounted at the pedal pivot](media/throttle_encoder.png)

An AS5600 magnetic rotary encoder measures the absolute angular position of the pedal. The magnet is fixed to the pivot shaft, allowing the sensor to measure the pedal angle without mechanical contact. The angle readings are sent to an Arduino Pro Micro for processing.

The AS5600 supports I²C communication as well as analog and PWM outputs. The exact interface used by this prototype should be confirmed in the [software directory](software/).
