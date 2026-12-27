# Vehicle and maneuver files

## Vehicles

A vehicle is a chassis on two or more axles, each with a suspension file.

```bash
susp_sim template vehicle sports_sedan > my_car.yaml
susp_sim check my_car.yaml
```

**Axes:** x forward, y left, z up, with the origin on the ground midway between the
front wheels. **Units:** lengths in mm, everything else in SI units.

```yaml
version: 1
kind: vehicle
name: my_car
chassis: {mass: 1400, com: [-1350, 0, 540], inertia: [480, 2100, 2350]}
axles:
  - {name: front, suspension: double_wishbone, x: 0, steered: true, brake_share: 0.65}
  - {name: rear, suspension: multilink, x: -2700, drive_share: 1, brake_share: 0.35}
steering: {rack_travel: 65}
engine: {max_wheel_torque: 3600, max_power: 180000, top_speed: 69.4}
brakes: {max_wheel_torque: 6500}
body: {size: [4600, 1500, 1420], front_overhang: 850, clearance: 150}
```

| Section | Keys |
|---|---|
| `chassis` | `mass` without wheels and suspension parts, `com`, and `inertia` as in a suspension file |
| `axles` | See below |
| `steering` | `rack_travel` in mm each way at full lock |
| `engine` | `max_wheel_torque` in N·m on all driven wheels together, and `max_power` in W. `top_speed` in m/s is where the engine stops pulling; left out, the car never stops gaining speed. `center_differential: locked` keeps the driven axles turning together |
| `brakes` | `max_wheel_torque` in N·m on all wheels together |
| `sensors` | Accelerometers on the body. See below |
| `body` | Outline used for drawing and for hitting the ground: `size` as `[length, width, height]`, `front_overhang` ahead of the front axle, `clearance` below. `skid_plate: true` lets the whole underside hit the ground, not only its corners. `style: buggy` draws a tube frame instead of a car. All optional |

| Axle key | Meaning |
|---|---|
| `name` | Appears in results, such as `front_left_load_N` |
| `suspension` | A file relative to this one, or a starter file's name |
| `x` | Where the suspension's origin goes. Negative behind the front axle |
| `steered` | `true` to connect it to the steering |
| `steer_ratio` | Rack travel relative to the front. Negative turns the other way, for rear steering |
| `drive_share`, `brake_share` | How the axles divide the torque. 1 and 1 is half each |
| `differential` | `open` (default) or `locked`. Open, a wheel that hangs in the air takes the drive from the other one. Locked, both turn together |
| `tire` | Replaces the tire in the suspension file. Same settings as there |

The program works out by itself which way each rack must move to turn left.

The top speed counts at the wheels, so they cannot race when they lose their grip
either. The engine's pull fades over the last 5% before it. The starter cars are as fast
as real ones of the same kind, and reach that speed on the `highway` terrain with the
`flat_out` maneuver:

| Car | Top speed | Taken from |
|---|---|---|
| `formula` | 110 km/h | [Student racing cars](https://saemobilus.sae.org/content/2004-01-3554/), which do not get faster on their tight tracks |
| `hatchback` | 204 km/h | [VW Golf 1.0 TSI](https://www.auto-data.net/en/volkswagen-golf-vii-1.0-tsi-115hp-bluemotion-23263) with 115 hp |
| `off_roader` | 175 km/h | [Toyota Land Cruiser 2.8 D-4D](https://www.auto-data.net/en/toyota-land-cruiser-prado-j150-facelift-2017-3-door-2.8-d-4d-177hp-4wd-32890) with 177 hp |
| `rock_crawler` | 48 km/h | [Its gears](rock-crawler.md#where-the-numbers-come-from), in low range |
| `sports_sedan` | 250 km/h | [BMW 330i](https://www.auto-data.net/en/bmw-3-series-sedan-g20-lci-facelift-2022-330i-245hp-steptronic-45814) with 245 hp |

A sensor records the vertical acceleration of a point on the body, as
`driver_seat_accel_z_g` for this one:

```yaml
sensors:
  - {name: driver_seat, at: [-1500, 400, 700], filter: 30}
```

`filter` smooths the signal with a four-pole Butterworth low-pass filter at that
frequency in Hz, as test equipment does. Leave it out for the raw signal.

## Maneuvers

A maneuver says what the driver does. Choose one with `--maneuver`; the default is
`cruise`.

```yaml
version: 1
kind: maneuver
name: brake_in_a_turn
speed: 20
duration: 6
throttle: 0
brake: [[2.0, 0], [2.2, 0.5]]
steer: [[0.5, 0], [0.8, 0.1]]
```

| Key | Meaning |
|---|---|
| `speed` | m/s at the start. A slower car starts at its top speed. Or a list of `[time, m/s]` to follow, such as a recorded drive |
| `duration` | s. Left out, the run ends with the list of speeds or the terrain |
| `throttle`, `brake` | 0 to 1. Leave out both to hold the starting speed |
| `crawl` | `true` to hold the speed of the wheels instead of the car, as the lowest gear of an off-roader does. They keep turning, and pull harder, when something is in the way. With the arrow keys, the throttle then sets the speed and letting go holds the car |
| `steer` | −1 (full right) to 1 (full left). Leave it out to stay in the middle of the road |

Pedals and steering are a number, or a list of `[time, value]` pairs joined by
straight lines.
