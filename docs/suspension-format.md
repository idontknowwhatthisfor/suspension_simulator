# Suspension files

A suspension file describes one corner or axle: named points in space, the solid
parts that move, how they are joined, and the springs that push on them. There is
no list of supported suspension types. Any arrangement of rigid parts works.

Start from the closest starter file rather than from nothing:

```bash
susp_sim template suspension double_wishbone > my_suspension.yaml
susp_sim check my_suspension.yaml
```

**Axes:** x forward, y left, z up. The origin is on the ground, midway between the
wheels. **Units:** lengths are in mm. Everything else is in SI units: kg, N, N/m,
N·s/m, kg·m². Angles are in degrees.

## Designing your own

A loose part can move in 6 ways. Every joint takes some away. For a working
suspension, exactly **one way must be left for each wheel**: up and down.

A double wishbone has two moving parts on each side, so 12 ways to move. Its
revolute joint removes 5, its ball joint 3 and its three rods 1 each. 12 − 11 = 1.

`susp_sim check` does this count for you, including cases where two joints do the
same job. It tells you when a wheel can move in too many ways or not at all.

## Top level

| Key | Meaning |
|---|---|
| `version` | `1` |
| `kind` | `suspension` |
| `name` | Any name |
| `mirror` | `true` to describe one side and copy it to the other. `false` for a single wheel |
| `points` | Named positions, `[x, y, z]`, at the design ride height |
| `bodies` | The moving parts |
| `joints` | How the parts are connected |
| `forces` | Springs, dampers, stops and anti-roll bars. Optional |
| `skids` | Hard parts that can hit the ground. Optional |
| `wheel` | The wheel and its tire |
| `rig` | The weight it carries when run without a vehicle. Optional |

## Bodies

```yaml
bodies:
  upright: {mass: 12.0, com: [0, 710, 300], inertia: [0.20, 0.15, 0.20]}
```

| Key | Meaning |
|---|---|
| `mass` | kg |
| `com` | Centre of mass, mm |
| `inertia` | About the centre of mass, kg·m²: `[xx, yy, zz]`, or `[xx, yy, zz, xy, xz, yz]` |
| `shared` | `true` for a part that joins both sides, such as a solid axle. It is not copied |

The `chassis` always exists and must not be listed.

## Joints

| Type | Allows | Removes | Needs |
|---|---|---|---|
| `spherical` | Any rotation | 3 | `bodies`, `at` |
| `revolute` | Turning about an axis | 5 | `bodies`, `axis` |
| `cylindrical` | Turning about and sliding along an axis | 4 | `bodies`, `axis` |
| `slider` | Sliding along an axis | 5 | `bodies`, `axis` |
| `fixed` | Nothing | 6 | `bodies`, `at` |
| `link` | Everything but a change of length | 1 | `from`, `to` |
| `bushing` | Everything, against stiff rubber | – | `bodies`, `at`, `stiffness` |

- `bodies` is the two parts that are joined: `[chassis, lower_arm]`.
- `at` is a point name. `axis` is two point names.
- `from` and `to` are written as part and point: `lower_arm.spring_low`.
- `name` is optional and appears in messages.
- `mirror: false` keeps a joint from being copied to the other side. It can then
  only connect the chassis and `shared` parts.

A `link` is a massless rod with a ball joint at each end. Use it for tie rods,
Panhard bars, and arms that carry no spring.

**Steering.** `steer: true` on a link lets the steering rack move its `from` end. It
moves sideways unless `steer_direction: [x, y, z]` says otherwise. The rack is on the
chassis, or on a `shared` part: a hydraulic ram that rides on a solid axle, as in
`crawler_front`, does not steer the wheels when the axle moves.

**Bushings** are springs, so they do not count as removing movement. `sweep` and
`check` treat them as ball joints.

```yaml
joints:
  - {type: bushing, bodies: [chassis, lower_arm], at: lca_front, axis: [lca_front, lca_rear],
     stiffness: {radial: 8.0e6, axial: 1.0e6, twist: 60, tilt: 900}}
```

`radial` and `axial` are in N/m, `twist` and `tilt` in N·m/rad. `damping_time`
(s, default 0.0015) times the stiffness gives the damping.

## Forces

**`spring_damper`** pushes two points apart.

| Key | Meaning |
|---|---|
| `from`, `to` | Its two ends |
| `stiffness` | N/m |
| `free_length` | Length without load, mm. Or give `preload` instead: the force in N at the design position |
| `bump_damping`, `rebound_damping` | N·s/m while shortening and lengthening |
| `spring_curve` | Instead of `stiffness`: a list of `[compression mm, force N]` |
| `damper_curve` | Instead of the damping values: a list of `[shortening speed m/s, force N]` |
| `damper_lag` | ms a damper takes to build up its force, for frequency-selective dampers. Default 0 |
| `quick_damper_curve` | What such a damper does at first, before the lag has passed. Default no force |

Leave out the spring keys for a damper on its own, or the damping keys for a
spring on its own. A spring only pushes: beyond its free length it is loose. Its ends
never come closer than a quarter of their distance at the design position, because the
coils or tubes meet first.

**`bump_stop`** ends the travel. It pushes back when the distance between `from`
and `to` drops below `min_length`, and pulls back above `max_length` (mm, one or
both). `stiffness` is in N/m and `damping` in N·s/m. After `solid_after` mm the rubber
is squeezed flat and metal meets metal. The default is 60, or half of `min_length` if
that is less. For a stop that hardens gradually, give a `curve` instead of `stiffness`:
a list of `[mm past the limit, force N]` that starts with `[0, 0]`.

**`anti_roll_bar`** joins the two sides, so it needs `mirror: true`. `at` is where
it pushes on a moving part, such as `lower_arm.arb_link`. `stiffness` is the force
in N on each end, per metre of height difference between the ends.

**`torsion_spring`** twists between two parts about an `axis`. `stiffness` is in
N·m/rad, `damping` in N·m·s/rad, and `preload` is the torque in N·m at the design
position. A positive torque turns the second body by the right-hand rule about the
line from the first axis point to the second.

## Skids

Arms and axles pass through the ground, unless they are given a hard shape:

```yaml
skids:
  - {name: diff_housing, at: axle.diff, radius: 150}
  - {name: axle_tube, from: axle.diff, to: axle.tube_end, radius: 45}
```

`at` makes a ball, and `from` and `to` a round bar between two points of the same part.
`radius` is in mm. They slide over the ground with a friction of 0.4. `mirror: false`
keeps a skid on one side.

## Wheel

| Key | Default | Meaning |
|---|---|---|
| `body` | | The part it is mounted on |
| `center` | | Point name |
| `radius`, `width` | | mm |
| `rim_radius` | from the size | mm. Give it for tires with a tall sidewall, which can be squashed further before the rim takes over |
| `mass` | 20 | kg, with tire, rim and brake disc |
| `spin_inertia` | from the mass | kg·m² about the axle |
| `camber` | 0 | At design height. Negative leans the top inwards |
| `toe` | 0 | At design height. Positive is toe-in |
| `drive_reaction` | `chassis` | `body` for a live axle, which feels the drive torque itself |
| `tire` | `road_default` | A preset, or settings |

Presets are `road_default`, `all_terrain` and `race_slick`. To change some settings,
start from a preset:

```yaml
wheel:
  tire: {preset: road_default, stiffness: 250000, friction: 1.1}
```

| Tire setting | `road_default` | Meaning |
|---|---|---|
| `stiffness` | 220000 | Vertical, N/m |
| `load_curve` | – | Instead of `stiffness`: a measured list of `[squash mm, load N]` on flat ground, from `[0, 0]` until the rim touches |
| `damping` | 300 | Vertical, N·s/m |
| `friction` | 1.0 | Peak grip at the nominal load, multiplied by the ground's own |
| `side_friction` | as `friction` | The same for cornering. Truck tires have about 20% less |
| `nominal_load` | 4000 | N |
| `load_sensitivity` | 0.10 | Share of grip lost when the load doubles |
| `cornering_stiffness` | 16 | Side force per newton of load, per radian of slip angle |
| `slip_stiffness` | 22 | Drive or brake force per newton of load, per unit of slip |
| `camber_stiffness` | 0.8 | Side force per newton of load, per radian of camber |
| `shape` | 1.4 | 1 to 1.9. Higher means grip falls away more sharply past its peak |
| `relaxation_length` | 300 | mm rolled before the tire reacts fully |
| `rolling_resistance` | 0.012 | Drag per newton of load |

## Rig

| Key | Default | Meaning |
|---|---|---|
| `sprung_mass` | 350 | kg on each wheel |
| `com_height` | 500 | Height of that weight, mm |
