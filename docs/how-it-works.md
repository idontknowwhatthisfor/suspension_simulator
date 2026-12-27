# How it works

## Geometry

Each joint is a set of equations that must equal zero, such as "these two points
coincide" or "this rod keeps its length". `sweep` holds the chassis still, moves the
wheel a little at a time, and solves for the position of every part with
Newton-Raphson iteration. Joints close to better than a millionth of a millimetre.

The steering axis and the roll centre are measured from how the parts actually move,
not from ball joint positions, so they work for any linkage. A roll centre is where
the ground would have to pivot, seen from the car.

## Motion

`run` steps through time, 1 ms at a time by default. Each step:

1. finds where each wheel touches the ground,
2. adds up springs, dampers, tires, brakes, drive and gravity,
3. solves for the joint forces that keep every joint closed at the end of the step,
4. removes any velocity that would pull joints apart in the next one.

Steps 3 and 4 are the RATTLE method, which neither drains nor adds energy over time.
Stiff springs and dampers are solved together with the motion they cause, so they
stay stable. A run starts from the position where every force balances.

## Tires and ground

A fan of 85 spokes in each of three slices across the tire feels for the ground.
Spokes that reach it early push back along themselves. A kerb therefore pushes the
wheel backwards as well as up, and a gap narrower than the tire is bridged.

The steel belt under the tread ties the spokes together: a dent draws in the tread
beside it, fading to a third over 17% of the radius. That distance comes from the
measured footprint of a car tire ([Lee and Taheri, 2019](https://doi.org/10.1177/0954407018771253)).
It is why a narrow obstacle still carries a good share of the load.

On flat ground the result is exactly the vertical stiffness or load curve in the
file. Without a curve, the rim takes over past 70% of the sidewall and the tire
becomes nine times stiffer.

Grip follows Pacejka's magic formula in its simplest form, with one limit shared by
braking and cornering. It builds up over a short rolling distance, which also lets
the brakes hold a parked car still.

## Hard parts and locked wheels

Skids, skid plates and the corners of the body are covered in points that cannot sink
into the ground. A point that does is pushed out the shortest way, with a friction of
0.4. That is how an axle comes to rest on a boulder.

A locked differential is a stiff shaft between two wheels, or between two axles. It
passes on whatever torque keeps them turning together. On ground with good grip the
wheels then have to slip in a turn, and the car pushes wide.

## What it has been checked against

The test suite compares the program with theory or with independent solutions:

| Test | Compared with |
|---|---|
| Camber, track change and motion ratio of a double wishbone | Hand-solved four-bar linkage |
| Roll centre | Drawing-board construction |
| Steering axis | The line through both ball joints |
| Pendulum period, up to 120° swings | Exact elliptic integral |
| Damped spring | Textbook solution, with error falling fourfold when the step is halved |
| Quarter car | A separate Runge-Kutta solution |
| Spinning wheel on an arm | Gyroscope precession formula |
| Random roads | The ISO 8608 spectrum |
| Cornering, braking and accelerating cars | Balance of forces and moments |
| Squat of a four-link car under power | The side view of its links |

These show that the equations are solved correctly. How close they come to reality was
tested on [a real truck](../validation/fed_alpha/README.md) with public design data and
road tests. Its pitch, lean and rocking came out within 17%. Jolts over obstacles were 11%
off on average against one published source and 20% against another, which disagrees with
the first.

For any other vehicle, expect that much only with numbers as good as that truck's. The
tires matter most.

## Limits

- **Parts are rigid.** Twist beams and leaf springs, which work by bending, can only
  be approximated with several parts and springs.
- **The ground is solid.** There is no mud, sand or snow that gives way, and rocks stay
  where they are.
- **Tires are simplified.** The presets are typical values, good for comparing
  designs. There is no self-aligning torque, temperature or wear.
- **Bodies do not flex.** A real frame adds its own shaking to a hard hit.
- **Drivetrains are simple.** Differentials are open or locked, and there is no gearbox,
  clutch, ABS or traction control. A car's `top_speed` stands in for its gears.
- **There is no air resistance or downforce**, so cars get to their top speed sooner than
  real ones.
- **Only the wheels, the body's eight corners, skids and skid plates** can hit the ground.
  Bare arms, springs and rods pass through it, and nothing but a wheel feels a 3D model.
