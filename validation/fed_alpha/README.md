# A real truck, recreated

The FED-Alpha is a 6.4-tonne truck that Ricardo built for the US Army to show how
little fuel a military vehicle can use. NATO chose it to test vehicle simulators
against, so its design data and instrumented road tests are public. That is rare:
manufacturers seldom publish where a suspension's joints are.

Here it is rebuilt from the published numbers and put through the same tests.

![Recordings of the real truck next to the simulation](comparison.png)

| Test | What is compared | Real truck | susp_sim |
|---|---|---|---|
| Hard stop from 33 km/h | How it rocks after stopping: three swings | 0.33, −0.15, 0.06 g | 0.33, −0.14, 0.06 g |
| Full throttle, then brakes | Pitch, nose up and nose down | 1.6°, 1.6° | 1.7°, 1.7° |
| NATO lane change at 50 km/h | How far the body leans, right and left | 2.2°, 2.0° | 1.8°, 1.7° |
| 30 m circle | Extra steering needed at 0.5 g | 8% | 9% |
| 4 inch half-round, 8 to 48 km/h | Peak jolt at the driver's seat | 0.67 to 1.05 g | 0.61 to 0.84 g |
| 8 inch half-round at 35 km/h | The same | 2.5 g | 2.1 g |
| 10 inch half-round at 29 km/h | The same | 2.5 g | 2.5 g |
| 12 inch half-round at 24 km/h | The same | 2.5 g | 2.9 g |

NATO asked the makers of professional simulators to predict this truck too. The speed
at which the driver's seat jolts to 2.5 g was one of the tests:

| Obstacle | Real truck | susp_sim | Five other simulators |
|---|---|---|---|
| 8 inch | 35 km/h | over 60 km/h | 27 to 50 km/h |
| 10 inch | 29 km/h | 29 km/h | 17 to 35 km/h |
| 12 inch | 24 km/h | 21 km/h | 10 to 25 km/h |

Not all five gave a figure for every obstacle.

## Try it

From the top folder of the project:

```bash
python3 validation/fed_alpha/compare.py
./build/susp_sim run validation/fed_alpha/fed_alpha_40psi.yaml validation/fed_alpha/half_round_8in.yaml --speed 6.7 --view
./build/susp_sim run validation/fed_alpha/fed_alpha.yaml --maneuver validation/fed_alpha/lane_change.yaml --view
```

The first repeats every test and prints the comparison, and `--chart` draws the
picture above. The others show an obstacle and the lane change in 3D.

## What it was given

- **Design data:** joint positions, masses, springs, dampers, stops, the anti-roll bar,
  the outline of the body and measurements of the tires.
- **What the driver did:** the recorded speeds, and a brake pedal that gives the 0.68 g
  the anti-lock brakes reached. The steering in the lane change was not published, so
  it was found by trial until the truck turned at the recorded rate.
- **The steering stops.** Where they are is not published, so they were set to give the
  real turning circle of 15.5 m between walls. The professional simulators were allowed
  to do the same.

Everything in the tables is the simulator's answer. The design numbers were not tuned here
to improve it. The model was finished before the steering angles and the 2.5 g speeds were
known. Since then only the steering stops and the outline of the body have changed, which
moved no figure in the tables by more than 1%.

## Where it is wrong

- **Jolts over obstacles do not grow with speed as they should.** They are too soft over
  4 inches (15% on average). Over 8 inches they level off, so the 2.5 g the real truck
  felt at 35 km/h is never reached. Over 12 inches they are 14% too harsh. Hits like
  these squeeze the tires with twice the load they were measured at, and move the
  dampers over four times as fast, so the design data itself is a guess there.
- **The body leans 15 to 17% too little** in the lane change.
- **Pitch during the long acceleration: the real nose stays up to 0.4° higher.** The
  truck was driven both up and down a slightly sloping road, and its sensor would have
  shown that slope as well.

## The steering arm

On a slow 30 m circle the real truck's steering arm stands at 6.3°. With the 250 mm arm
from Project Chrono's files, the simulated one would stand at 5.1°, 19% less. That is not
because the simulated truck steers wrongly:

- **Its wheels point the right way.** A truck this long needs its front wheels at 6.3° on
  average to drive that circle, and that is where they are. The arm's length only turns
  the linkage's movement into an angle.
- **Nothing else matters enough.** Softer or stiffer tires, less grip, a body 30 mm
  higher or lower, wheels toed in by 1° and any front suspension joint moved by 10 mm
  change the arm's angle by about 4% at most. Driving a circle of 24 m instead of 30 m
  would explain it, but a recording of this test in the thesis shows 32.5 m.

Two tests of the real truck say that 250 mm is too long:

| What was measured | Arm length that fits |
|---|---|
| The arm stands at 6.3° on a slow 30 m circle | 202 mm |
| The arm stops at 27°, and at full lock the truck turns in 15.5 m between walls | 232 mm |

It does not look like a measured length either. It is a round number among joints given
to a hundredth of a millimetre, and the arm's mass, thickness and inertia are the same as
in [Chrono's Humvee](https://github.com/projectchrono/chrono/blob/main/src/chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArm.cpp).

The two lengths should be equal, so the real one is still open, somewhere from 200 to
240 mm. A 240 mm arm would fit both tests if the real linkage had 4 mm of free play. The
professional simulators, whose makers were given the truck's data, do not settle it. Three
of them published the arm's angle at low speed, and their 5.4° to 6.4° takes an arm of 200
to 235 mm.

So the table at the top compares only how much the steering grows with speed, which does
not depend on the arm's length.

## The two sources disagree

A thesis lists the peak jolts at six speeds for the 4 and 8 inch obstacles. For 8 inches
it puts 2.5 g at about 47 km/h. NATO's own report puts it at 35 km/h. Both describe the
same tests, so at least one of them is wrong. The test stopped at the first run over
2.5 g and the thesis's list ends just above that, which hints that its speeds are too
high.

Against the thesis, this simulator is 15% off over 4 inches and 24% over 8. The thesis's
own results with Project Chrono, a well-known research simulator, are 35% and 62% off.
With the speeds in doubt, the figures for 8 inches say little.

## Choices behind the numbers

Published data leaves some things open. This is what each choice does to the average
error over obstacles, against each source:

| Choice | Thesis, 4 and 8 inch | NATO, 8 to 12 inch |
|---|---|---|
| As it is here | 20% | 11% |
| The rim meets the road when a tire is squashed 105 mm, not 150 mm | 30% | 27% |
| Slow and quick damping add up in rebound, instead of one turning into the other | 21% | 11% |
| Dampers go easier beyond 0.33 m/s, where their measurements end | 21% | 18% |
| Rubber bushings in the arms | 21% | 12% |
| Tires at 60 psi, not 40 psi | 24% | 12% |

- **The rim** matters most. The tire file says 105 mm, but that looks like a rule of
  thumb: it is the same at both pressures and half the height of the sidewall. A
  sidewall of 213 mm folds flat at about 150 mm. This was settled after comparing with
  the thesis. NATO's figures came later and support it.
- **The dampers** are frequency-selective, with one curve for slow movements and one for
  quick ones. Project Chrono's code adds the two in rebound. In compression they are
  nearly equal, though, so they must be two measurements of the same damper.
- **The anti-roll bar** is the least certain design number: Project Chrono also holds an
  unused value 6.7 times stiffer. The lane change supports the one used here. With the
  other, the body would lean less than half as far as it really did.
- **The tire pressure** over obstacles is 40 psi according to the thesis. NATO's report
  does not give it.
- **Estimated, because not published:** the tires' rolling resistance and relaxation
  length (typical for trucks). A relaxation length of 300 or 600 mm instead of 450 mm
  moves the swings after the stop by about 0.03 g.

The recorded curves in `measured` were traced from printed charts, so they are good to
about the width of a line.

## Sources

- **Design data:** [Project Chrono](https://github.com/projectchrono/chrono/tree/main/src/chrono_models/vehicle/feda),
  FEDA vehicle model, [tire files](https://github.com/projectchrono/chrono/tree/main/data/vehicle/feda/tires)
  and [3D shape of the body](https://github.com/projectchrono/chrono/tree/main/data/vehicle/feda/meshes),
  which was made from the CAD files. All are under the license below.
- **NATO's report:** STO technical report CDT-308, [Cooperative Demonstration of
  Technology](https://www.mtu.edu/cdt/downloadable-materials/cdt-final-report.docx) (115 MB),
  hosted by Michigan Technological University, whose Keweenaw Research Center ran the
  tests in 2018. Table 3 and figures 4, 7, 11, 12 and 15.
- **The thesis:** L. S. Kjellberg, [Modelling, simulation and analysis of multi-wheeled
  military vehicles](https://kth.diva-portal.org/smash/get/diva2:1900908/FULLTEXT01.pdf),
  KTH Royal Institute of Technology, 2024. Figures 6 to 9 and 11, tables 2 and 3.

### License of the design data

Copyright (c) 2016, Project Chrono Development Team. All rights reserved.

Redistribution and use in source and binary forms, with or without modification, are
permitted provided that the following conditions are met:

- Redistributions of source code must retain the above copyright notice, this list of
  conditions and the following disclaimer.
- Redistributions in binary form must reproduce the above copyright notice, this list of
  conditions and the following disclaimer in the documentation and/or other materials
  provided with the distribution.
- Neither the name of the copyright holder nor the names of its contributors may be used
  to endorse or promote products derived from this software without specific prior
  written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
