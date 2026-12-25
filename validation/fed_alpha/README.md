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
| NATO lane change at 50 km/h | Fastest roll to the right and left | 3.7, 3.4 °/s | 3.1, 3.2 °/s |
| Steering at full lock | Turning circle between walls | 15.5 m | 15.4 m |
| 100 mm half-round, 8 to 48 km/h | Peak acceleration at the driver's seat | 0.67 to 1.05 g | 0.60 to 0.82 g |
| 200 mm half-round, 8 to 48 km/h | The same | 0.79 to 2.57 g | 0.75 to 2.15 g |

Over the twelve obstacle runs, the average error is 20%. Results published for the
same truck in Project Chrono, a well-known research simulator, are 49% off.

## Try it

From the top folder of the project:

```bash
python3 validation/fed_alpha/compare.py
./build/susp_sim run validation/fed_alpha/fed_alpha_40psi.yaml validation/fed_alpha/half_round_200mm.yaml --speed 6.7 --view
./build/susp_sim run validation/fed_alpha/fed_alpha.yaml --maneuver validation/fed_alpha/lane_change.yaml --view
```

The first repeats every test and prints the comparison, and `--chart` draws the
picture above. The others show an obstacle and the lane change in 3D.

## What it was given

- **Design data:** joint positions, masses, springs, dampers, stops, the anti-roll bar
  and measurements of the tires.
- **What the driver did:** the recorded speeds, and a brake pedal that gives the 0.68 g
  the anti-lock brakes reached. The steering in the lane change was not published, so
  it was found by trial until the truck turned at the recorded rate.

Everything in the table is the simulator's answer. The design numbers were not tuned
to improve it. One assumption about the tires was settled after seeing the results, and
is explained below.

## Where it is wrong

- **200 mm half-round at 16 to 24 km/h: 35 to 62% too harsh.** The cause is not known.
  Rubber bushings in the arms or dampers that go easier at high speed change it by
  less than 5%. Hits like these squeeze the tires with twice the load they were
  measured at, and move the dampers over four times as fast.
- **100 mm half-round: 9 to 22% too soft.** Tire pressure matters here. The tests were
  reported at 40 psi. At 60 psi the simulated truck would be 11% too harsh.
- **Pitch during the long acceleration: the real nose stays up to 0.4° higher.** Its
  sensor would also have shown the slope of the test road, which was not published.

## Choices behind the numbers

Published data leaves some things open. This is what each choice does to the average
error on the obstacles:

| Choice | Error |
|---|---|
| As it is here | 20% |
| The rim meets the road when a tire is squashed 105 mm, not 150 mm | 29% |
| Slow and quick damping add up in rebound, instead of one turning into the other | 22% |
| Dampers go easier beyond 0.33 m/s, where their measurements end | 22% |
| Rubber bushings in the arms | 22% |
| Tires at 60 psi, not 40 psi | 23% |

- **The rim** matters most, and was settled after seeing the results. The tire file says
  105 mm, but that looks like a rule of thumb: it is the same at both pressures and half
  the height of the sidewall. A sidewall of 213 mm folds flat at about 150 mm.
- **The dampers** are frequency-selective, with one curve for slow movements and one for
  quick ones. Project Chrono's code adds the two in rebound. In compression they are
  nearly equal, though, so they must be two measurements of the same damper.
- **The anti-roll bar** is the least certain design number: Project Chrono also holds an
  unused value 6.7 times stiffer. The lane change supports the one used here. With the
  other, the body would roll about half as fast as it really did.
- **Estimated, because not published:** the tires' rolling resistance and relaxation
  length (typical for trucks), and a front overhang of 850 mm. A relaxation length of
  300 or 600 mm instead of 450 mm moves the swings after the stop by about 0.03 g.

The recorded curves in `measured` were traced from printed charts, so they are good to
about the width of a line.

## Sources

- **Design data:** [Project Chrono](https://github.com/projectchrono/chrono/tree/main/src/chrono_models/vehicle/feda),
  FEDA vehicle model and [tire files](https://github.com/projectchrono/chrono/tree/main/data/vehicle/feda/tires),
  under the license below.
- **Recordings, and Project Chrono's results:** L. S. Kjellberg, [Modelling, simulation
  and analysis of multi-wheeled military vehicles](https://kth.diva-portal.org/smash/get/diva2:1900908/FULLTEXT01.pdf),
  KTH Royal Institute of Technology, 2024. Figures 6 to 11, tables 2 and 3. It gives the
  circle test a radius of 15 m, but the test plan says 30 m and the recording agrees.
- **The test programme:** Michigan Technological University, [Cooperative Demonstration of
  Technology](https://www.mtu.edu/cdt/downloadable-materials/cdt-technical-memorandum.pdf), 2018.
- **Turning circle:** NATO STO-TM-AVT-308, Annex K. Second-hand: seen in a search result,
  not in the document itself.

The circle test is not in the table, because its published chart cannot show anything
new: speed and radius alone fix the turning rate and the sideways acceleration.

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
