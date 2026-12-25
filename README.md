# susp_sim

Simulates any suspension geometry over any terrain. Both are described in text
files that follow the templates built into the program, so a new design needs no
programming.

## Build

Needs CMake 3.28+ and a C++20 compiler. The first build downloads its libraries
(Eigen, yaml-cpp, raylib and, for the tests, Catch2).

```bash
cmake -S . -B build
cmake --build build -j
```

## Use

List the starter files, save the ones you want, and edit them:

```bash
./build/susp_sim template
./build/susp_sim template suspension double_wishbone > my_suspension.yaml
./build/susp_sim template terrain rough_road > my_road.yaml
./build/susp_sim template vehicle sports_sedan > my_car.yaml
```

`check` looks for mistakes and says how to fix them:

```bash
./build/susp_sim check my_suspension.yaml my_road.yaml my_car.yaml
```

`sweep` moves a wheel through its travel and measures its alignment: camber,
toe, caster, track change, motion ratio and roll centre height. Use `--steer` to
move the steering rack instead.

```bash
./build/susp_sim sweep my_suspension.yaml --travel -80:80 --csv alignment.csv
./build/susp_sim sweep my_suspension.yaml --view
```

`run` drives a vehicle, or a single suspension on a test rig, over a terrain:

```bash
./build/susp_sim run my_car.yaml my_road.yaml --speed 15 --view
./build/susp_sim run my_car.yaml my_road.yaml --speed 15 --csv results.csv
./build/susp_sim run my_car.yaml skid_pad --maneuver lane_change --view
./build/susp_sim run my_suspension.yaml my_road.yaml --speed 10 --view
```

In the 3D view of a vehicle, the arrow keys let you drive it yourself.

Anywhere a file is expected, the name of a starter file works too, so
`./build/susp_sim run off_roader off_road --speed 5 --view` runs without any
files of your own. `examples/every_layer.yaml` shows every kind of terrain.

## Test

```bash
ctest --test-dir build -j8
```
