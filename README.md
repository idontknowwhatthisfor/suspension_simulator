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

```bash
./build/susp_sim template                                       # list the starter files
./build/susp_sim template suspension double_wishbone > my_car.yaml
./build/susp_sim check my_car.yaml
./build/susp_sim sweep my_car.yaml --travel -80:80 --csv alignment.csv
```

`sweep` moves the wheel through its travel and lists camber, toe, caster, track
change, motion ratio and roll centre height. Use `--steer` to move the steering
rack instead, and `--view` to watch it move in 3D:

```bash
./build/susp_sim sweep my_car.yaml --view
```

`run` drives the suspension over a terrain, carrying a weight on a test rig:

```bash
./build/susp_sim template terrain rough_road > my_road.yaml
./build/susp_sim run my_car.yaml my_road.yaml --speed 15 --view
./build/susp_sim run my_car.yaml my_road.yaml --speed 15 --csv results.csv
```

Terrains are built from layers: random roads of a given ISO 8608 class, bumps,
steps, slopes, waves, potholes, ditches, heightmap pictures, measured road
profiles and 3D models. `examples/every_layer.yaml` shows all of them.

## Test

```bash
ctest --test-dir build -j8
```
