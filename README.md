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

`run` simulates the suspension carrying a weight on a test rig. It finds the
resting position first, and `--drop` lets go from above it:

```bash
./build/susp_sim run my_car.yaml --drop 50 --csv drop.csv
```

## Test

```bash
ctest --test-dir build -j8
```
