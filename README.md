# susp_sim

Simulates any suspension geometry over any terrain. Suspensions, terrains and
vehicles are text files that follow the templates built into the program, so a new
design needs no programming.

![An off-roader crossing a trail, with live charts of each wheel](docs/images/run.png)

- **Any linkage of rigid parts**: wishbones, struts, multilink, trailing arms, solid
  axles, pushrods and rockers, or something new.
- **Any solid ground**: random roads of a given ISO 8608 class, bumps, kerbs, hills,
  potholes, ditches, rocks, heightmap pictures, measured profiles and 3D models.
- **Alignment sweeps**: camber, toe, caster, track change, motion ratio and roll centre.
- **Complete vehicles** with steering, drive and brakes, live in 3D or straight to CSV.
- **Compared with reality**: [a truck rebuilt from public data](validation/fed_alpha/README.md)
  repeats its own road tests.

## Build

Needs CMake 3.28+ and a C++20 compiler. The first build downloads its libraries:
Eigen, yaml-cpp, raylib and, for the tests, Catch2.

```bash
cmake -S . -B build
cmake --build build -j4
```

Add `-DSUSP_BUILD_VIEWER=OFF` to the first command to leave out the 3D view. Built
and tested on macOS with Apple Clang.

## Use

Start it without arguments to pick one of the starter cars and an environment from a
menu:

```bash
./build/susp_sim
```

While it drives, the arrow keys let you take over, and Escape goes back to the menu.

The command line can do the same, with your own files too:

```bash
./build/susp_sim run off_roader off_road --speed 5 --view
```

Or climb over boulders with [a rock crawler](docs/rock-crawler.md):

```bash
./build/susp_sim run rock_crawler rock_trail --maneuver crawl --view
```

![A tube-framed buggy climbing a steep slope of broken rock](docs/images/rock_crawler.png)

To make your own, list the starter files, save the ones you want and edit them:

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

`sweep` moves a wheel through its travel, or the steering rack with `--steer`, and
measures the alignment:

```bash
./build/susp_sim sweep my_suspension.yaml --travel -80:80 --csv alignment.csv
./build/susp_sim sweep my_suspension.yaml --view
```

`run` drives a vehicle over a terrain. A suspension on its own is put on a test rig:

```bash
./build/susp_sim run my_car.yaml my_road.yaml --speed 15 --csv results.csv
./build/susp_sim run my_car.yaml skid_pad --maneuver lane_change --view
./build/susp_sim run my_suspension.yaml my_road.yaml --speed 10 --view
```

Anywhere a file is expected, the name of a starter file works too. Run
`./build/susp_sim help` for every option.

![A double wishbone suspension leaning, with charts of its alignment](docs/images/sweep.png)

## Documentation

- [Suspension files](docs/suspension-format.md)
- [Terrain files](docs/terrain-format.md)
- [Vehicle and maneuver files](docs/vehicle-format.md)
- [How it works, what it was checked against, and its limits](docs/how-it-works.md)
- [The rock crawler, and how it was designed](docs/rock-crawler.md)
- [A real truck, recreated](validation/fed_alpha/README.md)

## Test

```bash
ctest --test-dir build -j8
```
