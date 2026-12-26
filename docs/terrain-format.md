# Terrain files

A terrain is a rectangle of ground built from layers. The heights of all layers are
added together, so a bump on a slope on a rough road is three layers.

```bash
susp_sim template terrain rough_road > my_road.yaml
susp_sim check my_road.yaml
```

**Axes:** x along the road, y to the left, z up. **Units:** metres and degrees.
Vehicles start at x = `start_x`, in the middle of the road (y = 0). Beyond its
borders the ground carries on at the height of its edge.

## Top level

```yaml
version: 1
kind: terrain
name: my_road
size: {length: 200, width: 10}
start_x: 5
default_surface: {friction: 0.9}
layers:
  - {type: iso8608, class: C, seed: 42}
  - {type: bump, x: 30, length: 0.5, height: 0.08}
patches:
  - {x: [100, 120], friction: 0.2}
```

`friction` is the grip of the surface: about 0.9 for dry asphalt, 0.6 for wet
asphalt or dirt, 0.3 for snow and 0.1 for ice. A `patch` changes it within an area,
given as `[from, to]` in x and, if you like, in y. Later patches lie on top.

## Layers

For every layer, `x` is where the feature starts and `y` its centre-line. Settings
in brackets are optional.

| Type | Settings | What it is |
|---|---|---|
| `iso8608` | `class`, [`seed`, `x`, `length`] | Random road surface, from class A (very good) to H (very poor) |
| `bump` | `x`, `length`, `height`, [`y`, `width`] | Smooth hump across the road, or part of it |
| `half_round` | `x`, `radius`, [`y`, `width`] | Half a cylinder across the road, a standard test obstacle |
| `step` | `x`, `height`, [`ramp`] | Kerb. A negative height is a drop. It rises over `ramp` (0.02) |
| `slope` | `x`, `length`, `angle` | Hill. The ground stays at the height it reaches |
| `side_slope` | `x`, `length`, `angle` | Ground that leans sideways about the centre-line. A positive angle raises the left side |
| `sine` | `x`, `length`, `amplitude`, `wavelength`, [`side_phase`] | Regular waves. `side_phase: 180` puts the left and right wheels exactly out of step |
| `pothole` | `x`, `length`, `width`, `depth`, [`y`, `edge`] | Hole with a sloping rim `edge` (0.05) wide |
| `ditch` | `x`, `length`, `depth` | Rounded trench across the road |
| `rocks` | `x`, `length`, `size`, [`cover`, `y`, `width`, `friction`, `seed`] | Boulders lying close together, from `[smallest, largest]` across. They hide the share `cover` (0.6) of the ground |
| `boulder` | `x`, `size`, [`y`, `height`, `friction`, `seed`] | A single one, `size` across and half as high unless you give a `height` |
| `heightmap` | `file`, `x`, `max_height`, [`length`, `y`, `width`] | Grayscale picture (PNG, JPEG or BMP): black is 0, white is `max_height` |
| `profile` | `file`, [`x`] | CSV with `x, height` or `x, left, right` on each line |
| `mesh` | `file`, `position`, [`yaw`, `scale`, `up`] | OBJ model, placed at `[x, y, z]`. It may have overhangs. `up: y` for models drawn that way |

Files are found relative to the terrain file. The left edge of a heightmap is where
the road enters it, and the top of the picture is on the left of the road. Without
a `length`, the picture keeps its proportions.

The roads made by `iso8608` have the roughness spectrum the standard gives for their
class, and the same `seed` always gives the same road.

Rocks are partly buried and do not move. They stand 35 to 65% as high as they are wide,
and have a `friction` of their own (0.9). Another `seed` gives other rocks. A patch
covers the rocks in it as well, so it can make them wet or icy.

`examples/every_layer.yaml` uses all of them.
