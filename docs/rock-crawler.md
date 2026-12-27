# The rock crawler

A tube-framed buggy on 40 inch tires that climbs over boulders at walking pace, and a
trail that needs one.

![The crawler on a slab that leans 25 degrees, with every wheel on a different rock](images/crawler_slab.png)

```bash
./build/susp_sim run rock_crawler rock_trail --maneuver crawl --view
./build/susp_sim sweep crawler_front --mode roll --travel -250:250 --view
```

The arrow keys take over. With the `crawl` maneuver, the up key sets how fast the wheels
turn, and letting go holds the car, even on a slope. With any other maneuver it is a plain
throttle, and the car runs up to 48 km/h.

## The suspension

![Both axles, twisted 12 degrees against the frame](images/crawler_axles.png)

Each end has a solid axle on four links and two coilovers with 14 inches of stroke.

| | Front | Rear |
|---|---|---|
| Lower and upper links | 935 and 823 mm | 990 and 888 mm |
| How far they turn inwards, seen from above | 14° and 21° | 17° and 23° |
| Height between them at the axle | 325 mm | 320 mm |
| Roll centre above the ground | 747 mm | 743 mm |
| Anti-squat, or anti-lift in front | 91% | 83% |
| Spring rate, and after 50 mm of bump | 16 and 44 N/mm | 15 and 44 N/mm |
| Wheel travel, up and down | 147 and 215 mm | 142 and 209 mm |
| Anti-roll bar | none | 13 N/mm |
| Steering | 38° each way | none |

- **The links form a triangle**, seen from above. It holds the axle sideways without a
  Panhard bar, which would push the car to one side as the axle moves.
- **The steering ram rides on the axle**, so bumps do not steer the wheels. The axle
  itself turns by half a degree at most when it twists.
- **The springs are soft and long.** With two opposite wheels up on the boulders of the
  trail, the other two still press on the ground with a third of their usual load, and
  the body leans by less than 3°.
- **All four wheels are locked together.** A wheel in the air cannot take the drive away.

## What it can do

Measured with the `crawl` maneuver at 1 m/s, on bare rock:

| | `rock_crawler` | `off_roader` |
|---|---|---|
| Highest ledge | 0.70 m | 0.35 m |
| Steepest climb | 47° | 27° |
| Steepest side slope | 43° | 23° |
| How far one front wheel can rise before another lifts | 1.20 m | 0.53 m |
| The same as a ramp travel index | 1250 | 550 |

The crawler's climb ends where the grip of its tires does, and a higher ledge catches
its belly. Most ordinary off-road cars have a ramp travel index of 400 to 550, and
those modified for competitions [can exceed 1000](https://en.wikipedia.org/wiki/Ramp_travel_index).

## Why these springs and this bar

| Version | Lean on a 30° side slope | One front wheel can rise | Trail time with a wheel nearly unloaded |
|---|---|---|---|
| As it is | 3.7° | 1.20 m | 0.4% |
| No anti-roll bar | 6.7° | 1.27 m | 1.1% |
| Bar three times as stiff | 2.4° | 1.00 m | 1.4% |
| Springs 25% softer | 4.3° | 1.23 m | 0.4% |
| Springs 50% stiffer | 3.0° | 1.18 m | 0.9% |

None of this changes the steepest side slope by more than a degree.

## The trail

| From | What | What it asks for |
|---|---|---|
| 9 m | Rock garden, blocks up to 0.9 m across | Even grip |
| 26 m | Two boulders of 0.55 m, one on each side | Twist between the axles |
| 36 m | Ledges of 0.40 and 0.50 m | Grip, and room under the belly |
| 47 m | Slab leaning 25°, with blocks on it | A low centre of mass, little lean |
| 64 m | 32° climb over broken rock, then 28° down | Grip with the weight on the rear axle |

It is an ordinary [terrain file](terrain-format.md). Change the `seed` of a `rocks` layer
for other rocks. Not every arrangement can be climbed: one of eight others that were
tried stopped the car on the steep climb, with all four wheels spinning.

## Where the numbers come from

- **Coilovers:** 14 inch ones by [Fox](https://au.ridefox.com/products/factory-race-2-5-x-14-coil-over-remote-shock)
  and [King](https://genright.com/products/king-2-5-coilover-shocks-w-remote-reservoir-each.html)
  are 591 to 597 mm long when closed and 946 to 951 mm when open.
- **Tires:** 40 x 13.50 inch ones measure [1003](https://tiresize.com/tires/BFGoodrich/Mud-Terrain-TA-KM3-40X13.50R17.htm)
  to [1021 mm](https://www.jegs.com/i/maxxis-270-tl00007800-tl00007800-trepador-m8060-tire-40x13-50-17lt)
  across and weigh 41 to 46 kg. Rhyne's formula for radial tires, as given in
  [these slides](https://www.slideshare.net/slideshow/tire-load-capacitypptx/256784430),
  puts their stiffness at 110 N/mm with 8 psi in them.
- **Top speed:** 220 kW is what a [5.3 litre V8](https://theautoinsiderblog.com/lm7-engine-specs/)
  gives, which turns at about 6000 rpm at most. In the highest gear of a
  [common gearbox](https://www.dieselhub.com/trans/th400.html) (1:1), with a
  [4.3:1 low range](https://genright.com/products/atlas-ii-2-speed-4-3-1-transfer-case.html)
  and 5.38:1 axles, as in [this buggy](https://ck5.com/forums/threads/muddysubs-jhf-buggy.342326/),
  tires that turn [526 times in a mile](https://tiresize.com/tires/BFGoodrich/Mud-Terrain-TA-KM3-40X13.50R17.htm)
  make that 48 km/h. In high range it would be faster, but pull four times less.
- **Anti-squat:** 70 to 100% [works well for rock crawling](https://crawlpedia.com/4_link_suspension.htm).
- **Estimated:** the masses (2.1 tonnes in total, 1.4 of them on the springs), the height
  of the centre of mass (755 mm), the dampers, and the tires' grip, 1.2 times that of the
  rock. No measurements of a real crawler were found for these. Weigh your own before you
  build from this.
