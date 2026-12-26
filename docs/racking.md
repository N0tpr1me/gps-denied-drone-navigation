# Along warehouse racking

Counting stock along racks is the main indoor job for a camera drone, and it is the one place where
the forward rangefinder does not see a wall. It sees a box, a gap, a box pushed back by a hand's
width, an empty slot, and through an empty bay the next aisle. v24 steers by that sensor. It was
flown against glass while holding still (`docs/wall-range.md`), never against gaps while moving.
This page does that, in the mock and in Gazebo.

## The rack

One pattern of three bays, 8.25 m, in `envs/structure_hold/config.py` (`RACK_FACE`):

| What the beam meets | How far behind the rack's front |
| --- | --- |
| Uprights, every 2.75 m, 10 cm wide | 0 |
| Boxes, 80 cm wide | 0 to 30 cm: no two pallets are pushed in equally far |
| Gaps between pallets (3 to 10 cm) and an empty slot (88 cm) | 1.3 m, the back of the rack's other half |
| An empty bay (1.2 m of it) | 3.5 m, into the next aisle |

- **Gazebo:** the world `racking.sdf` is drawn from the pattern (`sim2real/gazebo/racking.py`), solid
  boxes and all, and the bridge's rangefinder reads the same pattern; a test follows the beam along
  the whole rack and holds the two together (`sim2real/gazebo/tests/test_racking.py`).
- **Mock:** `range.rack_prob` puts an episode in front of the rack, each somewhere else along it.

The wall of the hold, the distance it is scored on and a touch are all the rack's **front**, the
plane of the uprights. A drone that followed the beam into an empty slot would therefore count as
having hit the rack, as it would have.

**Not modelled:** shelf beams, pallets that hang out over the aisle, anything that changes with
height (the pattern is the same from the floor up), a rangefinder's cone (the beam is a line), and
what shiny wrap does to it. The camera tracking is the standard one; real aisles look alike, and
that may fool it more than anything here.

## What is flown

Gazebo, v24 with its forward rangefinder against tuned PX4, eight seeds each: 48 flights, 1 m off
the rack, a 2 m/s draught along the aisle with two gusts of 1 to 2 m/s.

| Scenario | What it is |
| --- | --- |
| `rack_pass` | The 5 m pass over boxes, gaps, an empty slot and uprights, ending with the beam through the empty bay |
| `rack_pass_from_gap` | The same pass, engaged while the beam looks into an empty slot: the first distance the module learns is 1.3 m too long |
| `rack_hold_edge` | A 60 s hold with the beam on the edge between an empty slot and a box: a few centimetres sideways change the reading by 1.2 m |

```
python -m eval.baselines.run_baseline --runner hold --label rack_v24 --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios rack_pass rack_pass_from_gap \
    rack_hold_edge -- --profile vio_at_engage --rangefinder
python -m eval.baselines.run_baseline --label rack_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios rack_pass rack_pass_from_gap \
    -- --profile vio_at_engage
python -m eval.baselines.run_baseline --label rack_edge_tuned --seeds 1 2 3 4 5 6 7 8 \
    --params eval/baselines/px4_tuned_v2.params --scenarios rack_hold_edge -- --profile vio_at_hover
```

The mock's config is `eval/configs/racking.yaml`: the pass and the hold, off the rack and off a flat
wall, v24, v22 (no rangefinder) and the PD.

## Pass mark, written before the first flight

1. v24 touches the rack in none of its 24 flights (the drone's centre within 0.40 m of the front).
2. It never comes closer to the front than 0.6 m: a gap must not pull it in.
3. On both passes it strays less from its distance to the rack than tuned PX4 (`wall_p95_m`, mean of
   eight seeds) and finishes every pass (at least 4.5 of the 5 m); on the hold its p95 on the true
   position is lower than tuned PX4's.
4. In the mock v24's p95 off the rack is at most 0.05 m worse than off the flat wall, for the pass
   and for the hold, and it hits the rack in no episode.

## Results

Flown 2026-12-25 in the cloud, v24 twice: with the module as released, and with what those flights
led to (`docs/wall-range.md` "A whole job, and racking"). Eight seeds per row, the true position.

| Flight | Controller | Within 0.40 m | Closest | Distance to the rack, error p95 (mean) | Hold or pass p95 (mean) |
| --- | --- | --- | --- | --- | --- |
| `rack_pass` | v24, module as released | **2 of 8** | 0.23 m | 1.27 m | 1.04 m |
| | **v24, fixed module** | 0 of 8 | 0.76 m | **0.45 m** | 0.25 m |
| | tuned PX4 | 0 of 8 | 0.94 m | 0.54 m | 0.24 m |
| `rack_pass_from_gap` | v24, module as released | 0 of 8 | 0.56 m | 1.61 m | 1.36 m |
| | **v24, fixed module** | 0 of 8 | 0.89 m | **0.46 m** | **0.19 m** |
| | tuned PX4 | 0 of 8 | 0.96 m | 0.57 m | 0.28 m |
| `rack_hold_edge` | **v24, fixed module** | 0 of 8 | 0.59 m | | **0.21 m** |
| | tuned PX4 | 0 of 8 | 0.52 m | | 0.33 m |

**As released, v24 was worse than stock PX4 along a rack, and unsafe.** The rangefinder's memory
of what it is looking at holds one other surface. A rack shows a new one every half metre, each
change left a small error behind, and the errors added up: v24 strayed 1 to 2 m, twice to within
0.27 m of the boxes. No earlier test had shown it, because every wall so far was one surface, or a
wall and one pane of glass.

**Fixed, it passes the rack as it passes a wall.** After three new surfaces within ten seconds the
policy stops using the rangefinder until the next engage, says so to the pilot ("uneven surface,
distance no longer held on the rangefinder") and flies on the position estimate, which is what v22 always
does. The wall guard and its 0.70 m floor go on. The price is what the rangefinder was good for:
its distance error is 0.45 m, where it is 0.07 to 0.08 m on the same pass along a flat wall
(`docs/surface-passes.md`).

Against the marks: 1 is met. 2 is met on the passes and missed by a centimetre on one hold
(0.594 m on seed 1, whose position estimate jumped; tuned PX4 came to 0.52 m on seed 3). 3 is met.
4 is met:

**The mock** (`eval/configs/racking.yaml`, 768 held-out episodes per cell, each somewhere else along the rack,
run 2026-12-26), p95 on the true position:

| | v24 | v22, no rangefinder | PD |
| --- | --- | --- | --- |
| 5 m pass, flat wall | **0.147 m** | 0.173 m | 0.338 m, 4.6 % crashed |
| 5 m pass, rack | 0.189 m | **0.173 m** | 0.338 m, 4.6 % crashed |
| Hold, flat wall | **0.127 m** | 0.162 m | 0.289 m, 4.7 % crashed |
| Hold, rack | **0.151 m** | 0.162 m | 0.289 m, 4.7 % crashed |

The rack costs v24 0.04 m on the pass and 0.02 m on the hold, against the 0.05 m allowed, and it hit
nothing in 1,536 episodes. On the pass it is then a little looser than v22, which never had a rangefinder to
lose: v24 leans on the reading until the rule switches it off.

An uneven face stays outside the envelope (`docs/safety-manual.md` section 2): these are eight
seeds of one drawn rack with a perfect thin beam. A real sensor's beam is wider and sees the edge
of a box and what is behind it at once.
