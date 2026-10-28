# Simulated follow results

**Simulated, not measured.** Produced by `python3 -m sim.run_trials --trials 50 --seed 1 --ir-spread 0.03` using the real controller and IR conversion code against modeled hardware (`sim/world.py`). Re-measure on the real robot with a tape measure before quoting any of this.

Settings: STOP_CM = 12.5, IR unit spread = +-3%.

Target: stop within 15.24 cm (6 in) of the person. Gap = robot front bumper to person surface, measured after the person has been still for 4 s.

| scenario | trials | final gap mean +- sd (cm) | min / max (cm) | within 6 in | contact (min gap < 1 cm) | ended in STOP | mean time to settle (s) |
|---|---|---|---|---|---|---|---|
| stand | 50 | 12.0 +- 0.3 | 11.3 / 12.6 | 50/50 | 0/50 | 50/50 | 10.1 |
| walk_stop | 50 | 12.0 +- 0.3 | 11.3 / 12.8 | 50/50 | 0/50 | 50/50 | 12.7 |
| curve | 50 | 11.9 +- 0.3 | 11.3 / 12.6 | 50/50 | 0/50 | 50/50 | 12.8 |
| stop_and_go | 50 | 12.0 +- 0.4 | 11.2 / 12.6 | 50/50 | 0/50 | 50/50 | 13.3 |
| side_start | 50 | 11.9 +- 0.3 | 10.8 / 12.5 | 50/50 | 0/50 | 50/50 | 11.1 |
| all | 250 | 12.0 +- 0.3 | 10.8 / 12.8 | 250/250 | 0/250 | 250/250 | 12.0 |
