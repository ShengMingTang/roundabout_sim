# Roundabout Simulation Project

Simulation of cars running on a multi-lane roundabout.

## Rules

1. There are 3 actions:
   1. `Stop`: stay still in the current tick.
   2. `Straight`: advance counter-clockwise along the current lane; crossing `dst` snaps the car to `dst.arg()`.
   3. `Switch(i32)`: switch radially inward (`+1`, higher lane index / smaller radius) or outward (`-1`, lower lane index / larger radius).
2. A car finishes and exits the simulation when it reaches lane `0` within `DIST_ALLOW` (`1e-2`) of its destination `dst`.
3. **Straight-while-switching policy**: a car that is partway between lanes (`!is_on_lane`) cannot choose `Straight`; drivers must complete an in-progress radial switch before going straight again.

## Collision Checks

1. **Straight collision**: when a car going `Straight` would collide with the car ahead on the same lane, the tick is truncated to the time-to-collision, or the following car is forced to `Stop` if that time is `<= MIN_UPDATE_TICK` (`1e-2`).
2. **Switch collision**: when a switching car targets a point in an adjacent lane that conflicts with a car going `Straight` on that lane, either the switching car (`StraightFirst`, default) or the straight car (`SwitchFirst`) is forced to `Stop` according to `switch_policy`.
3. **Side collision**: when two nearby cars (within `THETA_ALLOW / 2`) on the same lane switch in the same radial direction, the trailing car's tick is truncated or forced to `Stop` to prevent radial overlap.

## Configuration

```json
{
    "n_inter": 2,
    "r_lanes": [1.0],
    "switch_policy": "StraightFirst",
    "driver": "ShortestDist",
    "observe-local-states": false,
    "tick": 0.1,
    "init": {
        "0": {
            "dst": 1,
            "vel": 1.0,
            "lane": 0,
            "theta": 0.0,
            "driver": "AdaptiveFlow"
        }
    }
}
```

- `n_inter`: number of evenly spaced entrances/exits (`0` is at `theta = 0`).
- `r_lanes`: radii of each lane in strictly decreasing order; index `0` is the outermost (exit) lane.
- `switch_policy`: `"StraightFirst"` (default) or `"SwitchFirst"`.
- `driver` (optional, top-level or per-car inside `init`): `"ShortestDist"` (default), `"ShortestTime"`, `"AdaptiveFlow"`, `"ExpressFlow"`, or `"LocalAware"`. See [Driver.md](Driver.md) and [analysis.md](analysis.md) for driver design details and benchmarks.
- `observe-local-states` (optional, default `false`): when `true`, passes each car's deduplicated local neighbor states (`LocalState`) into `Driver::observe::<LocalState>` before `drive()`.
- `tick`: maximum simulation step size.

## Running

Because this crate defines multiple binaries (`roundabout_sim`, `headless`, `experiment`), always specify `--bin <name>`:

### Rendering (GUI)
```bash
cargo run --bin roundabout_sim -- [--override test_json_override/observe_local.json] [--driver LocalAware] <path_to_json>
```

### Headless (CLI + profiling summary)
```bash
cargo run --bin headless -- [--override test_json_override/observe_local.json] [--driver LocalAware] <path_to_json>
# For large cases (e.g. 3000 cars), use --release:
cargo run --release --bin headless -- --override test_json_override/observe_local.json --driver LocalAware test_jsons/rand_3000_8_6..1.json
```

### Generating Scenarios
```bash
cargo run --bin headless -- gen_circular <n_cars>
cargo run --bin headless -- gen_random <n_cars> <n_inter> <r_lanes[0]> <r_lanes[1]> ...
```

### Driver Comparison Experiments
```bash
# Default suite (all 5 drivers across rand_30, rand_300, rand_3000_8_6..1, rand_3000_8_6..1_switch)
cargo run --release --bin experiment

# Compare all drivers with and without test_json_override/observe_local.json
cargo run --release --bin experiment -- --compare-observe --wall-limit 35 --json results.json

# Custom drivers, overlays, time limits, and scenarios
cargo run --release --bin experiment -- \
  --drivers ExpressFlow,LocalAware \
  --override test_json_override/observe_local.json \
  --max-t 3000 --wall-limit 45 \
  test_jsons/rand_3000_8_6..1.json
```

### Tests
```bash
# Fast unit and integration suite
cargo test

# Full stress tests (includes test_jsons/rand_3000_8_6..1.json)
cargo test --release -- --ignored
```
