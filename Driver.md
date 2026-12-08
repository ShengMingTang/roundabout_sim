# Drivers

All vehicle decision policies live in `src/drivers.rs` and implement a decentralized per-car controller interface. Each car only observes its own state (`Car`), the simulation clock (`ts`), and static roundabout geometry (`RoundaboutSimSetting`); congestion is inferred locally from whether prior actions succeeded or were forced to `Action::Stop`.

## Architecture & Factory Pattern

### `Driver` Trait

```rust
pub trait Driver {
    fn init(&mut self, _car: &Car, _setting: &RoundaboutSimSetting) {}
    fn drive(&self, car: &Car, _ts: f32, setting: &RoundaboutSimSetting) -> Action;
    fn update(&mut self, _car: &Car, _ts: f32, _setting: &RoundaboutSimSetting) {}
}
```

- `init`: called once per car during `RoundaboutSim::new` before tick 0.
- `drive`: called every tick before collision resolution to choose the car's desired `Action` (`Straight`, `SWITCH_IN`, `SWITCH_OUT`, or `Stop`).
- `update`: called every tick after collision resolution and `Car::update`, so `car.action` reflects the **granted** action (e.g., `Action::Stop` when a requested move was rejected).
- `RoundaboutSim` stores drivers in a `HashMap<usize, Box<dyn Driver>>` keyed by `car.id`, keeping stateful drivers bound to their own cars across per-tick angular sorts and car completions.

### `DriverFactory` & JSON Selection

`DriverFactory::make_boxed_from_json(&JsonValue)` constructs a boxed driver from the `"driver"` string field:

- `"ShortestDist"` (default fallback when omitted or unknown)
- `"ShortestTime"`
- `"AdaptiveFlow"`

`"driver"` can be set globally at the JSON root or overridden per car inside `"init"["<id>"]["driver"]`. Programmatically, `RoundaboutSim::from_json_with_driver` and `sim_run_with_driver` allow overriding the top-level driver without editing a scenario file.

## Driver Safety Invariants

1. **Mid-switch continuation**: the simulator forbids `Action::Straight` whenever `!is_on_lane(&car.pos, setting.r_lanes[car.lane])`. All built-in drivers invoke the shared `continue_in_progress_switch(car, setting)` helper before any lane-change heuristic so floating-point drift in `pos.arg()` across `Complex::from_polar` can never flip a boundary check mid-switch.
2. **Completion**: return `Action::Stop` once `car.finished()` is true.
3. **Liveness**: avoid returning `Action::Stop` for unfinished cars; `RoundaboutSim::update` asserts that at least one car makes progress every tick until all cars finish.

## Built-In Drivers

### 1. `ShortestDistDriver` (`"ShortestDist"`, Default)

- **Strategy**: stateless geometric greedy policy.
  - Exits outward (`SWITCH_OUT`) when `car.lane > 0` and `|(car.dst / car.pos).arg()| <= THETA_ALLOW`.
  - Otherwise compares total remaining distance for staying in lane vs. switching inward one lane:
    - `straight_dist = r_curr * theta + (r0 - r_curr)`
    - `switch_in_dist = 2 * (r_curr - r_inner) + r_inner * theta + (r0 - r_curr)`
  - Switches inward whenever `switch_in_dist < straight_dist`, which simplifies to `unwrapped_theta > 2.0` radians.
- **Strengths**: minimizes path length on sparse roundabouts (`rand_30`, `rand_300`, single-car tests).
- **Failure mode at high density**: roughly `68%` of randomly placed cars have `theta > 2.0` and rush onto the innermost lane. On `rand_3000_8_6..1.json` (`r_lanes = [6, 5, 4, 3, 2, 1]`), ~2,150–2,200 cars pile onto lane 5 (`r = 1`, circumference `2π ≈ 6.28`), exceeding straight-collision spacing capacity (`Σ v_i * MIN_UPDATE_TICK ≈ 20.87`) and causing permanent gridlock.

### 2. `ShortestTimeDriver` (`"ShortestTime"`)

- **Strategy**: stateful per-lane effective-velocity estimator.
  - Tracks `lane_vel[i]`, `lane_last_pos[i]`, and `lane_last_ts[i]` for each lane.
  - Enforces a dwell period (`SHORTEST_TIME_DRIVER_MIN_STAY = 5.0`) before switching lanes, and periodically doubles stale velocity estimates (`SHORTEST_TIME_DRIVER_REFRESH = 20.0`, capped at `car.vel`).
  - Chooses the lane minimizing `r_i * unwrapped_theta / lane_vel[i] + |r_i - r_curr| / car.vel + (r_0 - r_i) / car.vel`.
- **Limitations**:
  - Staying straight during `MIN_STAY` can cause cars to pass their exit without switching out.
  - When a lane stalls (`lane_vel == 0.0`), the refresh doubling (`0.0 * 2.0`) never recovers and divisions by `lane_vel` yield `inf`.
  - Under `StraightFirst`, frequent cross-lane switching experiences high rejection rates.

### 3. `AdaptiveFlowDriver` (`"AdaptiveFlow"`)

- **Strategy**: congestion-aware outward-flow controller designed for high-density multi-lane roundabouts. Composed of `AdaptiveFlowConfig` (tunable thresholds) and `LaneFlowTracker` (per-car EMA telemetry & backoff state).
- **Key mechanisms**:
  1. **No inward rush**: never switches inward into smaller-radius, lower-capacity lanes.
  2. **Exit-only outer lane (lane 0)**: a car on `lane > 0` switches out to exit only when `|(car.dst / car.pos).arg()| <= 0.95 * DIST_ALLOW / r_lanes[0]` (triggered automatically after `Car::update` snaps crossing cars to `dst.arg()`). When it reaches lane 0, `car.finished()` is immediately true, so once initial lane-0 cars clear, lane 0 stays free of `Straight` traffic and never triggers `StraightFirst` switch collisions.
  3. **Congestion-triggered outward evacuation**: on inner lanes (`lane >= 2`), after `min_stay_before_evac = 1.0`, `LaneFlowTracker` checks EMA stop ratio (`>= 0.45`) and effective velocity ratio (`<= 0.35 * car.vel`). Congested cars probe `SWITCH_OUT` toward wider intermediate lanes (`lane - 1 >= 1`), never cluttering lane 0.
  4. **Exponential probe backoff**: if an evacuation probe is rejected (`Action::Stop` due to outer-lane traffic), the car backs off (`0.5s` doubling up to `4.0s`) and resumes `Action::Straight` so it does not block its current lane.

## Benchmark Comparison

Measured in `--release` with `experiment --wall-limit 35` (`max_t = 3000.0`):

| Scenario | Driver | Status | Finished | SimT | AvgDt | Stop% | Thru/s | Peak Lane Occupancy |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `rand_30_4_5..1` | `ShortestDist` | PASS | 30/30 | 62.55 | 0.0509 | 36.1% | 0.48 | `[5, 7, 15, 16, 9]` |
| `rand_30_4_5..1` | `ShortestTime` | LIMIT | 25/30 | 3000.02 | 0.0605 | 27.4% | 0.01 | `[5, 11, 16, 15, 11]` |
| `rand_30_4_5..1` | `AdaptiveFlow` | PASS | 30/30 | 67.14 | 0.0270 | 52.6% | 0.45 | `[5, 20, 15, 3, 3]` |
| `rand_300_8_5..1` | `ShortestDist` | PASS | 300/300 | 99.86 | 0.0130 | 66.4% | 3.00 | `[56, 87, 64, 133, 131]` |
| `rand_300_8_5..1` | `ShortestTime` | LIMIT | 288/300 | 3000.09 | 0.0184 | 62.5% | 0.10 | `[56, 79, 113, 167, 86]` |
| `rand_300_8_5..1` | `AdaptiveFlow` | PASS | 300/300 | 218.26 | 0.0120 | 80.2% | 1.37 | `[56, 207, 62, 73, 61]` |
| `rand_3000_8_6..1` | `ShortestDist` | LIMIT | 830/3000 | 1099.05 | 0.0109 | 98.4% | 0.76 | `[478, 532, 516, 562, 773, 2146]` |
| `rand_3000_8_6..1` | `ShortestTime` | LIMIT | 685/3000 | 232.76 | 0.0101 | 83.1% | 2.94 | `[478, 1488, 569, 996, 1128, 534]` |
| `rand_3000_8_6..1` | **`AdaptiveFlow`** | **PASS** | **3000/3000** | **636.99** | **0.0104** | **90.3%** | **4.71** | **`[478, 2440, 902, 639, 541, 534]`** |
| `rand_3000_8_6..1_switch` | `ShortestDist` | LIMIT | 775/3000 | 346.36* | 0.0107 | 97.0% | 2.24 | `[478, 493, 517, 577, 539, 2201]` |
| `rand_3000_8_6..1_switch` | `ShortestTime` | LIMIT | 639/3000 | 244.52 | 0.0100 | 73.1% | 2.61 | `[681, 1005, 799, 863, 1084, 644]` |
| `rand_3000_8_6..1_switch` | **`AdaptiveFlow`** | **PASS** | **3000/3000** | **687.08** | **0.0106** | **89.4%** | **4.37** | **`[478, 2411, 527, 522, 508, 534]`** |

\* `rand_3000_8_6..1_switch | ShortestDist` measured with `--wall-limit 15` after fixing mid-switch continuation; it no longer aborts and instead hits inner-lane congestion (`2201` cars on lane 5).

## Adding a New Driver

1. Define a standalone `struct <Name>Driver` and implement `Driver` in `src/drivers.rs`.
2. Call `if car.finished() { return Action::Stop; }` and `if let Some(a) = continue_in_progress_switch(car, setting) { return a; }` at the top of `drive()`.
3. Add `fn make_<name>_driver_boxed() -> Box<dyn Driver>` on `DriverFactory` and register the JSON key in `DriverFactory::make_boxed_from_json`.
4. Add unit/integration tests in `tests/` and benchmark via `cargo run --release --bin experiment -- --drivers <Name>,AdaptiveFlow`.
