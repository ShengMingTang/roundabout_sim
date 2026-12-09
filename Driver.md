# Drivers

All vehicle decision policies live under `src/drivers/` (`mod.rs`, `state.rs`, `shortest_dist.rs`, `shortest_time.rs`, `adaptive_flow.rs`, `express_flow.rs`, `local_aware.rs`) and implement a decentralized per-car controller interface. By default, each car only observes its own state (`Car`), the simulation clock (`ts`), and static roundabout geometry (`RoundaboutSimSetting`). When `"observe-local-states": true` is enabled in the configuration (or applied via an overlay), the simulator additionally calls `driver.observe::<LocalState>(local_states)` each tick before `drive()`.

## Architecture & Factory Pattern

### `Driver` Trait

```rust
pub trait Driver {
    fn init(&mut self, _car: &Car, _setting: &RoundaboutSimSetting) {}
    fn observe<State: 'static>(&mut self, local_states: Vec<State>)
    where
        Self: Sized,
    {
        let mut slot = Some(local_states);
        self.observe_any(&mut slot);
    }
    fn observe_any(&mut self, _states: &mut dyn Any) {}
    fn drive(&self, car: &Car, _ts: f32, setting: &RoundaboutSimSetting) -> Action;
    fn update(&mut self, _car: &Car, _ts: f32, _setting: &RoundaboutSimSetting) {}
}
```

- `init`: called once per car during `RoundaboutSim::new` before tick 0.
- `observe<State>`: generic observation hook (default no-op via `observe_any`); invoked as `driver.observe::<LocalState>(local_states)` before `drive()` when `"observe-local-states": true`. `local_states` contains up to 6 deduplicated `LocalState` neighbors: closest front & behind on the car's own lane, plus closest front & behind on each adjacent lane if present.
- `drive`: called every tick before collision resolution to choose the car's desired `Action` (`Straight`, `SWITCH_IN`, `SWITCH_OUT`, or `Stop`).
- `update`: called every tick after collision resolution and `Car::update`, so `car.action` reflects the **granted** action (e.g., `Action::Stop` when a requested move was rejected).
- `RoundaboutSim` stores drivers in a `HashMap<usize, Box<dyn Driver>>` keyed by `car.id`, keeping stateful drivers bound to their own cars across per-tick angular sorts and car completions. `impl Driver for Box<dyn Driver>` enables calling `driver.observe::<LocalState>(...)` directly on boxed trait objects.

### `DriverFactory` & JSON Selection

`DriverFactory::make_boxed_from_json(&JsonValue)` constructs a boxed driver from the `"driver"` string field:

- `"ShortestDist"` (default fallback when omitted or unknown)
- `"ShortestTime"`
- `"AdaptiveFlow"`
- `"ExpressFlow"`
- `"LocalAware"`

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

`AdaptiveFlowDriver` is a congestion-aware outward-flow controller composed of `AdaptiveFlowConfig` (tunable thresholds) and `LaneFlowTracker` (per-car EMA telemetry & backoff state). It was designed specifically to overcome the failure modes that prevent `ShortestDistDriver` and `ShortestTimeDriver` from completing high-density scenarios like `test_jsons/rand_3000_8_6..1.json`.

#### Problems Solved by `AdaptiveFlowDriver`

| Problem in High-Density Roundabouts | Why Prior Drivers Fail | How `AdaptiveFlowDriver` Solves It |
| --- | --- | --- |
| **Inner-lane capacity gridlock** | `ShortestDistDriver` sends ~68% of cars (`theta > 2.0`) to the innermost lane (`r = 1`, circumference `6.28`), below the `Σ v_i · MIN_UPDATE_TICK ≈ 20.87` minimum arc length for 3,000 cars, freezing >2,100 cars permanently. | Never switches inward. On inner lanes (`lane >= 2`), `LaneFlowTracker` detects congestion (EMA stop ratio `>= 0.45` or effective speed `<= 0.35 * car.vel` after `1.0s`) and evacuates cars outward to wider lanes (`r = 5`, circumference `31.42 > 20.87`). |
| **`StraightFirst` exit-lane starvation** | Cars entering lane 0 before reaching `dst` (`ShortestTimeDriver`, or `ShortestDistDriver` exiting at `THETA_ALLOW`) travel `Straight` on lane 0 and block lane-1 cars from switching out under `StraightFirst`. | Treats lane 0 as **exit-only**: cars on `lane > 0` only exit into lane 0 when aligned within `0.95 * DIST_ALLOW / r_lanes[0]` of `dst` (after `Car::update` snaps them to `dst.arg()`). They finish on arrival at lane 0 without ever going `Straight` there, leaving lane 0 completely clear after initial drainage. |
| **Queue stalling from rejected switches** | Continuously retrying `SWITCH_OUT` against a flowing outer lane forces the switching car to `Stop` every tick, blocking trailing cars on its own lane. | Congestion-evacuation probes apply **exponential backoff** (`0.5s` doubling up to `4.0s`) whenever a probe is rejected (`Action::Stop`), immediately resuming `Straight` flow until the next probe window. |
| **Exit overshooting & mid-switch aborts** | Dwell timers (`ShortestTimeDriver`'s `MIN_STAY = 5.0`) can push cars past their exit, while float drift during radial motion can flip stateless boundary checks mid-switch. | Enforces `continue_in_progress_switch` first on every tick, and gives exit-aligned `SWITCH_OUT` strict priority over congestion evacuation and dwell timers so cars never miss an exit or violate the straight-while-switching policy. |

#### Trajectory Impact (`rand_3000_8_6..1.json`)

- **Inner-lane evacuation**: lanes `2..5` drain outward into wider lane 1 within the first ~`100s` (versus `2,146` cars permanently trapped on lane 5 under `ShortestDistDriver`).
- **Clear exit lane**: once initial lane-0 cars exit (~`t = 200s`), lane 0 remains at `0` active cars while lane 1 drains steadily at `~4.7–4.9 cars/s`, finishing all `3000/3000` cars at `t = 636.99` (and `t = 687.08` under `SwitchFirst`).

### 4. `ExpressFlowDriver` (`"ExpressFlow"`)

`ExpressFlowDriver` (`src/drivers/express_flow.rs`) builds on the lessons from `AdaptiveFlowDriver` to cut `test_jsons/rand_3000_8_6..1.json` completion time by **2.58x** (`636.99s -> 247.19s`) and `rand_3000_8_6..1_switch.json` by **3.32x** (`687.08s -> 207.13s`, matching the `207.14s` lane-0 physical lower bound).

#### Additional Bottlenecks Solved Over `AdaptiveFlowDriver`

| Bottleneck in `AdaptiveFlowDriver` | How `ExpressFlowDriver` Solves It |
| --- | --- |
| **Serial 1-by-1 exit blocking on lane 1** (`2,425` cars crammed on lane 1, each taking `0.8–5.0s` to cross `r=5->6`) | **Velocity-gated outer wave**: fast cars (`vel >= 0.50`, `ts < 65s`) flood onto lane 0 during the dense-platoon window, where exiting at `dst` takes `0.0s` instead of blocking lane 1. Under `SwitchFirst`, all cars flood directly to lane 0. |
| **Slow initial lane-0 clearance (~`188s`)** caused by slow, far-destination cars starting on lane 0 | **Startup lane-0 eviction**: during `ts < 15s`, slow cars (`vel < 0.50`) on lane 0 with remaining lane-0 travel time `> 20s` step inward (`SWITCH_IN`), clearing Wave 1 twice as fast. |
| **Long slow-car laps on outer lanes (`157s` on `r=5`)** | **Innermost-2 shortcut lanes**: slow cars (`vel < 0.50`, `rem > 1.5`) cruise in the innermost two lanes (`r = 1, 2`), where low `vel * MIN_UPDATE_TICK` keeps occupancy well below capacity and full laps take `31–45s`. |
| **Inner-lane evacuation collapsing radial exit pipelining** | Defers inner-lane evacuation to severe deadlock only (`stop_ema >= 0.98` after `25s`), allowing slow cars to stay distributed across inner lanes and exit radially at `dst.arg()` in parallel. |

#### Optimization Progression (`rand_3000_8_6..1.json`)

`636.99s` (`AdaptiveFlow`) → `547.73s` (v1 flood+drain) → `509.32s` (tuned flood window) → `458.44s` (radial exit pipelining) → `446.32s` (startup lane-0 eviction) → `351.64s` (slow inner shortcuts) → `296.32s` (innermost-2 split + time-based eviction) → `263.20s` (balanced inner split) → **`247.19s`** (final wave/eviction tuning).

### 5. `LocalAwareDriver` (`"LocalAware"`)

`LocalAwareDriver` (`src/drivers/local_aware.rs`) implements `observe_any` to consume `Vec<LocalState>` when `"observe-local-states": true` (via `test_json_override/observe_local.json`), while falling back gracefully to `ExpressFlow`-equivalent blind behavior when observations are disabled.

- **Open-gap switch prediction (`is_target_lane_open`)**: inspects neighbors on the target lane and avoids probing `SWITCH_IN`/`SWITCH_OUT` when a `Straight` neighbor behind within `[0, PI]` would trigger a `StraightFirst` collision — cutting switch rejections by **58pp** on `rand_300` (`94.6% → 36.6%`) and **25pp** on `rand_3000` (`77.8% → 52.5%`).
- **Live density inference (`observed_lane_gap` & `is_lane_empty`)**: estimates angular spacing between observed `(Front, Behind)` neighbors to distinguish sparse lanes (`rand_30`, `rand_300`) from dense platoons (`rand_3000`). In sparse traffic it suppresses blind outer flooding and takes open geometric inner shortcuts (`rand_300`: `336.43s → 136.72s`, **2.46x faster**); in dense traffic it consolidates Wave 1 (`1,634` cars on lane 0) and reduces `rand_3000` `p95` finish time (`216.29s → 200.50s`).

See [analysis.md](analysis.md) for the complete 40-run deterministic experiment matrix (all 5 drivers, with and without `observe-local-states`).

## Benchmark Comparison

Measured in `--release` with `experiment --wall-limit 35` (`max_t = 3000.0`):

| Scenario | Driver | Status | Finished | SimT | AvgDt | Stop% | Thru/s | Peak Lane Occupancy |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `rand_30_4_5..1` | `ShortestDist` | PASS | 30/30 | 62.55 | 0.0509 | 36.1% | 0.48 | `[5, 7, 15, 16, 9]` |
| `rand_30_4_5..1` | `ShortestTime` | LIMIT | 25/30 | 3000.02 | 0.0605 | 27.4% | 0.01 | `[5, 11, 16, 15, 11]` |
| `rand_30_4_5..1` | `AdaptiveFlow` | PASS | 30/30 | 67.14 | 0.0270 | 52.6% | 0.45 | `[5, 20, 15, 3, 3]` |
| `rand_30_4_5..1` | `ExpressFlow` | PASS | 30/30 | 76.02 | 0.0203 | 45.6% | 0.39 | `[10, 16, 13, 4, 4]` |
| `rand_300_8_5..1` | `ShortestDist` | PASS | 300/300 | 99.86 | 0.0130 | 66.4% | 3.00 | `[56, 87, 64, 133, 131]` |
| `rand_300_8_5..1` | `ShortestTime` | LIMIT | 288/300 | 3000.09 | 0.0184 | 62.5% | 0.10 | `[56, 79, 113, 167, 86]` |
| `rand_300_8_5..1` | `AdaptiveFlow` | PASS | 300/300 | 218.26 | 0.0120 | 80.2% | 1.37 | `[56, 207, 62, 73, 61]` |
| `rand_300_8_5..1` | `ExpressFlow` | PASS | 300/300 | 336.43 | 0.0152 | 83.2% | 0.89 | `[79, 200, 69, 74, 61]` |
| `rand_3000_8_6..1` | `ShortestDist` | LIMIT | 830/3000 | 1099.05 | 0.0109 | 98.4% | 0.76 | `[478, 532, 516, 562, 773, 2146]` |
| `rand_3000_8_6..1` | `ShortestTime` | LIMIT | 685/3000 | 232.76 | 0.0101 | 83.1% | 2.94 | `[478, 1488, 569, 996, 1128, 534]` |
| `rand_3000_8_6..1` | `AdaptiveFlow` | PASS | 3000/3000 | 636.99 | 0.0104 | 90.3% | 4.71 | `[478, 2440, 902, 639, 541, 534]` |
| `rand_3000_8_6..1` | **`ExpressFlow`** | **PASS** | **3000/3000** | **247.19** | **0.0109** | **69.2%** | **12.14** | **`[1332, 1071, 514, 534, 507, 534]`** |
| `rand_3000_8_6..1_switch` | `ShortestDist` | LIMIT | 775/3000 | 346.36* | 0.0107 | 97.0% | 2.24 | `[478, 493, 517, 577, 539, 2201]` |
| `rand_3000_8_6..1_switch` | `ShortestTime` | LIMIT | 639/3000 | 244.52 | 0.0100 | 73.1% | 2.61 | `[681, 1005, 799, 863, 1084, 644]` |
| `rand_3000_8_6..1_switch` | `AdaptiveFlow` | PASS | 3000/3000 | 687.08 | 0.0106 | 89.4% | 4.37 | `[478, 2411, 527, 522, 508, 534]` |
| `rand_3000_8_6..1_switch` | **`ExpressFlow`** | **PASS** | **3000/3000** | **207.13** | **0.0105** | **63.5%** | **14.48** | **`[2915, 546, 542, 564, 506, 534]`** |

\* `rand_3000_8_6..1_switch | ShortestDist` measured with `--wall-limit 15` after fixing mid-switch continuation; it no longer aborts and instead hits inner-lane congestion (`2201` cars on lane 5).

## Adding a New Driver

1. Create `src/drivers/<name>.rs` with a standalone `struct <Name>Driver` implementing `Driver`.
2. Call `if car.finished() { return Action::Stop; }` and `if let Some(a) = continue_in_progress_switch(car, setting) { return a; }` at the top of `drive()`.
3. Wire `mod <name>;`, add `fn make_<name>_driver_boxed() -> Box<dyn Driver>` on `DriverFactory`, and register the JSON key in `DriverFactory::make_boxed_from_json` in `src/drivers/mod.rs`.
4. Add unit/integration tests in `tests/` and benchmark via `cargo run --release --bin experiment -- --drivers <Name>,ExpressFlow`.
