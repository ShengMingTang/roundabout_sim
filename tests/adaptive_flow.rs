// SPDX-License-Identifier: GPL-3.0-or-later
use json::object;
use roundabout_sim::{DriverFactory, RoundaboutSim, RoundaboutSimSetting, sim_run_with_driver};
use std::f32::consts::PI;

fn run_quiet_with_driver(filename: &str, max_t: f32, driver: &str) -> RoundaboutSim {
    let mut sim =
        RoundaboutSim::from_json_with_driver(filename, Some(driver)).expect("failed to load json");
    sim.set_verbose(false);
    let mut finished = false;
    while (sim.t < max_t || max_t < 0.0) && !finished {
        finished |= sim.update();
    }
    assert!(finished, "{filename} did not finish within max_t={max_t}");
    assert_eq!(
        sim.finished_cars.len(),
        sim.profile.total_cars,
        "{filename} aborted early without finishing all cars"
    );
    sim
}

#[test]
fn driver_factory_supports_adaptive_flow_and_existing_drivers() {
    let cases = ["AdaptiveFlow", "ShortestDist", "ShortestTime", "Unknown"];
    for name in cases {
        let short_val = json::JsonValue::from(name);
        let _d1 = DriverFactory::make_boxed_from_json(&short_val);
        let parsed = json::parse(&format!("\"{name}\"")).unwrap();
        let _d2 = DriverFactory::make_boxed_from_json(&parsed);
    }
}

#[test]
fn adaptive_flow_handles_basic_and_collision_scenarios() {
    let scenarios = [
        ("test_jsons/single.json", 20.0, 1),
        ("test_jsons/single_finish.json", 10.0, 1),
        ("test_jsons/single_switch_in.json", 20.0, 1),
        ("test_jsons/single_no_switch.json", 20.0, 1),
        ("test_jsons/circular_4.json", 20.0, 4),
        ("test_jsons/circular_36.json", 20.0, 36),
        ("test_jsons/fast_slow_2.json", 20.0, 2),
        ("test_jsons/first_straight.json", 20.0, 2),
        ("test_jsons/first_straight_3.json", 20.0, 3),
        ("test_jsons/first_switch.json", 20.0, 2),
        ("test_jsons/first_switch_3.json", 20.0, 3),
        ("test_jsons/side_fast_slow.json", 40.0, 2),
        ("test_jsons/side_face_to_face.json", 80.0, 2),
        ("test_jsons/side_fast_slow_inward.json", 80.0, 2),
    ];
    for (path, max_t, expected_cars) in scenarios {
        let sim = run_quiet_with_driver(path, max_t, "AdaptiveFlow");
        assert_eq!(sim.finished_cars.len(), expected_cars, "case {path}");
    }
}

#[test]
fn per_car_driver_assignment_stays_consistent_across_sorts() {
    let mut init = json::JsonValue::new_object();
    for id in 0..12usize {
        let driver = if id % 2 == 0 {
            "AdaptiveFlow"
        } else {
            "ShortestDist"
        };
        init[id.to_string()] = object! {
            vel: 0.3 + (id as f32) * 0.07,
            lane: id % 4,
            dst: (id + 3) % 6,
            theta: (id as f32) * 2.0 * PI / 12.0,
            driver: driver,
        };
    }
    let jobj = object! {
        n_inter: 6,
        tick: 0.1,
        r_lanes: [5.0, 4.0, 3.0, 2.0],
        switch_policy: "StraightFirst",
        init: init,
    };
    let setting = RoundaboutSimSetting::new(&jobj).unwrap();
    let mut sim = RoundaboutSim::new(setting, &jobj).unwrap();
    sim.set_verbose(false);
    let mut finished = false;
    while sim.t < 500.0 && !finished {
        finished |= sim.update();
    }
    assert!(finished);
    assert_eq!(sim.finished_cars.len(), 12);
}

#[test]
fn adaptive_flow_evacuates_congested_inner_lanes() {
    let mut init = json::JsonValue::new_object();
    let n_cars = 40usize;
    for id in 0..n_cars {
        init[id.to_string()] = object! {
            vel: if id % 5 == 0 { 0.2 } else { 1.1 },
            lane: 4,
            dst: (id + 2) % 4,
            theta: (id as f32) * 2.0 * PI / (n_cars as f32),
        };
    }
    let jobj = object! {
        n_inter: 4,
        tick: 0.1,
        r_lanes: [5.0, 4.0, 3.0, 2.0, 1.0],
        driver: "AdaptiveFlow",
        init: init,
    };
    let setting = RoundaboutSimSetting::new(&jobj).unwrap();
    let mut sim = RoundaboutSim::new(setting, &jobj).unwrap();
    sim.set_verbose(false);
    let mut finished = false;
    while sim.t < 500.0 && !finished {
        finished |= sim.update();
    }
    assert!(finished);
    assert_eq!(sim.finished_cars.len(), n_cars);
    assert!(
        sim.profile.lane_max_occupancy[3] > 0,
        "expected congested lane 4 cars to evacuate outward into wider lanes"
    );
    assert_eq!(
        sim.profile.lane_max_occupancy[0], 0,
        "lane 0 should stay exit-only when no cars start on lane 0"
    );
}

#[test]
fn profile_metrics_and_snapshots_invariants() {
    let sim = run_quiet_with_driver("test_jsons/rand_30_4_5..1.json", 500.0, "AdaptiveFlow");
    let p = &sim.profile;
    assert_eq!(p.total_cars, 30);
    assert_eq!(p.finish_times.len(), 30);
    assert!(p.ticks > 0);
    assert!(p.min_tick <= p.avg_tick() + 1e-5);
    assert!(p.avg_tick() <= p.max_tick + 1e-5);
    assert_eq!(p.requested_actions.total(), p.granted_actions.total());
    assert!((0.0..=1.0).contains(&p.stop_rate()));
    assert!((0.0..=1.0).contains(&p.straight_reject_rate()));
    assert!((0.0..=1.0).contains(&p.switch_reject_rate()));
    assert!(p.throughput() > 0.0);

    let (min, mean, p50, p95, max) = p.finish_time_stats().unwrap();
    assert!(min <= mean && mean <= max);
    assert!(min <= p50 && p50 <= p95 && p95 <= max);

    let last = p.snapshots.last().unwrap();
    assert_eq!(last.active_cars, 0);
    assert_eq!(last.finished_cars, 30);

    let j = p.to_json();
    assert_eq!(j["finished_cars"].as_usize(), Some(30));
    assert!(p.format_summary().contains("finished=30/30"));
}

#[test]
fn adaptive_flow_passes_rand_300() {
    let sim = run_quiet_with_driver("test_jsons/rand_300_8_5..1.json", 1000.0, "AdaptiveFlow");
    assert_eq!(sim.finished_cars.len(), 300);
}

#[test]
#[ignore]
fn adaptive_flow_passes_rand_3000_hard_cases() {
    let straight =
        sim_run_with_driver("test_jsons/rand_3000_8_6..1.json", 3000.0, "AdaptiveFlow").unwrap();
    assert_eq!(straight.finished_cars.len(), 3000);
    assert!(straight.t < 1000.0);

    let switch = run_quiet_with_driver(
        "test_jsons/rand_3000_8_6..1_switch.json",
        3000.0,
        "AdaptiveFlow",
    );
    assert_eq!(switch.finished_cars.len(), 3000);
    assert!(switch.t < 1000.0);
}

#[test]
fn drivers_do_not_abort_on_mid_switch_boundary_drift() {
    let dst_theta = 2.0 * PI * 7.0 / 8.0;
    let theta_allow = 1e-2 * PI;
    for driver in ["ShortestDist", "AdaptiveFlow"] {
        let jobj = object! {
            n_inter: 8,
            tick: 0.1,
            r_lanes: [6.0, 5.0, 4.0, 3.0, 2.0, 1.0],
            switch_policy: "SwitchFirst",
            driver: driver,
            init: {
                "207": {
                    vel: 0.34743017,
                    lane: 1,
                    dst: 7,
                    theta: dst_theta - theta_allow + 1e-7,
                },
                "208": {
                    vel: 0.5,
                    lane: 1,
                    dst: 7,
                    theta: dst_theta - 2.0 - 1e-7,
                },
            },
        };
        let setting = RoundaboutSimSetting::new(&jobj).unwrap();
        let mut sim = RoundaboutSim::new(setting, &jobj).unwrap();
        sim.set_verbose(false);
        let mut finished = false;
        while sim.t < 200.0 && !finished {
            finished |= sim.update();
        }
        assert!(finished, "driver {driver} did not finish");
        assert_eq!(
            sim.finished_cars.len(),
            2,
            "driver {driver} aborted early due to straight-while-switching"
        );
    }
}

#[test]
fn shortest_time_does_not_abort_mid_switch() {
    let jobj = object! {
        n_inter: 8,
        tick: 0.1,
        r_lanes: [6.0, 5.0, 4.0],
        switch_policy: "SwitchFirst",
        driver: "ShortestTime",
        init: {
            "0": {
                vel: 0.35,
                lane: 1,
                dst: 7,
                theta: 2.0 * PI * 7.0 / 8.0 - 0.0314159,
            },
        },
    };
    let setting = RoundaboutSimSetting::new(&jobj).unwrap();
    let mut sim = RoundaboutSim::new(setting, &jobj).unwrap();
    sim.set_verbose(false);
    for _ in 0..500 {
        if sim.update() {
            assert_eq!(
                sim.finished_cars.len(),
                1,
                "ShortestTime aborted early due to straight-while-switching"
            );
            return;
        }
    }
}
