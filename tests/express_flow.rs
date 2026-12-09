// SPDX-License-Identifier: GPL-3.0-or-later
use json::object;
use roundabout_sim::{DriverFactory, RoundaboutSim, RoundaboutSimSetting, sim_run_with_driver};
use std::f32::consts::PI;

fn run_quiet_express(filename: &str, max_t: f32) -> RoundaboutSim {
    let mut sim = RoundaboutSim::from_json_with_driver(filename, Some("ExpressFlow"))
        .expect("failed to load json");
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
fn driver_factory_creates_express_flow() {
    let short_val = json::JsonValue::from("ExpressFlow");
    let _d1 = DriverFactory::make_boxed_from_json(&short_val);
    let parsed = json::parse("\"ExpressFlow\"").unwrap();
    let _d2 = DriverFactory::make_boxed_from_json(&parsed);
}

#[test]
fn express_flow_passes_basic_collision_and_medium_scenarios() {
    let scenarios = [
        ("test_jsons/single.json", 20.0, 1),
        ("test_jsons/single_finish.json", 10.0, 1),
        ("test_jsons/single_switch_in.json", 20.0, 1),
        ("test_jsons/single_no_switch.json", 20.0, 1),
        ("test_jsons/circular_4.json", 20.0, 4),
        ("test_jsons/circular_36.json", 20.0, 36),
        ("test_jsons/fast_slow_2.json", 20.0, 2),
        ("test_jsons/first_straight.json", 20.0, 2),
        ("test_jsons/first_switch.json", 20.0, 2),
        ("test_jsons/side_fast_slow.json", 40.0, 2),
        ("test_jsons/side_face_to_face.json", 80.0, 2),
        ("test_jsons/rand_30_4_5..1.json", 500.0, 30),
        ("test_jsons/rand_300_8_5..1.json", 1000.0, 300),
    ];
    for (path, max_t, expected_cars) in scenarios {
        let sim = run_quiet_express(path, max_t);
        assert_eq!(sim.finished_cars.len(), expected_cars, "case {path}");
    }
}

#[test]
fn coincident_cars_on_same_lane_do_not_deadlock() {
    let jobj = object! {
        n_inter: 4,
        tick: 0.1,
        r_lanes: [5.0, 4.0],
        driver: "ExpressFlow",
        init: {
            "3": { vel: 0.7, lane: 0, dst: 2, theta: PI - 0.05 },
            "6": { vel: 0.8, lane: 0, dst: 2, theta: PI - 0.05 },
        },
    };
    let setting = RoundaboutSimSetting::new(&jobj).unwrap();
    let mut sim = RoundaboutSim::new(setting, &jobj).unwrap();
    sim.set_verbose(false);
    let mut finished = false;
    while sim.t < 50.0 && !finished {
        finished |= sim.update();
    }
    assert!(finished);
    assert_eq!(sim.finished_cars.len(), 2);
}

#[test]
#[ignore]
fn express_flow_passes_rand_3000_hard_cases_fast() {
    let straight =
        sim_run_with_driver("test_jsons/rand_3000_8_6..1.json", 3000.0, "ExpressFlow").unwrap();
    assert_eq!(straight.finished_cars.len(), 3000);
    assert!(
        straight.t < 300.0,
        "expected ExpressFlow < 300s on rand_3000_straight, got {}",
        straight.t
    );

    let switch = run_quiet_express("test_jsons/rand_3000_8_6..1_switch.json", 3000.0);
    assert_eq!(switch.finished_cars.len(), 3000);
    assert!(
        switch.t < 250.0,
        "expected ExpressFlow < 250s on rand_3000_switch, got {}",
        switch.t
    );
}
