// SPDX-License-Identifier: GPL-3.0-or-later
use json::object;
use roundabout_sim::{
    DriverFactory, RoundaboutSim, apply_json_overlay, apply_json_overlays, load_json_with_overlays,
};

fn run_case(path: &str, overlays: &[&str], max_t: f32, driver: &str) -> RoundaboutSim {
    let mut sim = RoundaboutSim::from_json_with_overlays(path, overlays, Some(driver))
        .expect("failed to load scenario");
    sim.set_verbose(false);
    let mut finished = false;
    while (sim.t < max_t || max_t < 0.0) && !finished {
        finished |= sim.update();
    }
    assert!(finished, "{path} ({driver}) did not finish within {max_t}");
    assert_eq!(
        sim.finished_cars.len(),
        sim.profile.total_cars,
        "{path} ({driver}) aborted early"
    );
    sim
}

#[test]
fn overlay_adds_observe_local_states_key_preserving_base() {
    let merged = load_json_with_overlays(
        "test_jsons/single.json",
        &["test_json_override/observe_local.json"],
    );
    assert_eq!(merged["observe-local-states"].as_bool(), Some(true));
    assert_eq!(merged["n_inter"].as_usize(), Some(2));
    assert!(merged["init"].has_key("0"));
}

#[test]
fn overlay_recursively_merges_nested_objects_in_order() {
    let mut base = object! {
        n_inter: 4,
        "observe-local-states": false,
        init: {
            "0": { vel: 0.5, lane: 1, dst: 2, theta: 0.0 },
            "1": { vel: 0.8, lane: 0, dst: 3, theta: 1.0 },
        },
    };
    let ov1 = object! {
        "observe-local-states": true,
        init: {
            "0": { vel: 1.1 },
        },
    };
    let ov2 = object! {
        driver: "LocalAware",
        init: {
            "0": { dst: 1 },
        },
    };
    apply_json_overlay(&mut base, &ov1);
    assert_eq!(base["observe-local-states"].as_bool(), Some(true));
    assert_eq!(base["init"]["0"]["vel"].as_f32(), Some(1.1));
    assert_eq!(base["init"]["0"]["lane"].as_usize(), Some(1));
    assert!(base["init"].has_key("1"));

    apply_json_overlays(&mut base, &[ov2]);
    assert_eq!(base["driver"].as_str(), Some("LocalAware"));
    assert_eq!(base["init"]["0"]["dst"].as_usize(), Some(1));
    assert_eq!(base["init"]["0"]["vel"].as_f32(), Some(1.1));
}

#[test]
fn driver_factory_creates_local_aware() {
    let short_val = json::JsonValue::from("LocalAware");
    let _d1 = DriverFactory::make_boxed_from_json(&short_val);
    let parsed = json::parse("\"LocalAware\"").unwrap();
    let _d2 = DriverFactory::make_boxed_from_json(&parsed);
}

#[test]
fn blind_drivers_are_invariant_to_observe_local_overlay() {
    let obs = &["test_json_override/observe_local.json"];
    for driver in ["ShortestDist", "AdaptiveFlow", "ExpressFlow"] {
        let without = run_case("test_jsons/rand_30_4_5..1.json", &[], 500.0, driver);
        let with = run_case("test_jsons/rand_30_4_5..1.json", obs, 500.0, driver);
        assert!(!without.setting.observe_local_states);
        assert!(with.setting.observe_local_states);
        assert_eq!(without.profile.ticks, with.profile.ticks, "driver {driver}");
        assert!(
            (without.t - with.t).abs() < 1e-4,
            "driver {driver} changed with observe-local-states"
        );
    }
}

#[test]
fn local_aware_uses_observations_on_basic_and_medium_scenarios() {
    let obs = &["test_json_override/observe_local.json"];
    for (path, max_t) in [
        ("test_jsons/single.json", 20.0),
        ("test_jsons/circular_4.json", 20.0),
        ("test_jsons/first_straight.json", 20.0),
        ("test_jsons/first_switch.json", 20.0),
        ("test_jsons/rand_30_4_5..1.json", 500.0),
    ] {
        let _ = run_case(path, &[], max_t, "LocalAware");
        let _ = run_case(path, obs, max_t, "LocalAware");
    }

    let r300_blind = run_case("test_jsons/rand_300_8_5..1.json", &[], 1000.0, "LocalAware");
    let r300_obs = run_case("test_jsons/rand_300_8_5..1.json", obs, 1000.0, "LocalAware");
    assert!(
        r300_obs.t < r300_blind.t,
        "expected LocalAware with observe-local-states ({:.2}) to beat blind ({:.2}) on rand_300",
        r300_obs.t,
        r300_blind.t
    );
    assert!(
        r300_obs.profile.switch_reject_rate() < r300_blind.profile.switch_reject_rate(),
        "expected lower switch rejection rate with local observations"
    );
}

#[test]
#[ignore]
fn local_aware_passes_rand_3000_with_observe_overlay() {
    let obs = &["test_json_override/observe_local.json"];
    let straight = run_case(
        "test_jsons/rand_3000_8_6..1.json",
        obs,
        3000.0,
        "LocalAware",
    );
    assert_eq!(straight.finished_cars.len(), 3000);
    assert!(straight.t < 300.0);

    let switch = run_case(
        "test_jsons/rand_3000_8_6..1_switch.json",
        obs,
        3000.0,
        "LocalAware",
    );
    assert_eq!(switch.finished_cars.len(), 3000);
    assert!(switch.t < 250.0);
}
