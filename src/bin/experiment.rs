// SPDX-License-Identifier: GPL-3.0-or-later
use json::{JsonValue, object};
use roundabout_sim::{RoundaboutSim, SimProfile};
use std::env;
use std::fs;
use std::time::{Duration, Instant};

struct ExperimentCase {
    name: String,
    path: String,
    max_t: f32,
}

struct ExperimentConfig {
    drivers: Vec<String>,
    cases: Vec<ExperimentCase>,
    overlays: Vec<String>,
    compare_observe: bool,
    wall_limit_secs: u64,
    json_out: Option<String>,
}

struct RunResult {
    case_name: String,
    driver: String,
    observe_local: bool,
    completed_all: bool,
    aborted: bool,
    wall_ms: u128,
    profile: SimProfile,
}

impl ExperimentConfig {
    fn default_cases(max_t: f32) -> Vec<ExperimentCase> {
        let paths = [
            ("rand_30", "test_jsons/rand_30_4_5..1.json"),
            ("rand_300", "test_jsons/rand_300_8_5..1.json"),
            ("rand_3000_straight", "test_jsons/rand_3000_8_6..1.json"),
            (
                "rand_3000_switch",
                "test_jsons/rand_3000_8_6..1_switch.json",
            ),
        ];
        paths
            .into_iter()
            .map(|(name, path)| ExperimentCase {
                name: name.to_string(),
                path: path.to_string(),
                max_t,
            })
            .collect()
    }

    fn from_args(args: &[String]) -> Self {
        let mut drivers = vec![
            "ShortestDist".to_string(),
            "ShortestTime".to_string(),
            "AdaptiveFlow".to_string(),
            "ExpressFlow".to_string(),
            "LocalAware".to_string(),
        ];
        let mut max_t: f32 = 3000.0;
        let mut wall_limit_secs: u64 = 45;
        let mut custom_paths: Vec<String> = Vec::new();
        let mut overlays: Vec<String> = Vec::new();
        let mut compare_observe = false;
        let mut json_out: Option<String> = None;

        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--drivers" if i + 1 < args.len() => {
                    drivers = args[i + 1]
                        .split(',')
                        .map(|s| s.trim().to_string())
                        .filter(|s| !s.is_empty())
                        .collect();
                    i += 2;
                }
                "--max-t" if i + 1 < args.len() => {
                    max_t = args[i + 1].parse().expect("invalid --max-t");
                    i += 2;
                }
                "--wall-limit" if i + 1 < args.len() => {
                    wall_limit_secs = args[i + 1].parse().expect("invalid --wall-limit");
                    i += 2;
                }
                "--override" if i + 1 < args.len() => {
                    overlays.push(args[i + 1].clone());
                    i += 2;
                }
                "--compare-observe" => {
                    compare_observe = true;
                    i += 1;
                }
                "--json" if i + 1 < args.len() => {
                    json_out = Some(args[i + 1].clone());
                    i += 2;
                }
                path => {
                    custom_paths.push(path.to_string());
                    i += 1;
                }
            }
        }

        let cases = if custom_paths.is_empty() {
            Self::default_cases(max_t)
        } else {
            custom_paths
                .into_iter()
                .map(|path| {
                    let name = path
                        .rsplit('/')
                        .next()
                        .unwrap_or(&path)
                        .trim_end_matches(".json")
                        .to_string();
                    ExperimentCase { name, path, max_t }
                })
                .collect()
        };

        Self {
            drivers,
            cases,
            overlays,
            compare_observe,
            wall_limit_secs,
            json_out,
        }
    }
}

fn run_single_case(
    case: &ExperimentCase,
    overlays: &[String],
    driver: &str,
    wall_limit: Duration,
) -> RunResult {
    let mut sim = RoundaboutSim::from_json_with_overlays(&case.path, overlays, Some(driver))
        .expect("failed to load scenario");
    let observe_local = sim.setting.observe_local_states;
    sim.set_verbose(false);
    let start = Instant::now();
    let mut finished = false;
    while (sim.t < case.max_t || case.max_t < 0.0) && !finished && start.elapsed() < wall_limit {
        finished |= sim.update();
    }
    let completed_all = finished && sim.finished_cars.len() == sim.profile.total_cars;
    let aborted = finished && !completed_all;
    RunResult {
        case_name: case.name.clone(),
        driver: driver.to_string(),
        observe_local,
        completed_all,
        aborted,
        wall_ms: start.elapsed().as_millis(),
        profile: sim.profile,
    }
}

fn print_results_table(results: &[RunResult]) {
    println!(
        "{:<18} {:<13} {:<4} {:<6} {:>10} {:>8} {:>7} {:>7} {:>7} {:>7} {:>7}  {}",
        "Case",
        "Driver",
        "Obs",
        "Status",
        "Finished",
        "SimT",
        "Wall(s)",
        "AvgDt",
        "Stop%",
        "SwRej%",
        "Thru/s",
        "PeakLanes"
    );
    println!("{}", "-".repeat(126));
    for r in results {
        let p = &r.profile;
        let obs = if r.observe_local { "yes" } else { "no" };
        let status = if r.completed_all {
            "PASS"
        } else if r.aborted {
            "ABORT"
        } else {
            "LIMIT"
        };
        println!(
            "{:<18} {:<13} {:<4} {:<6} {:>4}/{:<5} {:>8.2} {:>7.2} {:>7.4} {:>6.1}% {:>6.1}% {:>7.2}  {:?}",
            r.case_name,
            r.driver,
            obs,
            status,
            p.finish_times.len(),
            p.total_cars,
            p.sim_time,
            r.wall_ms as f64 / 1000.0,
            p.avg_tick(),
            p.stop_rate() * 100.0,
            p.switch_reject_rate() * 100.0,
            p.throughput(),
            p.lane_max_occupancy,
        );
    }
}

fn print_trajectory(result: &RunResult) {
    let snaps = &result.profile.snapshots;
    if snaps.is_empty() {
        return;
    }
    let obs = if result.observe_local {
        "obs=on"
    } else {
        "obs=off"
    };
    println!(
        "\nTrajectory [{} | {} | {}]:",
        result.case_name, result.driver, obs
    );
    let step = (snaps.len() / 6).max(1);
    for (idx, s) in snaps.iter().enumerate() {
        if idx % step == 0 || idx + 1 == snaps.len() {
            println!(
                "  t={:>6.1} finished={:>4}/{} active={:>4} stop={:>5.1}% lanes={:?}",
                s.t,
                s.finished_cars,
                result.profile.total_cars,
                s.active_cars,
                s.stop_ratio * 100.0,
                s.lane_counts,
            );
        }
    }
}

fn write_json_report(results: &[RunResult], out_path: &str) {
    let mut arr = JsonValue::new_array();
    for r in results {
        let _ = arr.push(object! {
            case: r.case_name.clone(),
            driver: r.driver.clone(),
            observe_local_states: r.observe_local,
            completed_all: r.completed_all,
            aborted: r.aborted,
            wall_ms: r.wall_ms as u64,
            profile: r.profile.to_json(),
        });
    }
    fs::write(out_path, json::stringify_pretty(arr, 2)).expect("failed to write json report");
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let cfg = ExperimentConfig::from_args(&args);
    let wall_limit = Duration::from_secs(cfg.wall_limit_secs);
    let overlay_sets: Vec<Vec<String>> = if cfg.compare_observe {
        let mut with_obs = cfg.overlays.clone();
        with_obs.push("test_json_override/observe_local.json".to_string());
        vec![cfg.overlays.clone(), with_obs]
    } else {
        vec![cfg.overlays.clone()]
    };
    let mut results = Vec::new();
    for case in &cfg.cases {
        for driver in &cfg.drivers {
            for overlays in &overlay_sets {
                results.push(run_single_case(case, overlays, driver, wall_limit));
            }
        }
    }
    print_results_table(&results);
    for r in &results {
        if r.profile.total_cars >= 3000 {
            print_trajectory(r);
        }
    }
    if let Some(out_path) = &cfg.json_out {
        write_json_report(&results, out_path);
        println!("\nWrote JSON report to {out_path}");
    }
}
