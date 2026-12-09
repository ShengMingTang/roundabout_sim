// SPDX-License-Identifier: GPL-3.0-or-later
use macroquad::prelude::*;
use roundabout_sim::*;
use std::env;

fn help() {
    println!(
        "usage: cargo run --bin roundabout_sim -- [--override <overlay.json>]... [--driver <name>] <path_to_json>"
    );
    println!("usage: cargo run --bin roundabout_sim -- gen_circular <n_cars>");
    println!(
        "usage: cargo run --bin roundabout_sim -- gen_random <n_cars> <n_inter> <r_lanes[0]> <r_lanes[1]> ..."
    );
}

#[macroquad::main("Roundabout")]
async fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 || args[1] == "help" {
        help();
    } else if args[1] == "gen_random" {
        if args.len() < 5 {
            help();
            return;
        }
        let n_cars = args[2].parse::<usize>().expect("expect usize");
        let n_dst = args[3].parse::<usize>().expect("expect usize");
        let mut r_lanes = vec![];
        for arg in args.iter().skip(4) {
            r_lanes.push(arg.parse::<f32>().expect("expect f32"));
        }
        let jobj = RoundaboutSimSetting::gen_random(n_cars, n_dst, &r_lanes);
        println!("{}", json::stringify(jobj));
    } else if args[1] == "gen_circular" {
        if args.len() < 3 {
            help();
            return;
        }
        let i = args[2].parse().expect("expect usize");
        let jobj = RoundaboutSimSetting::gen_circular(i);
        println!("{}", json::stringify(jobj));
    } else {
        let mut overlays: Vec<String> = Vec::new();
        let mut driver: Option<String> = None;
        let mut path: Option<String> = None;
        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--override" if i + 1 < args.len() => {
                    overlays.push(args[i + 1].clone());
                    i += 2;
                }
                "--driver" if i + 1 < args.len() => {
                    driver = Some(args[i + 1].clone());
                    i += 2;
                }
                val => {
                    path = Some(val.to_string());
                    i += 1;
                }
            }
        }
        match path {
            Some(p) => {
                render_run_with_overlays(&p, &overlays, -1.0, driver.as_deref()).await;
            }
            None => help(),
        }
    }
}
