use crate::common::is_on_lane;
use crate::common::{Action, THETA_ALLOW, unwrap_theta};
use crate::common::{SWITCH_IN, SWITCH_OUT};
use crate::{Car, DIST_ALLOW, RoundaboutSimSetting};
use json::JsonValue;
use num_complex::Complex;

fn continue_in_progress_switch(car: &Car, setting: &RoundaboutSimSetting) -> Option<Action> {
    let r_lane = setting.r_lanes[car.lane];
    if is_on_lane(&car.pos, r_lane) {
        None
    } else if car.pos.norm() > r_lane {
        Some(SWITCH_OUT)
    } else {
        Some(SWITCH_IN)
    }
}

pub trait Driver {
    fn init(&mut self, _car: &Car, _setting: &RoundaboutSimSetting) {}
    fn drive(&self, car: &Car, _ts: f32, setting: &RoundaboutSimSetting) -> Action;
    fn update(&mut self, _car: &Car, _ts: f32, _setting: &RoundaboutSimSetting) {}
}

pub struct DriverFactory {}

struct ShortestDistDriver;

const SHORTEST_TIME_DRIVER_MIN_STAY: f32 = 5.0;
const SHORTEST_TIME_DRIVER_REFRESH: f32 = 20.0;

struct ShortestTimeDriver {
    lane_last_ts: Vec<f32>,
    lane_last_pos: Vec<Complex<f32>>,
    lane_vel: Vec<f32>,
    prev_lane: usize,
}

impl DriverFactory {
    fn make_shortest_dist_driver_boxed() -> Box<dyn Driver> {
        Box::new(ShortestDistDriver {})
    }
    fn make_shortest_time_driver_boxed() -> Box<dyn Driver> {
        Box::new(ShortestTimeDriver {
            lane_last_ts: Vec::new(),
            lane_last_pos: Vec::new(),
            lane_vel: Vec::new(),
            prev_lane: 0,
        })
    }
    fn make_adaptive_flow_driver_boxed() -> Box<dyn Driver> {
        Box::new(AdaptiveFlowDriver::new())
    }
    fn make_default_driver_boxed() -> Box<dyn Driver> {
        DriverFactory::make_shortest_dist_driver_boxed()
    }
    pub fn make_boxed_from_json(jobj: &JsonValue) -> Box<dyn Driver> {
        match jobj.as_str() {
            Some("ShortestDist") => DriverFactory::make_shortest_dist_driver_boxed(),
            Some("ShortestTime") => DriverFactory::make_shortest_time_driver_boxed(),
            Some("AdaptiveFlow") => DriverFactory::make_adaptive_flow_driver_boxed(),
            _ => DriverFactory::make_default_driver_boxed(),
        }
    }
}

impl Driver for ShortestDistDriver {
    fn drive(&self, car: &Car, _ts: f32, setting: &RoundaboutSimSetting) -> Action {
        if car.finished() {
            // finished
            return Action::Stop;
        }
        if let Some(switch_action) = continue_in_progress_switch(car, setting) {
            return switch_action;
        }
        let rem_theta = (car.dst / car.pos).to_polar().1.abs(); // remaining
        if car.lane > 0 && rem_theta <= THETA_ALLOW {
            // switch out
            SWITCH_OUT
        } else {
            // greedy
            // cost for straight then switch out
            let r0 = setting.r_lanes[0];
            let r_curr = setting.r_lanes[car.lane];
            let unwrapped_theta = unwrap_theta((car.dst / car.pos).arg());
            // (arc) + (switch out)
            let straight_dist = (r_curr * unwrapped_theta) + (r0 - r_curr);
            let switch_in_dist = if car.lane + 1 >= setting.r_lanes.len() {
                // can't switch in
                f32::INFINITY
            } else {
                // 2 * (switch one in/out) + (inner arc) + (switch from curr to outter most)
                let r_inner = setting.r_lanes[car.lane + 1];
                (2.0 * (r_curr - r_inner)) + (r_inner * unwrapped_theta) + (r0 - r_curr)
            };

            if switch_in_dist < straight_dist && car.lane < setting.r_lanes.len() - 1 {
                SWITCH_IN
            } else {
                Action::Straight
            }
        }
    }
}

impl Driver for ShortestTimeDriver {
    fn init(&mut self, car: &Car, setting: &RoundaboutSimSetting) {
        self.lane_last_ts = vec![0.0; setting.r_lanes.len()];
        self.lane_last_pos = vec![car.pos; setting.r_lanes.len()];
        self.lane_vel = vec![car.vel; setting.r_lanes.len()];
    }
    fn drive(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> Action {
        /*
         * Choose the lane that gives the earlies arrival time
         * Discard lane vel record that are too long ago
         */
        if car.finished() {
            return Action::Stop;
        }
        if let Some(switch_action) = continue_in_progress_switch(car, setting) {
            return switch_action;
        }
        if ts - self.lane_last_ts[car.lane] < SHORTEST_TIME_DRIVER_MIN_STAY {
            return Action::Straight;
        }
        let mut min_time = f32::INFINITY;
        let mut min_lane = car.lane;
        for (i, r_lane) in setting.r_lanes.iter().enumerate() {
            let lane_vel = self.lane_vel[i];
            let unwrapped_theta = unwrap_theta((car.dst / car.pos).arg());
            let lane_time = r_lane * unwrapped_theta / lane_vel
                + (setting.r_lanes[i] - setting.r_lanes[car.lane]).abs() / car.vel
                + (setting.r_lanes[0] - setting.r_lanes[i]) / car.vel;
            if lane_time < min_time {
                min_time = lane_time;
                min_lane = i;
            }
        }
        if min_lane < car.lane {
            SWITCH_OUT
        } else if min_lane > car.lane {
            SWITCH_IN
        } else {
            Action::Straight
        }
    }
    fn update(&mut self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) {
        let Car {
            lane,
            action,
            pos,
            vel,
            ..
        } = *car;
        // reset lane record
        if self.prev_lane != car.lane {
            self.prev_lane = lane;
            self.lane_vel[lane] = vel;
            self.lane_last_pos[lane] = pos;
            self.lane_last_ts[lane] = ts;
        }
        // refresh the oldest record
        let mut need_refresh = None;
        let mut oldest_ts = f32::INFINITY;
        for (i, last_ts) in self.lane_last_ts.iter_mut().enumerate() {
            if ts - *last_ts > SHORTEST_TIME_DRIVER_REFRESH && i != lane && *last_ts < oldest_ts {
                oldest_ts = *last_ts;
                need_refresh = Some(i);
            }
        }
        if let Some(i) = need_refresh {
            self.lane_vel[i] *= 2.0;
            if self.lane_vel[i] > vel {
                self.lane_vel[i] = vel;
            }
            self.lane_last_ts[i] = ts;
        }
        match action {
            Action::Straight | Action::Stop => {
                self.lane_vel[lane] = setting.r_lanes[lane]
                    * unwrap_theta((pos / self.lane_last_pos[lane]).arg())
                    / (ts - self.lane_last_ts[lane]);
                if self.lane_vel[lane] > vel {
                    self.lane_vel[lane] = vel;
                }
            }
            _ => {}
        }
        self.prev_lane = car.lane;
    }
}

struct AdaptiveFlowConfig {
    exit_tol_factor: f32,
    min_stay_before_evac: f32,
    stop_ema_alpha: f32,
    stop_ratio_evac_threshold: f32,
    eff_vel_evac_ratio: f32,
    base_probe_cooldown: f32,
    max_probe_cooldown: f32,
}

impl Default for AdaptiveFlowConfig {
    fn default() -> Self {
        Self {
            exit_tol_factor: 0.95,
            min_stay_before_evac: 1.0,
            stop_ema_alpha: 0.15,
            stop_ratio_evac_threshold: 0.45,
            eff_vel_evac_ratio: 0.35,
            base_probe_cooldown: 0.5,
            max_probe_cooldown: 4.0,
        }
    }
}

struct LaneFlowTracker {
    lane: usize,
    lane_enter_ts: f32,
    last_ts: f32,
    last_theta: f32,
    stop_ema: f32,
    eff_vel_ema: f32,
    cooldown_until: f32,
    consecutive_rejects: u32,
}

impl LaneFlowTracker {
    fn new() -> Self {
        Self {
            lane: 0,
            lane_enter_ts: 0.0,
            last_ts: 0.0,
            last_theta: 0.0,
            stop_ema: 0.0,
            eff_vel_ema: 0.0,
            cooldown_until: 0.0,
            consecutive_rejects: 0,
        }
    }

    fn reset_for_lane(&mut self, car: &Car, ts: f32) {
        self.lane = car.lane;
        self.lane_enter_ts = ts;
        self.last_ts = ts;
        self.last_theta = car.pos.arg();
        self.stop_ema = 0.0;
        self.eff_vel_ema = car.vel;
        self.cooldown_until = ts;
        self.consecutive_rejects = 0;
    }

    fn is_congested(&self, car: &Car, ts: f32, cfg: &AdaptiveFlowConfig) -> bool {
        if ts - self.lane_enter_ts < cfg.min_stay_before_evac {
            return false;
        }
        self.stop_ema >= cfg.stop_ratio_evac_threshold
            || self.eff_vel_ema <= car.vel * cfg.eff_vel_evac_ratio
    }

    fn can_probe_evacuation(&self, car: &Car, ts: f32, cfg: &AdaptiveFlowConfig) -> bool {
        car.lane >= 2 && ts >= self.cooldown_until && self.is_congested(car, ts, cfg)
    }

    fn record_step(
        &mut self,
        car: &Car,
        ts: f32,
        r_lane: f32,
        was_evac_probe: bool,
        cfg: &AdaptiveFlowConfig,
    ) {
        if car.lane != self.lane {
            self.reset_for_lane(car, ts);
            return;
        }

        let dt = ts - self.last_ts;
        if dt > 0.0 {
            let alpha = cfg.stop_ema_alpha;
            let stopped = matches!(car.action, Action::Stop);
            if was_evac_probe && stopped {
                self.consecutive_rejects = self.consecutive_rejects.saturating_add(1);
                let factor = (1u32 << self.consecutive_rejects.min(4)) as f32;
                let backoff = (cfg.base_probe_cooldown * factor).min(cfg.max_probe_cooldown);
                self.cooldown_until = ts + backoff;
            } else {
                if was_evac_probe {
                    self.consecutive_rejects = 0;
                }
                let stop_sample = if stopped { 1.0 } else { 0.0 };
                self.stop_ema = (1.0 - alpha) * self.stop_ema + alpha * stop_sample;

                if matches!(car.action, Action::Straight | Action::Stop) {
                    let prev_unit = Complex::from_polar(1.0, self.last_theta);
                    let dtheta = unwrap_theta((car.pos / prev_unit).arg());
                    let inst_vel = if dtheta < core::f32::consts::PI {
                        (dtheta * r_lane / dt).min(car.vel)
                    } else {
                        0.0
                    };
                    self.eff_vel_ema = (1.0 - alpha) * self.eff_vel_ema + alpha * inst_vel;
                }
            }
        }

        self.last_ts = ts;
        self.last_theta = car.pos.arg();
    }
}

struct AdaptiveFlowDriver {
    config: AdaptiveFlowConfig,
    tracker: LaneFlowTracker,
}

impl AdaptiveFlowDriver {
    fn new() -> Self {
        Self {
            config: AdaptiveFlowConfig::default(),
            tracker: LaneFlowTracker::new(),
        }
    }

    fn is_exit_aligned(car: &Car, setting: &RoundaboutSimSetting, tol_factor: f32) -> bool {
        let exit_theta_tol = (DIST_ALLOW * tol_factor) / setting.r_lanes[0];
        (car.dst / car.pos).arg().abs() <= exit_theta_tol
    }

    fn decide_on_lane(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> Action {
        if car.lane == 0 {
            return Action::Straight;
        }
        if Self::is_exit_aligned(car, setting, self.config.exit_tol_factor) {
            return SWITCH_OUT;
        }
        if self.tracker.can_probe_evacuation(car, ts, &self.config) {
            return SWITCH_OUT;
        }
        Action::Straight
    }
}

impl Driver for AdaptiveFlowDriver {
    fn init(&mut self, car: &Car, _setting: &RoundaboutSimSetting) {
        self.tracker.reset_for_lane(car, 0.0);
    }

    fn drive(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> Action {
        if car.finished() {
            return Action::Stop;
        }
        if let Some(switch_action) = continue_in_progress_switch(car, setting) {
            return switch_action;
        }
        self.decide_on_lane(car, ts, setting)
    }

    fn update(&mut self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) {
        let r_lane = setting.r_lanes[car.lane];
        let on_lane = is_on_lane(&car.pos, r_lane);
        let at_exit = Self::is_exit_aligned(car, setting, self.config.exit_tol_factor);
        let was_evac_probe = on_lane
            && !at_exit
            && self
                .tracker
                .can_probe_evacuation(car, self.tracker.last_ts, &self.config);
        self.tracker
            .record_step(car, ts, r_lane, was_evac_probe, &self.config);
    }
}
