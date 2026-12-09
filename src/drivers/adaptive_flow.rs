use super::{Driver, continue_in_progress_switch};
use crate::common::{Action, SWITCH_OUT, is_on_lane, unwrap_theta};
use crate::{Car, DIST_ALLOW, RoundaboutSimSetting};
use num_complex::Complex;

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

pub(super) struct AdaptiveFlowDriver {
    config: AdaptiveFlowConfig,
    tracker: LaneFlowTracker,
}

impl AdaptiveFlowDriver {
    pub(super) fn new() -> Self {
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
