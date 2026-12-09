use super::{Driver, continue_in_progress_switch};
use crate::common::{Action, SWITCH_IN, SWITCH_OUT, is_on_lane, unwrap_theta};
use crate::setting::SwitchPolicy;
use crate::{Car, DIST_ALLOW, RoundaboutSimSetting};

struct ExpressFlowConfig {
    exit_tol_factor: f32,
    flood_min_vel: f32,
    flood_cutoff_ts: f32,
    lane0_evict_window_ts: f32,
    slow_inward_min_theta: f32,
    min_stay_before_evac: f32,
    stop_ema_alpha: f32,
    evac_stop_threshold: f32,
    base_probe_cooldown: f32,
    max_probe_cooldown: f32,
}

impl Default for ExpressFlowConfig {
    fn default() -> Self {
        Self {
            exit_tol_factor: 0.95,
            flood_min_vel: 0.42,
            flood_cutoff_ts: 90.0,
            lane0_evict_window_ts: 15.0,
            slow_inward_min_theta: 2.2,
            min_stay_before_evac: 25.0,
            stop_ema_alpha: 0.05,
            evac_stop_threshold: 0.98,
            base_probe_cooldown: 0.5,
            max_probe_cooldown: 4.0,
        }
    }
}

pub(super) struct ExpressFlowDriver {
    cfg: ExpressFlowConfig,
    lane: usize,
    lane_enter_ts: f32,
    last_ts: f32,
    stop_ema: f32,
    cooldown_until: f32,
    consecutive_rejects: u32,
}

impl ExpressFlowDriver {
    pub(super) fn new() -> Self {
        Self {
            cfg: ExpressFlowConfig::default(),
            lane: 0,
            lane_enter_ts: 0.0,
            last_ts: 0.0,
            stop_ema: 0.0,
            cooldown_until: 0.0,
            consecutive_rejects: 0,
        }
    }

    fn reset_lane(&mut self, lane: usize, ts: f32) {
        self.lane = lane;
        self.lane_enter_ts = ts;
        self.last_ts = ts;
        self.stop_ema = 0.0;
        self.cooldown_until = ts;
        self.consecutive_rejects = 0;
    }

    fn is_exit_aligned(&self, car: &Car, setting: &RoundaboutSimSetting) -> bool {
        let tol = (DIST_ALLOW * self.cfg.exit_tol_factor) / setting.r_lanes[0];
        (car.dst / car.pos).arg().abs() <= tol
    }

    fn should_flood_out(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> bool {
        if matches!(setting.switch_policy, SwitchPolicy::SwitchFirst) {
            return true;
        }
        car.vel >= self.cfg.flood_min_vel && ts < self.cfg.flood_cutoff_ts
    }

    fn slow_target_lane(&self, car: &Car, setting: &RoundaboutSimSetting) -> usize {
        let n = setting.r_lanes.len();
        if n <= 2 {
            return n - 1;
        }
        // Spread slow cars across inner lanes (2..n-1) by speed so inner radius stays uncongested.
        let frac = ((car.vel - 0.2) / (self.cfg.flood_min_vel - 0.2)).clamp(0.0, 1.0);
        let span = (n - 1).saturating_sub(2);
        let target = (n - 1) - ((frac * span as f32).round() as usize).min(span);
        target.max(2).min(n - 1)
    }

    fn desired_probe(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> Option<Action> {
        if ts < self.cooldown_until {
            return None;
        }
        let n = setting.r_lanes.len();
        if n <= 1 {
            return None;
        }
        let rem = unwrap_theta((car.dst / car.pos).arg());

        if car.lane == 0 {
            if !matches!(setting.switch_policy, SwitchPolicy::SwitchFirst)
                && ts < self.cfg.lane0_evict_window_ts
                && car.vel < self.cfg.flood_min_vel
                && rem > self.cfg.slow_inward_min_theta
            {
                return Some(SWITCH_IN);
            }
            return None;
        }

        // Deadlock safety evacuation on inner lanes.
        if car.lane >= 2
            && ts - self.lane_enter_ts >= self.cfg.min_stay_before_evac
            && self.stop_ema >= self.cfg.evac_stop_threshold
        {
            return Some(SWITCH_OUT);
        }

        // Slow cars dive into speed-matched inner shortcut lanes while far from exit.
        if !matches!(setting.switch_policy, SwitchPolicy::SwitchFirst)
            && car.vel < self.cfg.flood_min_vel
            && rem > self.cfg.slow_inward_min_theta
        {
            let target = self.slow_target_lane(car, setting);
            if car.lane < target {
                return Some(SWITCH_IN);
            }
        }
        None
    }

    fn decide_on_lane(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> Action {
        if car.lane > 0 && self.is_exit_aligned(car, setting) {
            return SWITCH_OUT;
        }
        if car.lane > 0 && self.should_flood_out(car, ts, setting) {
            return SWITCH_OUT;
        }
        if let Some(probe) = self.desired_probe(car, ts, setting) {
            return probe;
        }
        Action::Straight
    }
}

impl Driver for ExpressFlowDriver {
    fn init(&mut self, car: &Car, _setting: &RoundaboutSimSetting) {
        self.reset_lane(car.lane, 0.0);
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
        if car.lane != self.lane {
            self.reset_lane(car.lane, ts);
            return;
        }
        let dt = ts - self.last_ts;
        let r_lane = setting.r_lanes[car.lane];
        let on_lane = is_on_lane(&car.pos, r_lane);
        let at_exit = car.lane > 0 && self.is_exit_aligned(car, setting);
        let flooding = car.lane > 0 && self.should_flood_out(car, self.last_ts, setting);
        let was_probe = on_lane
            && !at_exit
            && !flooding
            && self.desired_probe(car, self.last_ts, setting).is_some();

        if dt > 0.0 {
            let stopped = matches!(car.action, Action::Stop);
            if was_probe && stopped {
                self.consecutive_rejects = self.consecutive_rejects.saturating_add(1);
                let factor = (1u32 << self.consecutive_rejects.min(4)) as f32;
                let backoff =
                    (self.cfg.base_probe_cooldown * factor).min(self.cfg.max_probe_cooldown);
                self.cooldown_until = ts + backoff;
            } else {
                if was_probe {
                    self.consecutive_rejects = 0;
                }
                let sample = if stopped { 1.0 } else { 0.0 };
                let a = self.cfg.stop_ema_alpha;
                self.stop_ema = (1.0 - a) * self.stop_ema + a * sample;
            }
        }
        self.last_ts = ts;
    }
}
