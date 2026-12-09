use super::{Driver, LocalState, NeighborRelation, continue_in_progress_switch};
use crate::common::{Action, SWITCH_IN, SWITCH_OUT, is_on_lane, unwrap_theta};
use crate::setting::SwitchPolicy;
use crate::{Car, DIST_ALLOW, RoundaboutSimSetting};
use std::any::Any;
use std::f32::consts::PI;

struct LocalAwareConfig {
    exit_tol_factor: f32,
    flood_min_vel: f32,
    flood_cutoff_ts: f32,
    lane0_evict_window_ts: f32,
    lane0_evict_max_time: f32,
    slow_inward_min_theta: f32,
    sparse_gap_threshold: f32,
    sparse_inward_min_theta: f32,
    min_stay_before_evac: f32,
    stop_ema_alpha: f32,
    evac_stop_threshold: f32,
    base_probe_cooldown: f32,
    max_probe_cooldown: f32,
}

impl Default for LocalAwareConfig {
    fn default() -> Self {
        Self {
            exit_tol_factor: 0.95,
            flood_min_vel: 0.50,
            flood_cutoff_ts: 65.0,
            lane0_evict_window_ts: 15.0,
            lane0_evict_max_time: 20.0,
            slow_inward_min_theta: 1.5,
            sparse_gap_threshold: 0.08,
            sparse_inward_min_theta: 2.2,
            min_stay_before_evac: 25.0,
            stop_ema_alpha: 0.05,
            evac_stop_threshold: 0.98,
            base_probe_cooldown: 0.5,
            max_probe_cooldown: 4.0,
        }
    }
}

pub(super) struct LocalAwareDriver {
    cfg: LocalAwareConfig,
    has_observation: bool,
    local_states: Vec<LocalState>,
    lane: usize,
    lane_enter_ts: f32,
    last_ts: f32,
    stop_ema: f32,
    cooldown_until: f32,
    consecutive_rejects: u32,
}

impl LocalAwareDriver {
    pub(super) fn new() -> Self {
        Self {
            cfg: LocalAwareConfig::default(),
            has_observation: false,
            local_states: Vec::new(),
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

    fn is_lane_empty(&self, lane: usize) -> bool {
        self.has_observation && !self.local_states.iter().any(|s| s.lane == lane)
    }

    /// Estimates angular spacing between the two observed neighbors on `lane`.
    /// Returns `2*PI` when empty or only 1 neighbor exists (very sparse).
    fn observed_lane_gap(&self, lane: usize) -> Option<f32> {
        if !self.has_observation {
            return None;
        }
        let mut front = None;
        let mut behind = None;
        let mut count = 0usize;
        for nb in self.local_states.iter().filter(|s| s.lane == lane) {
            count += 1;
            match nb.relation {
                NeighborRelation::Front => front = Some(nb),
                NeighborRelation::Behind => behind = Some(nb),
            }
        }
        if count < 2 {
            return Some(2.0 * PI);
        }
        match (front, behind) {
            (Some(f), Some(b)) => Some(unwrap_theta((f.pos / b.pos).arg())),
            _ => Some(2.0 * PI),
        }
    }

    /// Predicts whether switching into `target_lane` is likely unblocked based on observed neighbors.
    fn is_target_lane_open(
        &self,
        car: &Car,
        target_lane: usize,
        setting: &RoundaboutSimSetting,
    ) -> bool {
        if !self.has_observation || matches!(setting.switch_policy, SwitchPolicy::SwitchFirst) {
            return true;
        }
        let r_target = setting.r_lanes[target_lane];
        for nb in self.local_states.iter().filter(|s| s.lane == target_lane) {
            if !matches!(nb.last_action, Action::Straight) {
                continue;
            }
            let behind_gap = (car.pos / nb.pos).arg();
            let step_theta = nb.vel * setting.tick / r_target;
            if behind_gap >= 0.0 && behind_gap > step_theta {
                return false;
            }
        }
        true
    }

    fn is_adjacent_sparse(&self, lane: usize) -> bool {
        self.observed_lane_gap(lane)
            .is_some_and(|gap| gap > self.cfg.sparse_gap_threshold)
    }

    fn slow_target_lane(&self, car: &Car, setting: &RoundaboutSimSetting) -> usize {
        let n = setting.r_lanes.len();
        if n <= 2 {
            return n - 1;
        }
        let mid_vel = 0.2 + 0.72 * (self.cfg.flood_min_vel - 0.2);
        if car.vel <= mid_vel {
            n - 1
        } else {
            (n - 2).max(2)
        }
    }

    fn should_flood_out(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> bool {
        if matches!(setting.switch_policy, SwitchPolicy::SwitchFirst) {
            return true;
        }
        if car.vel < self.cfg.flood_min_vel || ts >= self.cfg.flood_cutoff_ts {
            return false;
        }
        if !self.has_observation {
            return true;
        }
        // In sparse outer traffic, only merge onto lane 0 if lane 0 is empty; in dense platoons, flood.
        if car.lane == 1 && self.is_adjacent_sparse(0) {
            return self.is_lane_empty(0);
        }
        true
    }

    fn desired_probe(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> Option<Action> {
        if ts < self.cooldown_until {
            return None;
        }
        let n = setting.r_lanes.len();
        if n <= 1 || matches!(setting.switch_policy, SwitchPolicy::SwitchFirst) {
            return None;
        }
        let rem = unwrap_theta((car.dst / car.pos).arg());

        if car.lane == 0 {
            let lane0_time = setting.r_lanes[0] * rem / car.vel;
            if ts < self.cfg.lane0_evict_window_ts
                && car.vel < self.cfg.flood_min_vel
                && lane0_time > self.cfg.lane0_evict_max_time
                && self.is_target_lane_open(car, 1, setting)
            {
                return Some(SWITCH_IN);
            }
            if self.has_observation
                && rem > self.cfg.sparse_inward_min_theta
                && self.is_adjacent_sparse(0)
                && self.is_adjacent_sparse(1)
                && self.is_target_lane_open(car, 1, setting)
            {
                return Some(SWITCH_IN);
            }
            return None;
        }

        // Deadlock safety evacuation on inner lanes.
        if car.lane >= 2
            && ts - self.lane_enter_ts >= self.cfg.min_stay_before_evac
            && self.stop_ema >= self.cfg.evac_stop_threshold
            && self.is_target_lane_open(car, car.lane - 1, setting)
        {
            return Some(SWITCH_OUT);
        }

        // Slow cars dive into innermost shortcut lanes when the inner neighbor lane is open.
        if car.vel < self.cfg.flood_min_vel && rem > self.cfg.slow_inward_min_theta {
            let target = self.slow_target_lane(car, setting);
            if car.lane < target && self.is_target_lane_open(car, car.lane + 1, setting) {
                return Some(SWITCH_IN);
            }
        }

        // In sparse traffic (observed), take open inner shortcuts while far from destination.
        if self.has_observation
            && car.lane + 1 < n
            && rem > self.cfg.sparse_inward_min_theta
            && self.is_adjacent_sparse(car.lane)
            && self.is_adjacent_sparse(car.lane + 1)
            && self.is_target_lane_open(car, car.lane + 1, setting)
        {
            return Some(SWITCH_IN);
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

impl Driver for LocalAwareDriver {
    fn init(&mut self, car: &Car, _setting: &RoundaboutSimSetting) {
        self.has_observation = false;
        self.local_states.clear();
        self.reset_lane(car.lane, 0.0);
    }

    fn observe_any(&mut self, states: &mut dyn Any) {
        if let Some(slot) = states.downcast_mut::<Option<Vec<LocalState>>>()
            && let Some(local_states) = slot.take()
        {
            self.local_states = local_states;
            self.has_observation = true;
        }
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
