use super::{Driver, continue_in_progress_switch};
use crate::common::{Action, SWITCH_IN, SWITCH_OUT, unwrap_theta};
use crate::{Car, RoundaboutSimSetting};
use num_complex::Complex;

const SHORTEST_TIME_DRIVER_MIN_STAY: f32 = 5.0;
const SHORTEST_TIME_DRIVER_REFRESH: f32 = 20.0;

pub(super) struct ShortestTimeDriver {
    lane_last_ts: Vec<f32>,
    lane_last_pos: Vec<Complex<f32>>,
    lane_vel: Vec<f32>,
    prev_lane: usize,
}

impl ShortestTimeDriver {
    pub(super) fn new() -> Self {
        Self {
            lane_last_ts: Vec::new(),
            lane_last_pos: Vec::new(),
            lane_vel: Vec::new(),
            prev_lane: 0,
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
