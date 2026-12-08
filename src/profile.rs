// SPDX-License-Identifier: GPL-3.0-or-later
use crate::common::Action;
use json::{JsonValue, object};

const SNAPSHOT_INTERVAL: f32 = 10.0;

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ActionCounts {
    pub straight: u64,
    pub switch_in: u64,
    pub switch_out: u64,
    pub stop: u64,
}

impl ActionCounts {
    pub fn record(&mut self, action: Action) {
        match action {
            Action::Straight => self.straight += 1,
            Action::Switch(diff) if diff > 0 => self.switch_in += 1,
            Action::Switch(diff) if diff < 0 => self.switch_out += 1,
            Action::Switch(_) | Action::Stop => self.stop += 1,
        }
    }

    pub fn total(&self) -> u64 {
        self.straight + self.switch_in + self.switch_out + self.stop
    }

    pub fn switches(&self) -> u64 {
        self.switch_in + self.switch_out
    }

    pub fn to_json(&self) -> JsonValue {
        object! {
            straight: self.straight,
            switch_in: self.switch_in,
            switch_out: self.switch_out,
            stop: self.stop,
        }
    }
}

#[derive(Debug, Clone)]
pub struct TickSnapshot {
    pub t: f32,
    pub active_cars: usize,
    pub finished_cars: usize,
    pub lane_counts: Vec<usize>,
    pub stop_ratio: f32,
}

#[derive(Debug, Clone)]
pub struct SimProfile {
    pub total_cars: usize,
    pub ticks: u64,
    pub sim_time: f32,
    pub min_tick: f32,
    pub max_tick: f32,
    pub requested_actions: ActionCounts,
    pub granted_actions: ActionCounts,
    pub straight_rejects: u64,
    pub switch_rejects: u64,
    pub lane_car_ticks: Vec<u64>,
    pub lane_max_occupancy: Vec<usize>,
    pub finish_times: Vec<f32>,
    pub snapshots: Vec<TickSnapshot>,
    next_snapshot_t: f32,
}

fn ratio(num: u64, denom: u64) -> f32 {
    if denom == 0 {
        0.0
    } else {
        num as f32 / denom as f32
    }
}

impl SimProfile {
    pub fn new(total_cars: usize, num_lanes: usize) -> Self {
        Self {
            total_cars,
            ticks: 0,
            sim_time: 0.0,
            min_tick: f32::INFINITY,
            max_tick: 0.0,
            requested_actions: ActionCounts::default(),
            granted_actions: ActionCounts::default(),
            straight_rejects: 0,
            switch_rejects: 0,
            lane_car_ticks: vec![0; num_lanes],
            lane_max_occupancy: vec![0; num_lanes],
            finish_times: Vec::with_capacity(total_cars),
            snapshots: Vec::new(),
            next_snapshot_t: 0.0,
        }
    }

    pub fn record_action_pair(&mut self, requested: Action, granted: Action) {
        self.requested_actions.record(requested);
        self.granted_actions.record(granted);
        if matches!(granted, Action::Stop) {
            match requested {
                Action::Straight => self.straight_rejects += 1,
                Action::Switch(diff) if diff != 0 => self.switch_rejects += 1,
                _ => {}
            }
        }
    }

    pub fn record_finish(&mut self, t: f32) {
        self.finish_times.push(t);
    }

    pub fn record_tick(
        &mut self,
        t: f32,
        tick: f32,
        lane_counts: &[usize],
        active_cars: usize,
        finished_cars: usize,
        tick_stops: usize,
    ) {
        self.ticks += 1;
        self.sim_time = t;
        self.min_tick = self.min_tick.min(tick);
        self.max_tick = self.max_tick.max(tick);
        for (i, &count) in lane_counts.iter().enumerate() {
            self.lane_car_ticks[i] += count as u64;
            self.lane_max_occupancy[i] = self.lane_max_occupancy[i].max(count);
        }
        if t >= self.next_snapshot_t || active_cars == 0 {
            let cars_in_tick: usize = lane_counts.iter().sum();
            let stop_ratio = (tick_stops as f32 / cars_in_tick.max(1) as f32).min(1.0);
            self.snapshots.push(TickSnapshot {
                t,
                active_cars,
                finished_cars,
                lane_counts: lane_counts.to_vec(),
                stop_ratio,
            });
            while self.next_snapshot_t <= t {
                self.next_snapshot_t += SNAPSHOT_INTERVAL;
            }
        }
    }

    pub fn avg_tick(&self) -> f32 {
        if self.ticks == 0 {
            0.0
        } else {
            self.sim_time / self.ticks as f32
        }
    }

    pub fn stop_rate(&self) -> f32 {
        ratio(self.granted_actions.stop, self.granted_actions.total())
    }

    pub fn straight_reject_rate(&self) -> f32 {
        ratio(self.straight_rejects, self.requested_actions.straight)
    }

    pub fn switch_reject_rate(&self) -> f32 {
        ratio(self.switch_rejects, self.requested_actions.switches())
    }

    pub fn throughput(&self) -> f32 {
        if self.sim_time <= 0.0 {
            0.0
        } else {
            self.finish_times.len() as f32 / self.sim_time
        }
    }

    pub fn lane_avg_occupancy(&self) -> Vec<f32> {
        let denom = self.ticks.max(1) as f32;
        self.lane_car_ticks
            .iter()
            .map(|&s| s as f32 / denom)
            .collect()
    }

    pub fn finish_time_stats(&self) -> Option<(f32, f32, f32, f32, f32)> {
        if self.finish_times.is_empty() {
            return None;
        }
        let mut sorted = self.finish_times.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let n = sorted.len();
        let mean = sorted.iter().sum::<f32>() / n as f32;
        let p95 = sorted[((n - 1) as f32 * 0.95).round() as usize];
        Some((sorted[0], mean, sorted[n / 2], p95, sorted[n - 1]))
    }

    pub fn to_json(&self) -> JsonValue {
        let stats = self.finish_time_stats();
        object! {
            total_cars: self.total_cars,
            finished_cars: self.finish_times.len(),
            ticks: self.ticks,
            sim_time: self.sim_time,
            min_tick: if self.ticks == 0 { 0.0 } else { self.min_tick },
            avg_tick: self.avg_tick(),
            max_tick: self.max_tick,
            stop_rate: self.stop_rate(),
            straight_reject_rate: self.straight_reject_rate(),
            switch_reject_rate: self.switch_reject_rate(),
            throughput: self.throughput(),
            lane_max_occupancy: self.lane_max_occupancy.clone(),
            lane_avg_occupancy: self.lane_avg_occupancy(),
            requested_actions: self.requested_actions.to_json(),
            granted_actions: self.granted_actions.to_json(),
            finish_time_p50: stats.map_or(0.0, |s| s.2),
            finish_time_p95: stats.map_or(0.0, |s| s.3),
            finish_time_max: stats.map_or(0.0, |s| s.4),
        }
    }

    pub fn format_summary(&self) -> String {
        let stats = match self.finish_time_stats() {
            Some((min, mean, p50, p95, max)) => {
                format!("min={min:.2} mean={mean:.2} p50={p50:.2} p95={p95:.2} max={max:.2}")
            }
            None => "none".to_string(),
        };
        format!(
            "finished={}/{} t={:.2} ticks={} avg_tick={:.4} stop={:.1}% str_rej={:.1}% sw_rej={:.1}% thru={:.2}/s peak_lanes={:?} finish_t=[{}]",
            self.finish_times.len(),
            self.total_cars,
            self.sim_time,
            self.ticks,
            self.avg_tick(),
            self.stop_rate() * 100.0,
            self.straight_reject_rate() * 100.0,
            self.switch_reject_rate() * 100.0,
            self.throughput(),
            self.lane_max_occupancy,
            stats,
        )
    }
}
