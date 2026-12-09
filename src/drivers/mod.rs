mod adaptive_flow;
mod express_flow;
mod local_aware;
mod shortest_dist;
mod shortest_time;
mod state;

use crate::common::{Action, SWITCH_IN, SWITCH_OUT, is_on_lane};
use crate::{Car, RoundaboutSimSetting};
use adaptive_flow::AdaptiveFlowDriver;
use express_flow::ExpressFlowDriver;
use json::JsonValue;
use local_aware::LocalAwareDriver;
use shortest_dist::ShortestDistDriver;
use shortest_time::ShortestTimeDriver;
pub use state::{LocalState, NeighborRelation};
use std::any::Any;

pub(crate) fn continue_in_progress_switch(
    car: &Car,
    setting: &RoundaboutSimSetting,
) -> Option<Action> {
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
    fn observe<State: 'static>(&mut self, local_states: Vec<State>)
    where
        Self: Sized,
    {
        let mut slot = Some(local_states);
        self.observe_any(&mut slot);
    }
    fn observe_any(&mut self, _states: &mut dyn Any) {}
    fn drive(&self, car: &Car, _ts: f32, setting: &RoundaboutSimSetting) -> Action;
    fn update(&mut self, _car: &Car, _ts: f32, _setting: &RoundaboutSimSetting) {}
}

impl Driver for Box<dyn Driver> {
    fn init(&mut self, car: &Car, setting: &RoundaboutSimSetting) {
        (**self).init(car, setting);
    }
    fn observe_any(&mut self, states: &mut dyn Any) {
        (**self).observe_any(states);
    }
    fn drive(&self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) -> Action {
        (**self).drive(car, ts, setting)
    }
    fn update(&mut self, car: &Car, ts: f32, setting: &RoundaboutSimSetting) {
        (**self).update(car, ts, setting);
    }
}

pub struct DriverFactory {}

impl DriverFactory {
    fn make_shortest_dist_driver_boxed() -> Box<dyn Driver> {
        Box::new(ShortestDistDriver::new())
    }
    fn make_shortest_time_driver_boxed() -> Box<dyn Driver> {
        Box::new(ShortestTimeDriver::new())
    }
    fn make_adaptive_flow_driver_boxed() -> Box<dyn Driver> {
        Box::new(AdaptiveFlowDriver::new())
    }
    fn make_express_flow_driver_boxed() -> Box<dyn Driver> {
        Box::new(ExpressFlowDriver::new())
    }
    fn make_local_aware_driver_boxed() -> Box<dyn Driver> {
        Box::new(LocalAwareDriver::new())
    }
    fn make_default_driver_boxed() -> Box<dyn Driver> {
        DriverFactory::make_shortest_dist_driver_boxed()
    }
    pub fn make_boxed_from_json(jobj: &JsonValue) -> Box<dyn Driver> {
        match jobj.as_str() {
            Some("ShortestDist") => DriverFactory::make_shortest_dist_driver_boxed(),
            Some("ShortestTime") => DriverFactory::make_shortest_time_driver_boxed(),
            Some("AdaptiveFlow") => DriverFactory::make_adaptive_flow_driver_boxed(),
            Some("ExpressFlow") => DriverFactory::make_express_flow_driver_boxed(),
            Some("LocalAware") => DriverFactory::make_local_aware_driver_boxed(),
            _ => DriverFactory::make_default_driver_boxed(),
        }
    }
}
