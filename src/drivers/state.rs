use crate::common::Action;
use num_complex::Complex;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NeighborRelation {
    Front,
    Behind,
}

#[derive(Debug, Clone, Copy)]
pub struct LocalState {
    pub lane: usize,
    pub pos: Complex<f32>,
    pub vel: f32,
    pub last_action: Action,
    pub relation: NeighborRelation,
}
