mod acc;
mod lmu;
mod shared_memory;

pub use acc::AccBackend;
pub use lmu::LmuBackend;

use anyhow::Result;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TelemetrySnapshot {
    pub delta_seconds: f32,
    pub steering_torque_nm: f32,
    pub speed_mps: f32,
    pub steering_angle: f32,
    pub steering_angle_max: f32,
    pub session_time: f64,
    pub is_on_track: bool,
}

pub trait SimBackend {
    fn connect(&mut self) -> Result<()>;
    fn poll(&mut self) -> Option<TelemetrySnapshot>;
    fn is_connected(&self) -> bool;
}
