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
    pub velocity_x: f32,
    pub velocity_y: f32,
    pub steering_angle: f32,
    pub steering_angle_max: f32,
    pub session_time: f64,
    pub is_on_track: bool,
    pub long_accel_mps2: f32,
    pub lat_accel_mps2: f32,
    pub vert_accel_mps2: f32,
    pub yaw_rate: f32,
    pub abs_active: bool,
    pub gear: i32,
    pub cf_shock_velocity: f32,
    pub cr_shock_velocity: f32,
    pub lf_shock_velocity: f32,
    pub lr_shock_velocity: f32,
    pub rf_shock_velocity: f32,
    pub rr_shock_velocity: f32,
}

pub trait SimBackend {
    fn connect(&mut self) -> Result<()>;
    fn poll(&mut self) -> Option<TelemetrySnapshot>;
    fn is_connected(&self) -> bool;
}
