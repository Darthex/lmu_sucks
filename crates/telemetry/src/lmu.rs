use std::time::{Duration, Instant};

use crate::shared_memory::SharedMemoryView;
use crate::{SimBackend, TelemetrySnapshot};

const SHARED_MEMORY_MAP_NAME: &str = "LMU_Data";

const STALL_GRACE_PERIOD: Duration = Duration::from_millis(500);

const STEERING_TORQUE_SCALE: f32 = 0.9;
const PARKING_TORQUE_START_SPEED: f32 = 0.5;
const PARKING_TORQUE_FULL_SPEED: f32 = 3.0;

const TELEMETRY_OFFSET: usize = 128464;
const TELEMETRY_PLAYER_VEHICLE_INDEX_OFFSET: usize = TELEMETRY_OFFSET + 1;
const TELEMETRY_PLAYER_HAS_VEHICLE_OFFSET: usize = TELEMETRY_OFFSET + 2;
const TELEMETRY_VEHICLE_ARRAY_OFFSET: usize = TELEMETRY_OFFSET + 4;
const TELEMETRY_VEHICLE_SIZE: usize = 1888;
const MAX_VEHICLE_INDEX: u8 = 104;

const VEHICLE_DELTA_TIME_OFFSET: usize = 4;
const VEHICLE_ELAPSED_TIME_OFFSET: usize = 12;
const VEHICLE_LOCAL_VELOCITY_OFFSET: usize = 184;
const VEHICLE_LOCAL_ACCELERATION_OFFSET: usize = 208;
const VEHICLE_LOCAL_ROTATION_Y_OFFSET: usize = 304 + 8;
const VEHICLE_GEAR_OFFSET: usize = 352;
const VEHICLE_STEERING_OFFSET: usize = 404;
const VEHICLE_STEERING_SHAFT_TORQUE_OFFSET: usize = 452;
const VEHICLE_PHYSICAL_STEERING_WHEEL_RANGE_OFFSET: usize = 692;
const VEHICLE_ABS_ACTIVE_OFFSET: usize = 746;
const VEHICLE_WHEEL_ARRAY_OFFSET: usize = 848;
const VEHICLE_WHEEL_SIZE: usize = 260;

const WHEEL_SUSPENSION_DEFLECTION_OFFSET: usize = 0;

pub struct LmuBackend {
    view: Option<SharedMemoryView>,
    connected: bool,
    last_session_time: Option<f64>,
    last_session_time_change: Instant,
    last_wheel_suspension_deflections: [f32; 4],
    last_wheel_suspension_deflections_valid: bool,
}

impl LmuBackend {
    pub fn new() -> Self {
        Self {
            view: None,
            connected: false,
            last_session_time: None,
            last_session_time_change: Instant::now(),
            last_wheel_suspension_deflections: [0.0; 4],
            last_wheel_suspension_deflections_valid: false,
        }
    }

}

/// Reads and differentiates suspension deflection for all 4 corners (wheel
/// index convention: 0=LF, 1=RF, 2=LR, 3=RR, matching the original app's
/// `ReadWheelStates`). Returns raw per-corner shock velocities; callers
/// derive axle averages themselves. A free function (not a `&mut self`
/// method) so the caller can hold `view` (borrowed from `self.view`)
/// alongside these `&mut` state fields without a borrow conflict.
fn read_corner_shock_velocities(
    view: &SharedMemoryView,
    vehicle_offset: usize,
    delta_seconds: f32,
    last_deflections: &mut [f32; 4],
    last_valid: &mut bool,
) -> [f32; 4] {
    let mut velocities = [0.0f32; 4];

    for (wheel_index, velocity) in velocities.iter_mut().enumerate() {
        let wheel_offset = vehicle_offset + VEHICLE_WHEEL_ARRAY_OFFSET + wheel_index * VEHICLE_WHEEL_SIZE;
        // SAFETY: offset ported from the original C# backend's verified
        // offset table (see docs/ARCHITECTURE.md).
        let deflection = unsafe { view.read_at::<f64>(wheel_offset + WHEEL_SUSPENSION_DEFLECTION_OFFSET) } as f32;

        if *last_valid && delta_seconds > 0.0 {
            *velocity = (deflection - last_deflections[wheel_index]) / delta_seconds;
        }

        last_deflections[wheel_index] = deflection;
    }

    *last_valid = true;

    velocities
}

impl Default for LmuBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl SimBackend for LmuBackend {
    fn connect(&mut self) -> anyhow::Result<()> {
        Ok(())
    }

    fn is_connected(&self) -> bool {
        self.connected
    }

    fn poll(&mut self) -> Option<TelemetrySnapshot> {
        if self.view.is_none() {
            match SharedMemoryView::open(SHARED_MEMORY_MAP_NAME) {
                Ok(view) => self.view = Some(view),
                Err(error) => {
                    tracing::debug!(%error, "LMU shared memory not available");
                    self.connected = false;
                    return None;
                }
            }
        }

        let view = self.view.as_ref().unwrap();

        // SAFETY: offsets ported from the original C# backend's verified
        // offset table (see docs/ARCHITECTURE.md); `LMU_Data` is created by
        // LMU itself and is always at least this large once the section exists.
        let has_vehicle: u8 = unsafe { view.read_at(TELEMETRY_PLAYER_HAS_VEHICLE_OFFSET) };
        self.connected = true;

        if has_vehicle == 0 {
            return None;
        }

        let player_index: u8 = unsafe { view.read_at(TELEMETRY_PLAYER_VEHICLE_INDEX_OFFSET) };
        if player_index >= MAX_VEHICLE_INDEX {
            return None;
        }

        let vehicle_offset = TELEMETRY_VEHICLE_ARRAY_OFFSET + (player_index as usize) * TELEMETRY_VEHICLE_SIZE;

        let mut delta_seconds = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_DELTA_TIME_OFFSET) } as f32;
        if delta_seconds <= 0.0 {
            delta_seconds = 1.0 / 400.0;
        }

        let session_time: f64 = unsafe { view.read_at(vehicle_offset + VEHICLE_ELAPSED_TIME_OFFSET) };

        let now = Instant::now();
        match self.last_session_time {
            Some(previous) if (session_time - previous).abs() < 0.0001 => {
                if now.duration_since(self.last_session_time_change) > STALL_GRACE_PERIOD {
                    return None;
                }
            }
            _ => {
                self.last_session_time = Some(session_time);
                self.last_session_time_change = now;
            }
        }

        let steering_input = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_STEERING_OFFSET) } as f32;

        let raw_shaft_torque = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_STEERING_SHAFT_TORQUE_OFFSET) } as f32;
        let mut steering_torque_nm = -raw_shaft_torque * STEERING_TORQUE_SCALE;

        let physical_range: f32 = unsafe { view.read_at(vehicle_offset + VEHICLE_PHYSICAL_STEERING_WHEEL_RANGE_OFFSET) };
        let steering_angle_max = if physical_range > 0.0 {
            physical_range * std::f32::consts::PI / 180.0
        } else {
            std::f32::consts::PI * 2.5
        };
        let steering_angle = steering_input * steering_angle_max * 0.5;

        let local_velocity_x = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_LOCAL_VELOCITY_OFFSET) } as f32;
        let local_velocity_z = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_LOCAL_VELOCITY_OFFSET + 16) } as f32;
        let velocity_x = -local_velocity_z;
        let velocity_y = -local_velocity_x;
        let speed_mps = (velocity_x * velocity_x + velocity_y * velocity_y).sqrt();

        let local_accel_x = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_LOCAL_ACCELERATION_OFFSET) } as f32;
        let local_accel_y = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_LOCAL_ACCELERATION_OFFSET + 8) } as f32;
        let local_accel_z = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_LOCAL_ACCELERATION_OFFSET + 16) } as f32;
        let long_accel_mps2 = -local_accel_z;
        let lat_accel_mps2 = -local_accel_x;
        let vert_accel_mps2 = local_accel_y;

        let yaw_rate = unsafe { view.read_at::<f64>(vehicle_offset + VEHICLE_LOCAL_ROTATION_Y_OFFSET) } as f32;

        let gear: i32 = unsafe { view.read_at(vehicle_offset + VEHICLE_GEAR_OFFSET) };
        let abs_active: u8 = unsafe { view.read_at(vehicle_offset + VEHICLE_ABS_ACTIVE_OFFSET) };

        let [lf, rf, lr, rr] = read_corner_shock_velocities(
            view,
            vehicle_offset,
            delta_seconds,
            &mut self.last_wheel_suspension_deflections,
            &mut self.last_wheel_suspension_deflections_valid,
        );
        let cf_shock_velocity = (lf + rf) * 0.5;
        let cr_shock_velocity = (lr + rr) * 0.5;

        let parking_fade =
            ((speed_mps - PARKING_TORQUE_START_SPEED) / (PARKING_TORQUE_FULL_SPEED - PARKING_TORQUE_START_SPEED)).clamp(0.0, 1.0);
        steering_torque_nm *= parking_fade;

        Some(TelemetrySnapshot {
            delta_seconds,
            steering_torque_nm,
            speed_mps,
            velocity_x,
            velocity_y,
            steering_angle,
            steering_angle_max,
            session_time,
            is_on_track: true,
            long_accel_mps2,
            lat_accel_mps2,
            vert_accel_mps2,
            yaw_rate,
            abs_active: abs_active != 0,
            gear,
            cf_shock_velocity,
            cr_shock_velocity,
            lf_shock_velocity: lf,
            lr_shock_velocity: lr,
            rf_shock_velocity: rf,
            rr_shock_velocity: rr,
        })
    }
}
