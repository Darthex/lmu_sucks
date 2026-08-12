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
const VEHICLE_STEERING_OFFSET: usize = 404;
const VEHICLE_STEERING_SHAFT_TORQUE_OFFSET: usize = 452;
const VEHICLE_PHYSICAL_STEERING_WHEEL_RANGE_OFFSET: usize = 692;

pub struct LmuBackend {
    view: Option<SharedMemoryView>,
    connected: bool,
    last_session_time: Option<f64>,
    last_session_time_change: Instant,
}

impl LmuBackend {
    pub fn new() -> Self {
        Self {
            view: None,
            connected: false,
            last_session_time: None,
            last_session_time_change: Instant::now(),
        }
    }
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

        let parking_fade =
            ((speed_mps - PARKING_TORQUE_START_SPEED) / (PARKING_TORQUE_FULL_SPEED - PARKING_TORQUE_START_SPEED)).clamp(0.0, 1.0);
        steering_torque_nm *= parking_fade;

        Some(TelemetrySnapshot {
            delta_seconds,
            steering_torque_nm,
            speed_mps,
            steering_angle,
            steering_angle_max,
            session_time,
            is_on_track: true,
        })
    }

    fn is_connected(&self) -> bool {
        self.connected
    }
}
