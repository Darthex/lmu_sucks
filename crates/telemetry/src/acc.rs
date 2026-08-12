use std::time::Instant;

use crate::shared_memory::SharedMemoryView;
use crate::{SimBackend, TelemetrySnapshot};

const PHYSICS_MAP_NAME: &str = "Local\\acpmf_physics";
const GRAPHICS_MAP_NAME: &str = "Local\\acpmf_graphics";

const AC_LIVE: i32 = 2;

#[repr(C, packed(4))]
#[derive(Clone, Copy)]
struct AccPhysics {
    packet_id: i32,
    gas: f32,
    brake: f32,
    fuel: f32,
    gear: i32,
    rpm: i32,
    steer_angle: f32,
    speed_kmh: f32,
    velocity: [f32; 3],
    acc_g: [f32; 3],
    wheel_slip: [f32; 4],
    wheel_load: [f32; 4],
    wheels_pressure: [f32; 4],
    wheel_angular_speed: [f32; 4],
    tyre_wear: [f32; 4],
    tyre_dirty_level: [f32; 4],
    tyre_core_temperature: [f32; 4],
    camber_rad: [f32; 4],
    suspension_travel: [f32; 4],
    drs: f32,
    tc: f32,
    heading: f32,
    pitch: f32,
    roll: f32,
    cg_height: f32,
    car_damage: [f32; 5],
    number_of_tyres_out: i32,
    pit_limiter_on: i32,
    abs: f32,
    kers_charge: f32,
    kers_input: f32,
    auto_shifter_on: i32,
    ride_height: [f32; 2],
    turbo_boost: f32,
    ballast: f32,
    air_density: f32,
    air_temp: f32,
    road_temp: f32,
    local_angular_vel: [f32; 3],
    final_ff: f32,
}

#[repr(C, packed(4))]
#[derive(Clone, Copy)]
struct AccGraphicsHeader {
    #[allow(dead_code)]
    packet_id: i32,
    status: i32,
}

pub struct AccBackend {
    physics: Option<SharedMemoryView>,
    graphics: Option<SharedMemoryView>,
    connected: bool,
    last_poll: Option<Instant>,
    started_at: Option<Instant>,
}

impl AccBackend {
    pub fn new() -> Self {
        Self {
            physics: None,
            graphics: None,
            connected: false,
            last_poll: None,
            started_at: None,
        }
    }
}

impl Default for AccBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl SimBackend for AccBackend {
    fn connect(&mut self) -> anyhow::Result<()> {
        Ok(())
    }

    fn poll(&mut self) -> Option<TelemetrySnapshot> {
        if self.physics.is_none() {
            match SharedMemoryView::open(PHYSICS_MAP_NAME) {
                Ok(view) => self.physics = Some(view),
                Err(error) => {
                    tracing::debug!(%error, "ACC physics shared memory not available");
                    self.connected = false;
                    return None;
                }
            }
        }

        if self.graphics.is_none() {
            match SharedMemoryView::open(GRAPHICS_MAP_NAME) {
                Ok(view) => self.graphics = Some(view),
                Err(error) => {
                    tracing::debug!(%error, "ACC graphics shared memory not available");
                    self.connected = false;
                    return None;
                }
            }
        }

        // SAFETY: struct layout ported field-for-field from the official ACC
        // shared-memory header (see docs/ARCHITECTURE.md); the mapped sections
        // are created by ACC itself and are always at least this large once open.
        let physics: AccPhysics = unsafe { self.physics.as_ref().unwrap().read() };
        let graphics: AccGraphicsHeader = unsafe { self.graphics.as_ref().unwrap().read() };

        self.connected = true;
        let started_at = *self.started_at.get_or_insert_with(Instant::now);

        let now = Instant::now();
        let delta_seconds = self
            .last_poll
            .map(|previous| now.duration_since(previous).as_secs_f32())
            .unwrap_or(1.0 / 60.0);
        self.last_poll = Some(now);

        if graphics.status != AC_LIVE {
            return None;
        }

        Some(TelemetrySnapshot {
            delta_seconds,
            steering_torque_nm: physics.final_ff,
            speed_mps: physics.speed_kmh / 3.6,
            steering_angle: physics.steer_angle,
            steering_angle_max: 0.0,
            session_time: started_at.elapsed().as_secs_f64(),
            is_on_track: true,
        })
    }

    fn is_connected(&self) -> bool {
        self.connected
    }
}
