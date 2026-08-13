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
    performance_meter: f32,
    engine_brake: i32,
    ers_recovery_level: i32,
    ers_power_level: i32,
    ers_heat_charging: i32,
    ers_is_charging: i32,
    kers_current_kj: f32,
    drs_available: i32,
    drs_enabled: i32,
    brake_temp: [f32; 4],
    clutch: f32,
    tyre_temp_i: [f32; 4],
    tyre_temp_m: [f32; 4],
    tyre_temp_o: [f32; 4],
    is_ai_controlled: i32,
    tyre_contact_point: [[f32; 3]; 4],
    tyre_contact_normal: [[f32; 3]; 4],
    tyre_contact_heading: [[f32; 3]; 4],
    brake_bias: f32,
    local_velocity: [f32; 3],
    p2p_activations: i32,
    p2p_status: i32,
    current_max_rpm: i32,
    mz: [f32; 4],
    fx: [f32; 4],
    fy: [f32; 4],
    slip_ratio: [f32; 4],
    slip_angle: [f32; 4],
    tc_in_action: i32,
    abs_in_action: i32,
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
    last_suspension_travel: [f32; 4],
    last_suspension_travel_valid: bool,
}

impl AccBackend {
    pub fn new() -> Self {
        Self {
            physics: None,
            graphics: None,
            connected: false,
            last_poll: None,
            started_at: None,
            last_suspension_travel: [0.0; 4],
            last_suspension_travel_valid: false,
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

        // ACC's local frame is right-handed Y-up (X=right/lateral, Y=up,
        // Z=forward), matching the LMU backend's velocity_x=forward /
        // velocity_y=lateral convention.
        let velocity_x = physics.local_velocity[2];
        let velocity_y = physics.local_velocity[0];

        // Assumed yaw axis (index 1, matching a Y-up local frame's vertical
        // rotation axis) — not independently confirmed against a live ACC
        // session yet.
        let yaw_rate = physics.local_angular_vel[1];

        let mut shock_velocities = [0.0f32; 4];
        for (i, velocity) in shock_velocities.iter_mut().enumerate() {
            if self.last_suspension_travel_valid && delta_seconds > 0.0 {
                *velocity = (physics.suspension_travel[i] - self.last_suspension_travel[i]) / delta_seconds;
            }
            self.last_suspension_travel[i] = physics.suspension_travel[i];
        }
        self.last_suspension_travel_valid = true;
        let [lf, rf, lr, rr] = shock_velocities;

        Some(TelemetrySnapshot {
            delta_seconds,
            steering_torque_nm: physics.final_ff,
            speed_mps: physics.speed_kmh / 3.6,
            velocity_x,
            velocity_y,
            steering_angle: physics.steer_angle,
            steering_angle_max: 0.0,
            session_time: started_at.elapsed().as_secs_f64(),
            is_on_track: true,
            long_accel_mps2: physics.acc_g[2] * 9.80665,
            lat_accel_mps2: physics.acc_g[0] * 9.80665,
            vert_accel_mps2: physics.acc_g[1] * 9.80665,
            yaw_rate,
            abs_active: physics.abs_in_action != 0,
            gear: physics.gear,
            cf_shock_velocity: (lf + rf) * 0.5,
            cr_shock_velocity: (lr + rr) * 0.5,
            lf_shock_velocity: lf,
            lr_shock_velocity: lr,
            rf_shock_velocity: rf,
            rr_shock_velocity: rr,
        })
    }

    fn is_connected(&self) -> bool {
        self.connected
    }
}
