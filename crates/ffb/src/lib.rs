mod history;
mod peak_tracker;
mod steering_effects;

pub use config::{FfbAlgorithm, FfbConfig, SeatOfPantsAlgorithm, SteeringEffectsConfig};
pub use history::TorqueHistory;
pub use peak_tracker::PeakTorqueTracker;
pub use steering_effects::{compute_steering_effects, SteeringEffects, SteeringEffectsInput};

#[derive(Debug, Clone, Copy, Default)]
pub struct FfbState {
    previous_raw: f32,
    running_boosted: f32,
    previous_gear: Option<i32>,
    gear_change_vibrate_timer_s: f32,
    crash_protection_timer_s: f32,
    curb_protection_timer_s: f32,
    elapsed_s: f32,
    straight_line_stability_alternation_timer_s: f32,
    straight_line_stability_alternation_count: i32,
    straight_line_stability_latch_timer_s: f32,
    straight_line_stability_last_velocity_sign: i32,
    straight_line_stability_filtered_torque: f32,
}

impl FfbState {
    pub fn new() -> Self {
        Self::default()
    }
}

/// Everything [`apply_force_layers`] needs beyond the base torque and config
/// — the parts of a [`telemetry::TelemetrySnapshot`] and
/// [`SteeringEffects`] the wheel-independent force layers consume.
/// (`ffb` doesn't depend on `telemetry` directly — see the module docs —
/// so this takes plain scalars rather than the snapshot type itself.)
pub struct ForceLayersInput {
    pub dt_seconds: f32,
    pub speed_mps: f32,
    pub gear: i32,
    pub abs_active: bool,
    pub long_accel_mps2: f32,
    pub lat_accel_mps2: f32,
    pub yaw_rate_rad_s: f32,
    pub velocity_y: f32,
    /// Max absolute shock velocity across all 6 corners/axles (LF/RF/LR/RR + CF/CR).
    pub max_shock_velocity: f32,
    pub steering_effects: SteeringEffects,
    pub steering_angle_rad: f32,
    pub steering_angle_max_rad: f32,
    pub is_on_track: bool,
    /// Gates the LMU-only straight-line-stability damper.
    pub is_lmu: bool,
    /// Wheel axis position, -1.0..1.0 (from [`wheel_io::WheelDevice::poll_axis`]).
    pub wheel_position: f32,
    /// Wheel axis velocity, in the same normalized units/sec (finite
    /// difference of consecutive `wheel_position` readings — computed by
    /// the caller, not this crate; see module docs).
    pub wheel_velocity: f32,
}

const G: f32 = 9.80665;
const PARKED_SPEED_THRESHOLD_MPS: f32 = 2.2352; // 5 mph
const CRASH_PROTECTION_RECOVERY_S: f32 = 1.0;
const VIBRATION_FREQUENCY_HZ: f32 = 20.0;

fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

/// All the force layers beyond the main algorithm, applied to the already-
/// shaped output of [`compute_torque`] in the original app's actual order:
/// constant-force effects (understeer/oversteer/seat-of-pants, fade-toward-
/// zero only — a simplified port of the original's selectable direction
/// modes) → crash protection → curb protection → parked-strength scale →
/// soft lock → friction → straight-line stability (LMU only) → parked
/// friction → wheel centering → vibration (gear-change, ABS, understeer/
/// oversteer/seat-of-pants), added last and unclamped, matching the
/// original.
///
/// The straight-line-stability block is a close line-for-line port of the
/// original's latch/alternation state machine (`RacingWheel.cs`) — it's
/// tightly coupled (many interacting saturate/lerp/max terms plus five
/// pieces of persistent state), so it was translated directly from the
/// original source rather than re-derived, to minimize the chance of a
/// subtle behavioral drift producing unexpected oscillation on real
/// hardware.
///
/// Curb protection here is a flat post-multiply rather than the original's
/// mechanism (which dampens the main algorithm's detail/boost parameters
/// mid-computation) — a deliberate simplification that achieves the same
/// goal (less force during a curb strike) with much less coupling to the
/// algorithm stage.
///
/// Understeer/oversteer/seat-of-pants vibration uses a single fixed-
/// frequency sine wave rather than the original's selectable
/// sine/square/triangle/sawtooth patterns and dual min/max frequencies —
/// another deliberate scope trim.
pub fn apply_force_layers(
    base_output: f32,
    input: &ForceLayersInput,
    cfg: &FfbConfig,
    steering_cfg: &SteeringEffectsConfig,
    state: &mut FfbState,
) -> f32 {
    let mut output = base_output;
    state.elapsed_s += input.dt_seconds;

    let understeer_magnitude = (steering_cfg.understeer_wheel_constant_force_strength * input.steering_effects.understeer).clamp(0.0, 1.0);
    output = lerp(output, 0.0, understeer_magnitude);

    let oversteer_magnitude = (steering_cfg.oversteer_wheel_constant_force_strength * input.steering_effects.oversteer).clamp(0.0, 1.0);
    output = lerp(output, 0.0, oversteer_magnitude);

    let seat_of_pants_magnitude =
        (steering_cfg.seat_of_pants_wheel_constant_force_strength * input.steering_effects.seat_of_pants.abs()).clamp(0.0, 1.0);
    output = lerp(output, 0.0, seat_of_pants_magnitude);

    let long_accel_g = (input.long_accel_mps2 / G).abs();
    let lat_accel_g = (input.lat_accel_mps2 / G).abs();
    let crash_triggered = cfg.crash_protection_duration_s > 0.0
        && cfg.crash_protection_force_reduction > 0.0
        && ((cfg.crash_protection_longitudinal_g_threshold < 20.0 && long_accel_g >= cfg.crash_protection_longitudinal_g_threshold as f32)
            || (cfg.crash_protection_lateral_g_threshold < 20.0 && lat_accel_g >= cfg.crash_protection_lateral_g_threshold as f32));
    if crash_triggered {
        state.crash_protection_timer_s = cfg.crash_protection_duration_s as f32 + CRASH_PROTECTION_RECOVERY_S;
    }
    if state.crash_protection_timer_s > 0.0 {
        let recovery_factor = state.crash_protection_timer_s.min(CRASH_PROTECTION_RECOVERY_S) / CRASH_PROTECTION_RECOVERY_S;
        output *= 1.0 - (cfg.crash_protection_force_reduction as f32) * recovery_factor;
        state.crash_protection_timer_s = (state.crash_protection_timer_s - input.dt_seconds).max(0.0);
    }

    let curb_triggered = cfg.curb_protection_duration_s > 0.0
        && cfg.curb_protection_force_reduction > 0.0
        && cfg.curb_protection_shock_velocity_threshold > 0.0
        && input.max_shock_velocity.abs() >= cfg.curb_protection_shock_velocity_threshold as f32;
    if curb_triggered {
        state.curb_protection_timer_s = cfg.curb_protection_duration_s as f32;
    }
    if state.curb_protection_timer_s > 0.0 {
        output *= 1.0 - cfg.curb_protection_force_reduction as f32;
        state.curb_protection_timer_s = (state.curb_protection_timer_s - input.dt_seconds).max(0.0);
    }

    let parked_factor = (1.0 - input.speed_mps / PARKED_SPEED_THRESHOLD_MPS).clamp(0.0, 1.0);
    output *= lerp(1.0, cfg.parked_strength as f32, parked_factor);

    if cfg.soft_lock_strength > 0.0 && input.steering_angle_max_rad > 0.0 {
        let delta_to_max = input.steering_angle_max_rad * 0.5 - input.steering_angle_rad.abs();
        if delta_to_max < 0.0 {
            let sign = input.steering_angle_rad.signum();
            let strength = cfg.soft_lock_strength as f32;
            output += sign * delta_to_max * 2.0 * strength;
            if input.wheel_velocity.signum() != sign {
                output += input.wheel_velocity * strength;
            }
        }
    }

    output += lerp(input.wheel_velocity * cfg.friction as f32, 0.0, parked_factor);

    if input.is_lmu && cfg.straight_line_stability > 0.0 && input.is_on_track {
        let strength = cfg.straight_line_stability as f32;

        let speed_factor = ((input.speed_mps - 12.0) / 18.0).clamp(0.0, 1.0);
        let lateral_accel_factor = 1.0 - (input.lat_accel_mps2.abs() / (G * 0.35)).clamp(0.0, 1.0);
        let yaw_rate_factor = 1.0 - (input.yaw_rate_rad_s.abs() / 0.35).clamp(0.0, 1.0);
        let lateral_velocity_factor = 1.0 - (input.velocity_y.abs() / 1.5).clamp(0.0, 1.0);
        let straight_driving_factor = speed_factor * lateral_accel_factor * yaw_rate_factor * lateral_velocity_factor;
        let high_speed_oscillation_factor = speed_factor
            * (1.0 - (input.lat_accel_mps2.abs() / (G * 0.8)).clamp(0.0, 1.0))
            * (1.0 - (input.yaw_rate_rad_s.abs() / 0.45).clamp(0.0, 1.0))
            * (1.0 - (input.velocity_y.abs() / 0.9).clamp(0.0, 1.0));

        let angle_abs = input.steering_angle_rad.abs();
        let center_angle_range = (0.5f32).max(input.steering_angle_max_rad * 0.06);
        let capture_angle_range = (center_angle_range * 2.5).max(input.steering_angle_max_rad * 0.15);
        let wide_capture_angle_range = (capture_angle_range * 2.75).max(input.steering_angle_max_rad * 0.45);
        let center_factor = 1.0 - (angle_abs / center_angle_range).clamp(0.0, 1.0);
        let capture_factor = 1.0 - (angle_abs / capture_angle_range).clamp(0.0, 1.0);
        let wide_capture_factor = 1.0 - (angle_abs / wide_capture_angle_range).clamp(0.0, 1.0);

        let wheel_velocity = input.wheel_velocity;
        let wheel_velocity_abs = wheel_velocity.abs();
        let current_velocity_sign: i32 = if wheel_velocity_abs > 0.02 {
            if wheel_velocity > 0.0 { 1 } else { -1 }
        } else {
            0
        };
        let oscillation_velocity_factor = ((wheel_velocity_abs - 0.08) / 0.4).clamp(0.0, 1.0);
        let oscillation_angle_factor = ((angle_abs - center_angle_range * 0.8) / (capture_angle_range * 1.2).max(0.25)).clamp(0.0, 1.0);
        let oscillation_persistence_factor = oscillation_velocity_factor.max(oscillation_angle_factor);

        let dt_ms = input.dt_seconds * 1000.0;

        if state.straight_line_stability_alternation_timer_s > 0.0 {
            state.straight_line_stability_alternation_timer_s = (state.straight_line_stability_alternation_timer_s - dt_ms).max(0.0);
            if state.straight_line_stability_alternation_timer_s <= 0.0 {
                state.straight_line_stability_alternation_count = 0;
            }
        }

        if state.straight_line_stability_latch_timer_s > 0.0 {
            state.straight_line_stability_latch_timer_s = (state.straight_line_stability_latch_timer_s - dt_ms).max(0.0);
        }

        if straight_driving_factor > 0.35 && capture_factor > 0.0 && wheel_velocity_abs > 0.02 {
            if current_velocity_sign != 0
                && state.straight_line_stability_last_velocity_sign != 0
                && current_velocity_sign != state.straight_line_stability_last_velocity_sign
            {
                state.straight_line_stability_alternation_count += 1;
                state.straight_line_stability_alternation_timer_s = 250.0;
                if state.straight_line_stability_alternation_count >= 2 {
                    state.straight_line_stability_latch_timer_s = 700.0;
                }
            }
            if current_velocity_sign != 0 {
                state.straight_line_stability_last_velocity_sign = current_velocity_sign;
            }
        } else if wheel_velocity_abs < 0.01 {
            state.straight_line_stability_last_velocity_sign = 0;
        }

        if high_speed_oscillation_factor > 0.35 && wide_capture_factor > 0.0 && wheel_velocity_abs > 0.55 {
            state.straight_line_stability_latch_timer_s = state.straight_line_stability_latch_timer_s.max(900.0);
        }

        if state.straight_line_stability_latch_timer_s > 0.0
            && speed_factor > 0.3
            && oscillation_persistence_factor > 0.15
            && straight_driving_factor.max(high_speed_oscillation_factor) > 0.08
        {
            state.straight_line_stability_latch_timer_s = state
                .straight_line_stability_latch_timer_s
                .max(lerp(400.0, 1000.0, oscillation_persistence_factor));
        }

        let base_factor = straight_driving_factor * center_factor;
        let mut latched_factor = 0.0f32;

        if state.straight_line_stability_latch_timer_s > 0.0 {
            let latch_fade = (state.straight_line_stability_latch_timer_s / 1000.0).clamp(0.0, 1.0);
            let recovery_driving_factor = high_speed_oscillation_factor.max(speed_factor * (0.25 + 0.55 * oscillation_persistence_factor));
            let recovery_capture_factor = wide_capture_factor.max(0.2 + oscillation_angle_factor * 0.55);
            let latched_driving_factor = straight_driving_factor.max(recovery_driving_factor);
            let latched_capture_factor = capture_factor.max(recovery_capture_factor);
            latched_factor = latched_driving_factor * latched_capture_factor * latch_fade;
        }

        let straight_line_stability_factor = base_factor.max(latched_factor);

        if straight_driving_factor.max(high_speed_oscillation_factor) > 0.0 && capture_factor.max(wide_capture_factor) > 0.0 {
            let filtered_torque_blend = lerp(
                0.08,
                0.2,
                (straight_driving_factor * capture_factor).max(high_speed_oscillation_factor * wide_capture_factor),
            );
            state.straight_line_stability_filtered_torque = lerp(state.straight_line_stability_filtered_torque, output, filtered_torque_blend);

            if state.straight_line_stability_latch_timer_s > 0.0 {
                let latch_fade = (state.straight_line_stability_latch_timer_s / 1000.0).clamp(0.0, 1.0);
                let suppression_drive_factor =
                    (straight_driving_factor * capture_factor).max(high_speed_oscillation_factor * wide_capture_factor);
                let recovery_suppression_factor = (high_speed_oscillation_factor * wide_capture_factor.max(0.3))
                    .max(speed_factor * oscillation_persistence_factor * (0.3 + 0.5 * oscillation_angle_factor));
                let suppression_drive_factor = suppression_drive_factor.max(recovery_suppression_factor);
                let oscillation_suppression_factor = (strength * suppression_drive_factor * (0.9 + 0.7 * latch_fade)).clamp(0.0, 1.0);
                output = lerp(output, state.straight_line_stability_filtered_torque, oscillation_suppression_factor);
            }
        } else {
            state.straight_line_stability_filtered_torque = output;
        }

        if straight_line_stability_factor > 0.0 {
            let latch_boost = if state.straight_line_stability_latch_timer_s > 0.0 { 1.75 } else { 1.0 };
            output += wheel_velocity * strength * latch_boost * straight_line_stability_factor;
        }
    } else {
        state.straight_line_stability_alternation_timer_s = 0.0;
        state.straight_line_stability_alternation_count = 0;
        state.straight_line_stability_latch_timer_s = 0.0;
        state.straight_line_stability_last_velocity_sign = 0;
        state.straight_line_stability_filtered_torque = 0.0;
    }

    output += lerp(0.0, input.wheel_velocity * cfg.parked_friction as f32, parked_factor);

    if input.is_on_track && cfg.wheel_centering_strength > 0.0 {
        let strength = cfg.wheel_centering_strength as f32;
        let centering_force = ((input.wheel_position.clamp(-0.25, 0.25) + input.wheel_velocity * 0.1) * strength).clamp(-1.0, 1.0);
        let racing_force = if cfg.center_while_racing { centering_force } else { 0.0 };
        let parked_force = if cfg.center_while_parked { centering_force } else { 0.0 };
        output += lerp(racing_force, parked_force, parked_factor);
    }

    let mut vibration = 0.0f32;

    if let Some(previous_gear) = state.previous_gear
        && previous_gear != input.gear
        && input.gear != 0
    {
        state.gear_change_vibrate_timer_s = 0.1;
    }
    state.previous_gear = Some(input.gear);
    if state.gear_change_vibrate_timer_s > 0.0 {
        let sine = (state.elapsed_s * std::f32::consts::TAU * 40.0).sin();
        let strength = cfg.gear_change_vibrate_strength as f32;
        vibration += if sine >= 0.0 { strength } else { -strength };
        state.gear_change_vibrate_timer_s = (state.gear_change_vibrate_timer_s - input.dt_seconds).max(0.0);
    }

    if input.abs_active && cfg.abs_vibrate_strength > 0.0 {
        let phase = (state.elapsed_s * 50.0).fract();
        vibration += (cfg.abs_vibrate_strength as f32) * (4.0 * (phase - 0.5).abs() - 1.0);
    }

    let detail_wave = (state.elapsed_s * std::f32::consts::TAU * VIBRATION_FREQUENCY_HZ).sin();
    if steering_cfg.understeer_enabled {
        vibration += steering_cfg.understeer_wheel_vibration_strength * input.steering_effects.understeer * detail_wave;
    }
    if steering_cfg.oversteer_enabled {
        vibration += steering_cfg.oversteer_wheel_vibration_strength * input.steering_effects.oversteer * detail_wave;
    }
    if steering_cfg.seat_of_pants_enabled {
        vibration += steering_cfg.seat_of_pants_wheel_vibration_strength * input.steering_effects.seat_of_pants.abs() * detail_wave;
    }

    output + vibration
}

/// `torque_500hz` is the time-interpolated sample (drives the detail-boost
/// delta); `torque_60hz` is the latest raw sample held flat between updates
/// (the value the accumulator relaxes toward). Ported from the original's
/// `DetailBoosterOn60Hz` algorithm, which genuinely consumes two
/// different-rate signals rather than one -- for LMU that's
/// `SampleLmuTorqueHistory(now)` vs `GetLatestLmuTorqueSample()`, i.e.
/// [`TorqueHistory::sample`] vs [`TorqueHistory::latest`]. Callers with only
/// one signal available (Passthrough, or sims without a torque history) can
/// pass the same value for both.
pub fn compute_torque(torque_500hz: f32, torque_60hz: f32, cfg: &FfbConfig, state: &mut FfbState) -> f32 {
    let max_force = cfg.max_force_nm() as f32;
    let normalize = |raw: f32| if max_force.is_finite() && max_force != 0.0 { raw / max_force } else { 0.0 };
    let normalized_500hz = normalize(torque_500hz);
    let normalized_60hz = normalize(torque_60hz);

    let shaped = match cfg.algorithm {
        FfbAlgorithm::Passthrough => normalized_500hz,
        FfbAlgorithm::DetailBooster => {
            let delta = normalized_500hz - state.previous_raw;
            let boosted_step = state.running_boosted + delta * (1.0 + cfg.detail_boost as f32);
            let bias = cfg.detail_boost_bias as f32;
            state.running_boosted = boosted_step + (normalized_60hz - boosted_step) * bias;
            state.previous_raw = normalized_500hz;
            state.running_boosted
        }
    };

    let curved = apply_output_curve(shaped, cfg.output_curve as f32);
    let limited = if cfg.enable_soft_limiter { soft_limiter(curved) } else { curved };
    apply_min_max(limited, cfg.output_min as f32, cfg.output_max as f32)
}

fn apply_output_curve(normalized: f32, curve: f32) -> f32 {
    if curve == 1.0 {
        return normalized;
    }
    normalized.signum() * normalized.abs().powf(curve)
}

const SOFT_LIMITER_WIDTH: f32 = 1.13333;

/// Ported from the original app's `MathZ.SoftLimiter`: below a threshold
/// (~0.897) this is a no-op; above it, magnitude eases toward (and slightly
/// past) 1.0 via a cosine-shaped knee instead of a hard clip.
fn soft_limiter(value: f32) -> f32 {
    let half_width = SOFT_LIMITER_WIDTH * 0.5;
    let width_over_pi = SOFT_LIMITER_WIDTH / std::f32::consts::PI;
    let threshold = 1.0 - 0.5 * (half_width - width_over_pi);

    let abs_value = value.abs();
    if abs_value <= threshold {
        return value;
    }

    let magnitude = 1.0
        + 0.5 * (abs_value - threshold - half_width)
        + 0.5 * width_over_pi * (std::f32::consts::PI * (abs_value - threshold + half_width) / SOFT_LIMITER_WIDTH).sin();

    magnitude.copysign(value)
}

const SILENCE_THRESHOLD: f32 = 1e-4;

fn apply_min_max(value: f32, min: f32, max: f32) -> f32 {
    if value.abs() < SILENCE_THRESHOLD {
        return 0.0;
    }
    value.signum() * value.abs().clamp(min, max)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn passthrough_config() -> FfbConfig {
        FfbConfig {
            algorithm: FfbAlgorithm::Passthrough,
            wheel_rated_torque_nm: 10.0,
            strength: 1.0,
            output_curve: 1.0,
            output_min: 0.0,
            output_max: 1.0,
            detail_boost: 0.0,
            detail_boost_bias: 0.0,
            ..FfbConfig::default_for_lmu()
        }
    }

    #[test]
    fn passthrough_normalizes_by_max_force() {
        let cfg = passthrough_config();
        let mut state = FfbState::new();
        assert_eq!(compute_torque(5.0, 5.0, &cfg, &mut state), 0.5);
        assert_eq!(compute_torque(-5.0, -5.0, &cfg, &mut state), -0.5);
    }

    #[test]
    fn passthrough_clamps_to_output_max() {
        let cfg = passthrough_config();
        let mut state = FfbState::new();
        assert_eq!(compute_torque(100.0, 100.0, &cfg, &mut state), 1.0);
        assert_eq!(compute_torque(-100.0, -100.0, &cfg, &mut state), -1.0);
    }

    #[test]
    fn output_min_floors_nonzero_signal_magnitude() {
        let mut cfg = passthrough_config();
        cfg.output_min = 0.2;
        let mut state = FfbState::new();
        assert_eq!(compute_torque(0.5, 0.5, &cfg, &mut state), 0.2);
    }

    #[test]
    fn zero_signal_stays_exactly_zero_even_with_output_min() {
        let mut cfg = passthrough_config();
        cfg.output_min = 0.2;
        let mut state = FfbState::new();
        assert_eq!(compute_torque(0.0, 0.0, &cfg, &mut state), 0.0);
    }

    #[test]
    fn near_zero_signal_is_treated_as_silence_not_floored() {
        let mut cfg = passthrough_config();
        cfg.output_min = 0.1;
        let mut state = FfbState::new();
        assert_eq!(compute_torque(0.0000003, 0.0000003, &cfg, &mut state), 0.0);
        assert_eq!(compute_torque(-0.0000003, -0.0000003, &cfg, &mut state), 0.0);
    }

    #[test]
    fn detail_booster_accumulator_fully_relaxes_to_silence_after_input_drops_to_zero() {
        let mut cfg = passthrough_config();
        cfg.algorithm = FfbAlgorithm::DetailBooster;
        cfg.detail_boost = 1.0;
        cfg.detail_boost_bias = 0.1;
        cfg.output_min = 0.1;
        let mut state = FfbState::new();

        for _ in 0..20 {
            compute_torque(5.0, 5.0, &cfg, &mut state);
        }

        let mut last = compute_torque(0.0, 0.0, &cfg, &mut state);
        for _ in 0..500 {
            last = compute_torque(0.0, 0.0, &cfg, &mut state);
        }

        assert_eq!(last, 0.0, "accumulator should have fully relaxed to silence, not stuck at output_min");
    }

    #[test]
    fn detail_booster_amplifies_with_zero_bias() {
        let mut cfg = passthrough_config();
        cfg.algorithm = FfbAlgorithm::DetailBooster;
        cfg.detail_boost = 1.0;
        cfg.detail_boost_bias = 0.0;
        cfg.output_max = 10.0;
        let mut state = FfbState::new();

        let first = compute_torque(1.0, 1.0, &cfg, &mut state);
        assert!(first > 0.1, "expected first tick already boosted above raw 0.1, got {first}");

        let second = compute_torque(2.0, 2.0, &cfg, &mut state);
        assert!(second > 0.2, "expected second tick boosted above raw 0.2, got {second}");
    }

    #[test]
    fn detail_booster_bias_one_exactly_matches_raw() {
        let mut cfg = passthrough_config();
        cfg.algorithm = FfbAlgorithm::DetailBooster;
        cfg.detail_boost = 5.0;
        cfg.detail_boost_bias = 1.0;
        let mut state = FfbState::new();

        let close = |a: f32, b: f32| (a - b).abs() < 1e-6;

        assert!(close(compute_torque(1.0, 1.0, &cfg, &mut state), 0.1));
        assert!(close(compute_torque(2.0, 2.0, &cfg, &mut state), 0.2));
        assert!(close(compute_torque(-5.0, -5.0, &cfg, &mut state), -0.5));
    }

    #[test]
    fn detail_booster_lerp_target_is_the_60hz_signal_not_the_500hz_one() {
        // Ported from the original's DetailBoosterOn60Hz: the accumulator's
        // delta comes from the 500Hz (interpolated) signal, but it relaxes
        // toward the 60Hz (latest-raw) signal specifically -- they're not
        // interchangeable. At bias=1.0 the lerp fully snaps to the target
        // each tick, so output should track torque_60hz exactly and ignore
        // torque_500hz entirely once it's warmed the delta term.
        let mut cfg = passthrough_config();
        cfg.algorithm = FfbAlgorithm::DetailBooster;
        cfg.detail_boost = 5.0;
        cfg.detail_boost_bias = 1.0;
        let mut state = FfbState::new();

        let close = |a: f32, b: f32| (a - b).abs() < 1e-6;

        // torque_500hz=1.0, torque_60hz=3.0 -> output should track the 60Hz
        // value (0.3), not the 500Hz value (0.1) and not their average.
        let out = compute_torque(1.0, 3.0, &cfg, &mut state);
        assert!(close(out, 0.3), "expected output to track torque_60hz (0.3), got {out}");
    }

    #[test]
    fn output_curve_below_one_sharpens_small_inputs() {
        let mut cfg = passthrough_config();
        cfg.output_curve = 0.5;
        cfg.output_min = 0.0;
        let mut state = FfbState::new();
        let out = compute_torque(2.5, 2.5, &cfg, &mut state);
        assert!((out - 0.5).abs() < 1e-6, "expected ~0.5, got {out}");
    }

    #[test]
    fn negative_signal_preserves_sign_through_curve_and_clamp() {
        let mut cfg = passthrough_config();
        cfg.output_curve = 0.5;
        let mut state = FfbState::new();
        let out = compute_torque(-2.5, -2.5, &cfg, &mut state);
        assert!(out < 0.0, "expected negative output, got {out}");
    }

    #[test]
    fn soft_limiter_disabled_by_default_leaves_output_hard_clamped() {
        let mut cfg = passthrough_config();
        cfg.enable_soft_limiter = false;
        let mut state = FfbState::new();
        // raw=15 / max_force=10 -> normalized 1.5, hard-clamped to 1.0 since
        // the soft limiter is off.
        assert_eq!(compute_torque(15.0, 15.0, &cfg, &mut state), 1.0);
    }

    #[test]
    fn soft_limiter_is_a_no_op_below_its_threshold() {
        let mut cfg = passthrough_config();
        cfg.enable_soft_limiter = true;
        cfg.output_max = 10.0; // don't let the hard clamp mask this
        let mut state = FfbState::new();
        // normalized = 0.5, comfortably under the ~0.897 threshold.
        assert_eq!(compute_torque(5.0, 5.0, &cfg, &mut state), 0.5);
    }

    #[test]
    fn soft_limiter_eases_values_above_its_threshold_instead_of_clipping_flat() {
        let mut cfg = passthrough_config();
        cfg.enable_soft_limiter = true;
        cfg.output_max = 10.0;
        let mut state = FfbState::new();
        // normalized = 1.5, well above the threshold — soft limiter should
        // still move it away from a flat 1.5, but keep it finite and signed
        // correctly rather than exploding or flipping sign.
        let out = compute_torque(15.0, 15.0, &cfg, &mut state);
        assert!(out.is_finite());
        assert!(out > 0.0);
        assert_ne!(out, 1.5);
    }

    fn moving_input() -> ForceLayersInput {
        ForceLayersInput {
            dt_seconds: 0.002,
            speed_mps: 20.0,
            gear: 3,
            abs_active: false,
            long_accel_mps2: 0.0,
            lat_accel_mps2: 0.0,
            yaw_rate_rad_s: 0.0,
            velocity_y: 0.0,
            max_shock_velocity: 0.0,
            steering_effects: SteeringEffects::default(),
            steering_angle_rad: 0.0,
            steering_angle_max_rad: std::f32::consts::PI * 2.5,
            is_on_track: true,
            is_lmu: true,
            wheel_position: 0.0,
            wheel_velocity: 0.0,
        }
    }

    #[test]
    fn parked_strength_scales_output_only_below_walking_pace() {
        let mut cfg = passthrough_config();
        cfg.parked_strength = 0.5;
        let steering_cfg = SteeringEffectsConfig::default();
        let mut state = FfbState::new();

        let mut moving = moving_input();
        moving.speed_mps = 10.0; // well above the 5mph parked threshold
        assert_eq!(apply_force_layers(1.0, &moving, &cfg, &steering_cfg, &mut state), 1.0);

        let mut parked = moving_input();
        parked.speed_mps = 0.0;
        assert_eq!(apply_force_layers(1.0, &parked, &cfg, &steering_cfg, &mut state), 0.5);
    }

    #[test]
    fn crash_protection_reduces_output_when_g_force_exceeds_threshold() {
        let mut cfg = passthrough_config();
        cfg.crash_protection_duration_s = 0.5;
        cfg.crash_protection_force_reduction = 0.8;
        cfg.crash_protection_longitudinal_g_threshold = 3.0;
        let steering_cfg = SteeringEffectsConfig::default();
        let mut state = FfbState::new();

        let mut input = moving_input();
        input.long_accel_mps2 = 5.0 * G; // well past the 3G trigger

        let out = apply_force_layers(1.0, &input, &cfg, &steering_cfg, &mut state);
        assert!(out < 0.3, "expected heavily reduced output right after impact, got {out}");
    }

    #[test]
    fn crash_protection_does_not_trigger_below_threshold() {
        let mut cfg = passthrough_config();
        cfg.crash_protection_duration_s = 0.5;
        cfg.crash_protection_force_reduction = 0.8;
        cfg.crash_protection_longitudinal_g_threshold = 3.0;
        let steering_cfg = SteeringEffectsConfig::default();
        let mut state = FfbState::new();

        let mut input = moving_input();
        input.long_accel_mps2 = 0.5 * G; // well under the 3G trigger

        assert_eq!(apply_force_layers(1.0, &input, &cfg, &steering_cfg, &mut state), 1.0);
    }

    #[test]
    fn curb_protection_flatly_reduces_output_for_its_duration() {
        let mut cfg = passthrough_config();
        cfg.curb_protection_duration_s = 0.5;
        cfg.curb_protection_force_reduction = 0.6;
        cfg.curb_protection_shock_velocity_threshold = 1.0;
        let steering_cfg = SteeringEffectsConfig::default();
        let mut state = FfbState::new();

        let mut input = moving_input();
        input.max_shock_velocity = 2.0; // past the 1.0 trigger

        let out = apply_force_layers(1.0, &input, &cfg, &steering_cfg, &mut state);
        assert!((out - 0.4).abs() < 1e-5, "expected flat 40% output, got {out}");
    }

    #[test]
    fn abs_vibration_adds_nonzero_signal_only_while_active() {
        let mut cfg = passthrough_config();
        cfg.abs_vibrate_strength = 0.2;
        let steering_cfg = SteeringEffectsConfig::default();
        let mut state = FfbState::new();

        let mut inactive = moving_input();
        inactive.abs_active = false;
        assert_eq!(apply_force_layers(0.0, &inactive, &cfg, &steering_cfg, &mut state), 0.0);

        let mut active = moving_input();
        active.abs_active = true;
        let out = apply_force_layers(0.0, &active, &cfg, &steering_cfg, &mut state);
        assert_ne!(out, 0.0, "expected nonzero ABS vibration");
    }

    #[test]
    fn gear_change_triggers_a_brief_vibration_burst() {
        let mut cfg = passthrough_config();
        cfg.gear_change_vibrate_strength = 0.3;
        let steering_cfg = SteeringEffectsConfig::default();
        let mut state = FfbState::new();

        // First call just establishes the initial gear, no change yet.
        let first = moving_input();
        assert_eq!(apply_force_layers(0.0, &first, &cfg, &steering_cfg, &mut state), 0.0);

        // Shifting to a different nonzero gear should trigger vibration.
        let mut shifted = moving_input();
        shifted.gear = 4;
        let out = apply_force_layers(0.0, &shifted, &cfg, &steering_cfg, &mut state);
        assert_ne!(out, 0.0, "expected nonzero gear-change vibration, got {out}");
    }

    #[test]
    fn understeer_constant_force_fades_output_toward_zero() {
        let cfg = passthrough_config();
        let mut steering_cfg = SteeringEffectsConfig::default();
        steering_cfg.understeer_wheel_constant_force_strength = 1.0;
        let mut state = FfbState::new();

        let mut input = moving_input();
        input.steering_effects.understeer = 1.0;

        assert_eq!(apply_force_layers(1.0, &input, &cfg, &steering_cfg, &mut state), 0.0);
    }

    #[test]
    fn friction_opposes_wheel_motion_while_driving_and_fades_while_parked() {
        let mut cfg = passthrough_config();
        cfg.friction = 0.1;
        cfg.parked_friction = 0.0;
        cfg.wheel_centering_strength = 0.0;
        cfg.straight_line_stability = 0.0;
        let steering_cfg = SteeringEffectsConfig::default();

        let mut driving = moving_input();
        driving.wheel_velocity = 1.0;
        let mut state = FfbState::new();
        let out_driving = apply_force_layers(0.0, &driving, &cfg, &steering_cfg, &mut state);
        assert!((out_driving - 0.1).abs() < 1e-5, "expected wheel_velocity*friction, got {out_driving}");

        let mut parked = driving;
        parked.speed_mps = 0.0;
        let mut state = FfbState::new();
        let out_parked = apply_force_layers(0.0, &parked, &cfg, &steering_cfg, &mut state);
        assert_eq!(out_parked, 0.0, "friction should fully fade out while parked");
    }

    #[test]
    fn soft_lock_pushes_back_only_past_the_end_stop() {
        let mut cfg = passthrough_config();
        cfg.soft_lock_strength = 1.0;
        let steering_cfg = SteeringEffectsConfig::default();

        let mut within_range = moving_input();
        within_range.steering_angle_max_rad = 1.0;
        within_range.steering_angle_rad = 0.1; // well inside +/- 0.5
        let mut state = FfbState::new();
        assert_eq!(apply_force_layers(0.0, &within_range, &cfg, &steering_cfg, &mut state), 0.0);

        let mut past_end_stop = moving_input();
        past_end_stop.steering_angle_max_rad = 1.0;
        past_end_stop.steering_angle_rad = 0.9; // past +/- 0.5
        let mut state = FfbState::new();
        let out = apply_force_layers(0.0, &past_end_stop, &cfg, &steering_cfg, &mut state);
        assert!(out < 0.0, "expected a push back toward center (negative, since angle is positive), got {out}");
    }

    #[test]
    fn wheel_centering_pulls_toward_zero_when_enabled_while_racing() {
        let mut cfg = passthrough_config();
        cfg.wheel_centering_strength = 1.0;
        cfg.center_while_racing = true;
        let steering_cfg = SteeringEffectsConfig::default();

        let mut input = moving_input();
        input.wheel_position = 0.5;
        let mut state = FfbState::new();
        let out = apply_force_layers(0.0, &input, &cfg, &steering_cfg, &mut state);
        assert!(out > 0.0, "expected a positive centering pull for a positive wheel position, got {out}");
    }

    #[test]
    fn wheel_centering_does_nothing_when_disabled() {
        let cfg = passthrough_config(); // wheel_centering_strength defaults to 0
        let steering_cfg = SteeringEffectsConfig::default();

        let mut input = moving_input();
        input.wheel_position = 0.5;
        let mut state = FfbState::new();
        assert_eq!(apply_force_layers(0.0, &input, &cfg, &steering_cfg, &mut state), 0.0);
    }

    #[test]
    fn straight_line_stability_is_a_no_op_for_acc() {
        let mut cfg = passthrough_config();
        cfg.straight_line_stability = 1.0;
        let steering_cfg = SteeringEffectsConfig::default();

        let mut input = moving_input();
        input.is_lmu = false; // ACC
        input.wheel_velocity = 0.5;
        let mut state = FfbState::new();
        assert_eq!(apply_force_layers(0.0, &input, &cfg, &steering_cfg, &mut state), 0.0);
    }

    #[test]
    fn straight_line_stability_stays_finite_across_many_ticks_of_oscillation() {
        // Regression-style test for the ported latch/alternation state
        // machine: feed it an oscillating wheel velocity (as if correcting
        // back and forth) for a couple of seconds and confirm the output
        // never diverges to NaN/infinity regardless of the latch state.
        let mut cfg = passthrough_config();
        cfg.straight_line_stability = 0.3;
        let steering_cfg = SteeringEffectsConfig::default();
        let mut state = FfbState::new();

        for i in 0..1000 {
            let mut input = moving_input();
            input.speed_mps = 25.0;
            input.wheel_velocity = if i % 10 < 5 { 0.3 } else { -0.3 };
            input.steering_angle_max_rad = std::f32::consts::PI * 2.5;
            input.steering_angle_rad = 0.05;
            let out = apply_force_layers(0.1, &input, &cfg, &steering_cfg, &mut state);
            assert!(out.is_finite(), "output diverged at tick {i}: {out}");
        }
    }
}
