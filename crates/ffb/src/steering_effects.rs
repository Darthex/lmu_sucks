use config::{SeatOfPantsAlgorithm, SteeringEffectsConfig};

const RADIANS_TO_DEGREES: f32 = 180.0 / std::f32::consts::PI;
const G: f32 = 9.80665;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SteeringEffects {
    pub understeer: f32,
    pub oversteer: f32,
    pub seat_of_pants: f32,
}

pub struct SteeringEffectsInput {
    pub steering_angle_rad: f32,
    pub speed_mps: f32,
    pub yaw_rate_rad_s: f32,
    pub velocity_x: f32,
    pub velocity_y: f32,
    pub lat_accel_mps2: f32,
}

/// Computes Understeer/Oversteer/SeatOfPants (each 0..1, SeatOfPants -1..1)
/// from live telemetry. Ported from the original app's `SteeringEffects.cs`
/// — specifically the LMU-fallback heuristic path, which is the only one
/// that applies here since neither backend loads a per-car calibration
/// file. Applied identically to ACC (which never had this in the original
/// at all), reusing the same heuristic rather than inventing a new one.
pub fn compute_steering_effects(input: &SteeringEffectsInput, cfg: &SteeringEffectsConfig) -> SteeringEffects {
    let steering_angle_deg = input.steering_angle_rad * RADIANS_TO_DEGREES;
    let speed_kph = (input.speed_mps * 3.6).max(1.0);
    let yaw_rate_deg_s = (input.yaw_rate_rad_s * RADIANS_TO_DEGREES).abs() / speed_kph;

    let steering_demand = (steering_angle_deg.abs() - 8.0).max(0.0) * 0.0025;
    let lateral_slip_proxy_deg = input.velocity_y.abs().atan2(input.velocity_x.abs().max(5.0)) * RADIANS_TO_DEGREES;

    let understeer_deviation = (steering_demand - yaw_rate_deg_s).max(0.0);
    let oversteer_deviation = (yaw_rate_deg_s - steering_demand).max(lateral_slip_proxy_deg - steering_demand * 0.5).max(0.0);

    let deviation = if oversteer_deviation > understeer_deviation {
        oversteer_deviation
    } else {
        -understeer_deviation
    };

    let speed_fade = smoothstep(1.0, 20.0, speed_kph);

    let understeer = if cfg.understeer_enabled && deviation < 0.0 && deviation.abs() >= cfg.understeer_min_threshold {
        speed_fade * inverse_lerp(cfg.understeer_min_threshold, cfg.understeer_max_threshold, deviation.abs())
    } else {
        0.0
    };

    let oversteer = if cfg.oversteer_enabled && deviation > 0.0 && deviation.abs() >= cfg.oversteer_min_threshold {
        speed_fade * inverse_lerp(cfg.oversteer_min_threshold, cfg.oversteer_max_threshold, deviation.abs())
    } else {
        0.0
    };

    let seat_of_pants = if cfg.seat_of_pants_enabled {
        let raw = match cfg.seat_of_pants_algorithm {
            SeatOfPantsAlgorithm::YAcceleration => input.lat_accel_mps2 / G,
            SeatOfPantsAlgorithm::YVelocity => -input.velocity_y,
            SeatOfPantsAlgorithm::YVelocityOverXVelocity => -input.velocity_y / input.velocity_x.max(20.0) * 20.0,
        };

        if raw.abs() >= cfg.seat_of_pants_min_threshold {
            speed_fade * raw.signum() * inverse_lerp(cfg.seat_of_pants_min_threshold, cfg.seat_of_pants_max_threshold, raw.abs())
        } else {
            0.0
        }
    } else {
        0.0
    };

    SteeringEffects { understeer, oversteer, seat_of_pants }
}

fn inverse_lerp(a: f32, b: f32, x: f32) -> f32 {
    if (b - a).abs() < f32::EPSILON {
        return if x >= b { 1.0 } else { 0.0 };
    }
    ((x - a) / (b - a)).clamp(0.0, 1.0)
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn enabled_config() -> SteeringEffectsConfig {
        SteeringEffectsConfig {
            understeer_enabled: true,
            oversteer_enabled: true,
            seat_of_pants_enabled: true,
            ..SteeringEffectsConfig::default()
        }
    }

    fn straight_line_input() -> SteeringEffectsInput {
        SteeringEffectsInput {
            steering_angle_rad: 0.0,
            speed_mps: 30.0,
            yaw_rate_rad_s: 0.0,
            velocity_x: 30.0,
            velocity_y: 0.0,
            lat_accel_mps2: 0.0,
        }
    }

    #[test]
    fn straight_line_driving_produces_no_effects() {
        let cfg = enabled_config();
        let effects = compute_steering_effects(&straight_line_input(), &cfg);
        assert_eq!(effects.understeer, 0.0);
        assert_eq!(effects.oversteer, 0.0);
        assert_eq!(effects.seat_of_pants, 0.0);
    }

    #[test]
    fn effects_disabled_by_config_stay_zero_even_with_strong_input() {
        let cfg = SteeringEffectsConfig::default(); // all disabled
        let input = SteeringEffectsInput {
            steering_angle_rad: 0.5,
            speed_mps: 30.0,
            yaw_rate_rad_s: 0.0,
            velocity_x: 25.0,
            velocity_y: 10.0,
            lat_accel_mps2: 8.0,
        };
        let effects = compute_steering_effects(&input, &cfg);
        assert_eq!(effects.understeer, 0.0);
        assert_eq!(effects.oversteer, 0.0);
        assert_eq!(effects.seat_of_pants, 0.0);
    }

    #[test]
    fn steering_with_no_yaw_response_produces_understeer() {
        // Wheel turned but the car isn't rotating at all -> classic understeer signature.
        let cfg = enabled_config();
        let input = SteeringEffectsInput {
            steering_angle_rad: 0.5, // ~28.6 degrees
            speed_mps: 20.0,
            yaw_rate_rad_s: 0.0,
            velocity_x: 20.0,
            velocity_y: 0.0,
            lat_accel_mps2: 0.0,
        };
        let effects = compute_steering_effects(&input, &cfg);
        assert!(effects.understeer > 0.0, "expected understeer, got {effects:?}");
        assert_eq!(effects.oversteer, 0.0);
    }

    #[test]
    fn yaw_response_exceeding_steering_demand_produces_oversteer() {
        // Car rotating much faster than the (small) steering input would suggest -> oversteer.
        let cfg = enabled_config();
        let input = SteeringEffectsInput {
            steering_angle_rad: 0.05,
            speed_mps: 20.0,
            yaw_rate_rad_s: 1.0,
            velocity_x: 18.0,
            velocity_y: 6.0,
            lat_accel_mps2: 0.0,
        };
        let effects = compute_steering_effects(&input, &cfg);
        assert!(effects.oversteer > 0.0, "expected oversteer, got {effects:?}");
        assert_eq!(effects.understeer, 0.0);
    }

    #[test]
    fn seat_of_pants_y_acceleration_tracks_lateral_g() {
        let mut cfg = enabled_config();
        cfg.seat_of_pants_algorithm = SeatOfPantsAlgorithm::YAcceleration;
        cfg.seat_of_pants_min_threshold = 0.1;
        cfg.seat_of_pants_max_threshold = 1.0;

        let mut input = straight_line_input();
        input.lat_accel_mps2 = G; // exactly 1G lateral
        let effects = compute_steering_effects(&input, &cfg);
        assert!((effects.seat_of_pants - 1.0).abs() < 1e-3, "expected ~1.0, got {}", effects.seat_of_pants);

        input.lat_accel_mps2 = -G;
        let effects = compute_steering_effects(&input, &cfg);
        assert!((effects.seat_of_pants + 1.0).abs() < 1e-3, "expected ~-1.0, got {}", effects.seat_of_pants);
    }

    #[test]
    fn speed_fade_kills_effects_below_walking_pace() {
        let cfg = enabled_config();
        let input = SteeringEffectsInput {
            steering_angle_rad: 0.5,
            speed_mps: 0.1, // ~0.36 kph, well under the 1kph fade-in floor
            yaw_rate_rad_s: 0.0,
            velocity_x: 0.1,
            velocity_y: 0.0,
            lat_accel_mps2: 0.0,
        };
        let effects = compute_steering_effects(&input, &cfg);
        assert_eq!(effects.understeer, 0.0);
        assert_eq!(effects.oversteer, 0.0);
    }

    #[test]
    fn inverse_lerp_clamps_outside_range() {
        assert_eq!(inverse_lerp(0.0, 10.0, -5.0), 0.0);
        assert_eq!(inverse_lerp(0.0, 10.0, 15.0), 1.0);
        assert_eq!(inverse_lerp(0.0, 10.0, 5.0), 0.5);
    }

    #[test]
    fn smoothstep_is_monotonic_and_bounded() {
        assert_eq!(smoothstep(0.0, 1.0, -1.0), 0.0);
        assert_eq!(smoothstep(0.0, 1.0, 2.0), 1.0);
        let mid = smoothstep(0.0, 1.0, 0.5);
        assert!((mid - 0.5).abs() < 1e-6);
    }
}
