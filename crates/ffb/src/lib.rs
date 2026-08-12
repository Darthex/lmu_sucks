mod history;

pub use config::{FfbAlgorithm, FfbConfig};
pub use history::TorqueHistory;

#[derive(Debug, Clone, Copy, Default)]
pub struct FfbState {
    previous_raw: f32,
    running_boosted: f32,
}

impl FfbState {
    pub fn new() -> Self {
        Self::default()
    }
}

pub fn compute_torque(raw_signal: f32, cfg: &FfbConfig, state: &mut FfbState) -> f32 {
    let max_force = cfg.max_force_nm() as f32;
    let normalized = if max_force.is_finite() && max_force != 0.0 { raw_signal / max_force } else { 0.0 };

    let shaped = match cfg.algorithm {
        FfbAlgorithm::Passthrough => normalized,
        FfbAlgorithm::DetailBooster => {
            let delta = normalized - state.previous_raw;
            let boosted_step = state.running_boosted + delta * (1.0 + cfg.detail_boost as f32);
            let bias = cfg.detail_boost_bias as f32;
            state.running_boosted = boosted_step + (normalized - boosted_step) * bias;
            state.previous_raw = normalized;
            state.running_boosted
        }
    };

    let curved = apply_output_curve(shaped, cfg.output_curve as f32);
    apply_min_max(curved, cfg.output_min as f32, cfg.output_max as f32)
}

fn apply_output_curve(normalized: f32, curve: f32) -> f32 {
    if curve == 1.0 {
        return normalized;
    }
    normalized.signum() * normalized.abs().powf(curve)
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
        }
    }

    #[test]
    fn passthrough_normalizes_by_max_force() {
        let cfg = passthrough_config();
        let mut state = FfbState::new();
        assert_eq!(compute_torque(5.0, &cfg, &mut state), 0.5);
        assert_eq!(compute_torque(-5.0, &cfg, &mut state), -0.5);
    }

    #[test]
    fn passthrough_clamps_to_output_max() {
        let cfg = passthrough_config();
        let mut state = FfbState::new();
        assert_eq!(compute_torque(100.0, &cfg, &mut state), 1.0);
        assert_eq!(compute_torque(-100.0, &cfg, &mut state), -1.0);
    }

    #[test]
    fn output_min_floors_nonzero_signal_magnitude() {
        let mut cfg = passthrough_config();
        cfg.output_min = 0.2;
        let mut state = FfbState::new();
        assert_eq!(compute_torque(0.5, &cfg, &mut state), 0.2);
    }

    #[test]
    fn zero_signal_stays_exactly_zero_even_with_output_min() {
        let mut cfg = passthrough_config();
        cfg.output_min = 0.2;
        let mut state = FfbState::new();
        assert_eq!(compute_torque(0.0, &cfg, &mut state), 0.0);
    }

    #[test]
    fn near_zero_signal_is_treated_as_silence_not_floored() {
        let mut cfg = passthrough_config();
        cfg.output_min = 0.1;
        let mut state = FfbState::new();
        assert_eq!(compute_torque(0.0000003, &cfg, &mut state), 0.0);
        assert_eq!(compute_torque(-0.0000003, &cfg, &mut state), 0.0);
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
            compute_torque(5.0, &cfg, &mut state);
        }

        let mut last = compute_torque(0.0, &cfg, &mut state);
        for _ in 0..500 {
            last = compute_torque(0.0, &cfg, &mut state);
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

        let first = compute_torque(1.0, &cfg, &mut state);
        assert!(first > 0.1, "expected first tick already boosted above raw 0.1, got {first}");

        let second = compute_torque(2.0, &cfg, &mut state);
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

        assert!(close(compute_torque(1.0, &cfg, &mut state), 0.1));
        assert!(close(compute_torque(2.0, &cfg, &mut state), 0.2));
        assert!(close(compute_torque(-5.0, &cfg, &mut state), -0.5));
    }

    #[test]
    fn output_curve_below_one_sharpens_small_inputs() {
        let mut cfg = passthrough_config();
        cfg.output_curve = 0.5;
        cfg.output_min = 0.0;
        let mut state = FfbState::new();
        let out = compute_torque(2.5, &cfg, &mut state);
        assert!((out - 0.5).abs() < 1e-6, "expected ~0.5, got {out}");
    }

    #[test]
    fn negative_signal_preserves_sign_through_curve_and_clamp() {
        let mut cfg = passthrough_config();
        cfg.output_curve = 0.5;
        let mut state = FfbState::new();
        let out = compute_torque(-2.5, &cfg, &mut state);
        assert!(out < 0.0, "expected negative output, got {out}");
    }
}
