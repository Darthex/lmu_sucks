use std::fmt;
use std::path::Path;

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SimBackendKind {
    Auto,
    Acc,
    Lmu,
}

impl fmt::Display for SimBackendKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = match self {
            SimBackendKind::Auto => "auto",
            SimBackendKind::Acc => "acc",
            SimBackendKind::Lmu => "lmu",
        };
        f.write_str(s)
    }
}

impl std::str::FromStr for SimBackendKind {
    type Err = anyhow::Error;

    fn from_str(s: &str) -> Result<Self> {
        match s.to_ascii_lowercase().as_str() {
            "auto" => Ok(SimBackendKind::Auto),
            "acc" | "accompetizione" | "assetto-corsa-competizione" => Ok(SimBackendKind::Acc),
            "lmu" | "lemans" | "le-mans-ultimate" | "lemansultimate" => Ok(SimBackendKind::Lmu),
            other => anyhow::bail!("unknown sim backend '{other}' (expected auto, acc, or lmu)"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FfbAlgorithm {
    Passthrough,
    DetailBooster,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct FfbConfig {
    pub algorithm: FfbAlgorithm,
    pub wheel_rated_torque_nm: f64,
    pub strength: f64,
    pub output_curve: f64,
    pub output_min: f64,
    pub output_max: f64,
    pub enable_soft_limiter: bool,
    pub detail_boost: f64,
    pub detail_boost_bias: f64,

    /// Multiplies output while parked/stationary (1.0 = no change, <1.0 = softer while parked).
    pub parked_strength: f64,

    pub gear_change_vibrate_strength: f64,
    pub abs_vibrate_strength: f64,

    pub crash_protection_duration_s: f64,
    pub crash_protection_force_reduction: f64,
    pub crash_protection_longitudinal_g_threshold: f64,
    pub crash_protection_lateral_g_threshold: f64,

    pub curb_protection_duration_s: f64,
    pub curb_protection_force_reduction: f64,
    pub curb_protection_shock_velocity_threshold: f64,

    /// Viscous friction opposing wheel motion while driving (fades to 0 while parked).
    pub friction: f64,
    /// Viscous friction opposing wheel motion while parked (fades to 0 while driving).
    pub parked_friction: f64,

    pub wheel_centering_strength: f64,
    pub center_while_racing: bool,
    pub center_while_parked: bool,

    pub soft_lock_strength: f64,

    /// LMU-only damper that suppresses wheel oscillation while driving
    /// straight at speed. No effect for ACC.
    pub straight_line_stability: f64,
}

impl FfbConfig {
    pub fn max_force_nm(&self) -> f64 {
        if self.strength > 0.0 {
            self.wheel_rated_torque_nm / self.strength
        } else {
            f64::INFINITY
        }
    }

    pub fn default_for_lmu() -> Self {
        Self {
            algorithm: FfbAlgorithm::DetailBooster,
            wheel_rated_torque_nm: 2.9,
            strength: 0.1,
            output_curve: 1.0,
            output_min: 0.1,
            output_max: 1.0,
            enable_soft_limiter: true,
            detail_boost: 0.5,
            detail_boost_bias: 0.1,
            parked_strength: 0.1,
            gear_change_vibrate_strength: 0.1,
            abs_vibrate_strength: 0.1,
            crash_protection_duration_s: 1.0,
            crash_protection_force_reduction: 0.95,
            crash_protection_longitudinal_g_threshold: 8.0,
            crash_protection_lateral_g_threshold: 6.0,
            curb_protection_duration_s: 0.1,
            curb_protection_force_reduction: 0.75,
            curb_protection_shock_velocity_threshold: 0.5,
            friction: 0.0,
            parked_friction: 0.1,
            wheel_centering_strength: 0.75,
            center_while_racing: false,
            center_while_parked: true,
            soft_lock_strength: 0.25,
            straight_line_stability: 1.0,
        }
    }

    pub fn default_for_acc() -> Self {
        Self {
            algorithm: FfbAlgorithm::DetailBooster,
            wheel_rated_torque_nm: 1.0,
            strength: 1.0,
            output_curve: 1.0,
            output_min: 0.0,
            output_max: 1.0,
            enable_soft_limiter: false,
            detail_boost: 0.5,
            detail_boost_bias: 0.7,
            parked_strength: 1.0,
            gear_change_vibrate_strength: 0.0,
            abs_vibrate_strength: 0.0,
            crash_protection_duration_s: 0.0,
            crash_protection_force_reduction: 0.0,
            crash_protection_longitudinal_g_threshold: 3.0,
            crash_protection_lateral_g_threshold: 3.0,
            curb_protection_duration_s: 0.0,
            curb_protection_force_reduction: 0.0,
            curb_protection_shock_velocity_threshold: 1.0,
            friction: 0.0,
            parked_friction: 0.0,
            wheel_centering_strength: 0.0,
            center_while_racing: false,
            center_while_parked: false,
            soft_lock_strength: 0.0,
            straight_line_stability: 0.0,
        }
    }
}

impl Default for FfbConfig {
    fn default() -> Self {
        Self::default_for_lmu()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SeatOfPantsAlgorithm {
    YAcceleration,
    YVelocity,
    YVelocityOverXVelocity,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct SteeringEffectsConfig {
    pub understeer_enabled: bool,
    pub understeer_min_threshold: f32,
    pub understeer_max_threshold: f32,
    pub understeer_wheel_vibration_strength: f32,
    pub understeer_wheel_constant_force_strength: f32,

    pub oversteer_enabled: bool,
    pub oversteer_min_threshold: f32,
    pub oversteer_max_threshold: f32,
    pub oversteer_wheel_vibration_strength: f32,
    pub oversteer_wheel_constant_force_strength: f32,

    pub seat_of_pants_enabled: bool,
    pub seat_of_pants_algorithm: SeatOfPantsAlgorithm,
    pub seat_of_pants_min_threshold: f32,
    pub seat_of_pants_max_threshold: f32,
    pub seat_of_pants_wheel_vibration_strength: f32,
    pub seat_of_pants_wheel_constant_force_strength: f32,
}

impl Default for SteeringEffectsConfig {
    fn default() -> Self {
        Self {
            understeer_enabled: false,
            understeer_min_threshold: 0.05,
            understeer_max_threshold: 0.15,
            understeer_wheel_vibration_strength: 0.1,
            understeer_wheel_constant_force_strength: 0.0,

            oversteer_enabled: false,
            oversteer_min_threshold: 0.0,
            oversteer_max_threshold: 0.5,
            oversteer_wheel_vibration_strength: 0.0,
            oversteer_wheel_constant_force_strength: 0.1,

            seat_of_pants_enabled: false,
            seat_of_pants_algorithm: SeatOfPantsAlgorithm::YVelocityOverXVelocity,
            seat_of_pants_min_threshold: 0.0,
            seat_of_pants_max_threshold: 10.0,
            seat_of_pants_wheel_vibration_strength: 0.0,
            seat_of_pants_wheel_constant_force_strength: 0.1,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct AppConfig {
    pub sim_backend: SimBackendKind,
    pub device_name_filter: Option<String>,
    #[serde(default = "FfbConfig::default_for_lmu")]
    pub ffb_lmu: FfbConfig,
    #[serde(default = "FfbConfig::default_for_acc")]
    pub ffb_acc: FfbConfig,
    pub steering_effects: SteeringEffectsConfig,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            sim_backend: SimBackendKind::Auto,
            device_name_filter: None,
            ffb_lmu: FfbConfig::default_for_lmu(),
            ffb_acc: FfbConfig::default_for_acc(),
            steering_effects: SteeringEffectsConfig::default(),
        }
    }
}

pub fn load_or_init(path: &Path) -> Result<AppConfig> {
    if path.exists() {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("reading config file {}", path.display()))?;
        let config: AppConfig = toml::from_str(&text)
            .with_context(|| format!("parsing config file {}", path.display()))?;
        Ok(config)
    } else {
        let config = AppConfig::default();
        let text = toml::to_string_pretty(&config).context("serializing default config")?;

        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)
                    .with_context(|| format!("creating config directory {}", parent.display()))?;
            }

        std::fs::write(path, text)
            .with_context(|| format!("writing default config file {}", path.display()))?;

        Ok(config)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_round_trips_through_toml() {
        let config = AppConfig::default();
        let text = toml::to_string_pretty(&config).unwrap();
        let parsed: AppConfig = toml::from_str(&text).unwrap();
        assert_eq!(parsed.sim_backend, config.sim_backend);
        assert_eq!(parsed.ffb_lmu.algorithm, config.ffb_lmu.algorithm);
        assert_eq!(parsed.ffb_acc.algorithm, config.ffb_acc.algorithm);
    }

    #[test]
    fn sim_backend_kind_parses_lmu_aliases() {
        for alias in ["lmu", "LMU", "lemans", "le-mans-ultimate", "LeMansUltimate"] {
            assert_eq!(alias.parse::<SimBackendKind>().unwrap(), SimBackendKind::Lmu);
        }
    }

    #[test]
    fn sim_backend_kind_rejects_unknown() {
        assert!("nonsense".parse::<SimBackendKind>().is_err());
    }

    #[test]
    fn max_force_nm_derives_from_wheel_torque_and_strength() {
        let cfg = FfbConfig {
            wheel_rated_torque_nm: 2.9,
            strength: 0.11,
            ..FfbConfig::default_for_lmu()
        };
        assert!((cfg.max_force_nm() - 26.363636).abs() < 1e-4);
    }

    #[test]
    fn max_force_nm_is_infinite_at_zero_strength() {
        let cfg = FfbConfig {
            strength: 0.0,
            ..FfbConfig::default_for_lmu()
        };
        assert_eq!(cfg.max_force_nm(), f64::INFINITY);
    }
}
