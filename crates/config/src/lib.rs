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
    pub detail_boost: f64,
    pub detail_boost_bias: f64,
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
            strength: 0.11,
            output_curve: 1.0,
            output_min: 0.0,
            output_max: 1.0,
            detail_boost: 0.5,
            detail_boost_bias: 0.7,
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
            detail_boost: 0.5,
            detail_boost_bias: 0.7,
        }
    }
}

impl Default for FfbConfig {
    fn default() -> Self {
        Self::default_for_lmu()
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
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            sim_backend: SimBackendKind::Auto,
            device_name_filter: None,
            ffb_lmu: FfbConfig::default_for_lmu(),
            ffb_acc: FfbConfig::default_for_acc(),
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
