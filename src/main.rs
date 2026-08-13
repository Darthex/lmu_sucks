use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::Result;
use clap::Parser;
use config::{AppConfig, SimBackendKind};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ActiveSim {
    Lmu,
    Acc,
}

#[derive(Debug, Parser)]
#[command(name = "lmu_sucks", version)]
struct Cli {
    #[arg(long)]
    sim: Option<SimBackendKind>,

    #[arg(long)]
    acc_test: bool,

    #[arg(long)]
    lmu_test: bool,

    #[arg(long, default_value = "config.toml")]
    config: PathBuf,

    #[arg(long)]
    wheel_test: bool,

    #[arg(long)]
    wheel_axis_test: bool,

    /// Tracks peak steering torque/final_ff for a while and suggests a
    /// max_force_nm value for config.toml. Doesn't touch the wheel or your
    /// config file — go drive normally (including a few hard corners) while
    /// it runs, then copy the suggested wheel_rated_torque_nm over.
    #[arg(long)]
    calibrate: bool,

    #[arg(long)]
    device: Option<String>,
}

fn main() -> Result<()> {
    let env_filter = tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("lmu_sucks=info"));

    tracing_subscriber::fmt().with_env_filter(env_filter).init();

    let cli = Cli::parse();

    let mut app_config: AppConfig = config::load_or_init(&cli.config)?;

    if let Some(sim) = cli.sim {
        app_config.sim_backend = sim;
    }

    if cli.device.is_some() {
        app_config.device_name_filter = cli.device.clone();
    }

    if cli.wheel_test {
        let device = wheel_io::WheelDevice::open(app_config.device_name_filter.as_deref())?;
        tracing::info!(device = device.product_name(), "opened force-feedback device, starting sine sweep");
        wheel_io::run_sine_sweep(&device, std::time::Duration::from_secs(6), 0.2, 0.25)?;
        tracing::info!("sine sweep complete");
        return Ok(());
    }

    if cli.wheel_axis_test {
        let device = wheel_io::WheelDevice::open(app_config.device_name_filter.as_deref())?;
        tracing::info!(device = device.product_name(), "opened device — turn the wheel by hand for 10s");

        let start = std::time::Instant::now();
        let mut last_position = device.poll_axis()?;
        let mut last_instant = std::time::Instant::now();

        while start.elapsed() < std::time::Duration::from_secs(10) {
            let position = device.poll_axis()?;
            let dt = last_instant.elapsed().as_secs_f32();
            let velocity = if dt > 0.0 { (position - last_position) / dt } else { 0.0 };
            last_position = position;
            last_instant = std::time::Instant::now();

            tracing::info!(position, velocity, "axis");
            std::thread::sleep(std::time::Duration::from_millis(100));
        }

        return Ok(());
    }

    if cli.acc_test {
        run_telemetry_test("ACC", telemetry::AccBackend::new());
        return Ok(());
    }

    if cli.lmu_test {
        run_telemetry_test("LMU", telemetry::LmuBackend::new());
        return Ok(());
    }

    if cli.calibrate {
        run_calibration(app_config.sim_backend);
        return Ok(());
    }

    tracing::info!(
        sim_backend = %app_config.sim_backend,
        config_path = %cli.config.display(),
        lmu_algorithm = ?app_config.ffb_lmu.algorithm,
        acc_algorithm = ?app_config.ffb_acc.algorithm,
        "loaded config"
    );

    run_ffb_pipeline(&app_config)
}

fn run_ffb_pipeline(app_config: &AppConfig) -> Result<()> {
    let wheel = wheel_io::WheelDevice::open(app_config.device_name_filter.as_deref())?;
    tracing::info!(device = wheel.product_name(), "wheel ready");

    unsafe {
        windows::Win32::Media::timeBeginPeriod(1);
    }

    let running = Arc::new(AtomicBool::new(true));
    {
        let running = running.clone();
        ctrlc::set_handler(move || {
            tracing::info!("shutdown requested (Ctrl+C)");
            running.store(false, Ordering::SeqCst);
        })?;
    }

    let latest: Arc<Mutex<Option<(ActiveSim, telemetry::TelemetrySnapshot, u64)>>> = Arc::new(Mutex::new(None));

    let telemetry_handle = {
        let latest = latest.clone();
        let running = running.clone();
        let sim_backend = app_config.sim_backend;
        thread::spawn(move || telemetry_loop(sim_backend, latest, running))
    };

    let ffb_handle = {
        let ffb_lmu = app_config.ffb_lmu.clone();
        let ffb_acc = app_config.ffb_acc.clone();
        let steering_effects = app_config.steering_effects.clone();
        let running = running.clone();
        thread::spawn(move || ffb_loop(wheel, ffb_lmu, ffb_acc, steering_effects, latest, running))
    };

    tracing::info!("running — Ctrl+C to stop");

    telemetry_handle.join().ok();
    ffb_handle.join().ok();

    unsafe {
        windows::Win32::Media::timeEndPeriod(1);
    }

    tracing::info!("stopped");

    Ok(())
}

fn telemetry_loop(
    sim_backend: SimBackendKind,
    latest: Arc<Mutex<Option<(ActiveSim, telemetry::TelemetrySnapshot, u64)>>>,
    running: Arc<AtomicBool>,
) {
    use telemetry::SimBackend;

    let mut lmu = matches!(sim_backend, SimBackendKind::Lmu | SimBackendKind::Auto).then(telemetry::LmuBackend::new);
    let mut acc = matches!(sim_backend, SimBackendKind::Acc | SimBackendKind::Auto).then(telemetry::AccBackend::new);

    const STALE_GRACE_PERIOD: Duration = Duration::from_millis(300);

    let mut announced: Option<ActiveSim> = None;
    let mut seq: u64 = 0;
    let mut last_fresh = Instant::now();

    while running.load(Ordering::SeqCst) {
        let mut found = None;

        if let Some(backend) = lmu.as_mut()
            && let Some(snapshot) = backend.poll()
        {
            found = Some((ActiveSim::Lmu, snapshot));
        }

        if found.is_none()
            && let Some(backend) = acc.as_mut()
            && let Some(snapshot) = backend.poll()
        {
            found = Some((ActiveSim::Acc, snapshot));
        }

        match found {
            Some((sim, snapshot)) => {
                if announced != Some(sim) {
                    tracing::info!(sim = ?sim, "telemetry connected");
                    announced = Some(sim);
                }
                seq += 1;
                *latest.lock().unwrap() = Some((sim, snapshot, seq));
                last_fresh = Instant::now();
            }
            None if last_fresh.elapsed() > STALE_GRACE_PERIOD => {
                let mut guard = latest.lock().unwrap();
                if guard.is_some() {
                    tracing::debug!("telemetry stalled — zeroing wheel");
                    *guard = None;
                }
                if announced.is_some() {
                    announced = None;
                }
            }
            None => {}
        }

        thread::sleep(Duration::from_millis(16));
    }
}

fn ffb_loop(
    wheel: wheel_io::WheelDevice,
    ffb_lmu: config::FfbConfig,
    ffb_acc: config::FfbConfig,
    steering_effects_cfg: config::SteeringEffectsConfig,
    latest: Arc<Mutex<Option<(ActiveSim, telemetry::TelemetrySnapshot, u64)>>>,
    running: Arc<AtomicBool>,
) {
    let mut state = ffb::FfbState::new();
    let mut history = ffb::TorqueHistory::new();
    let mut current_sim: Option<ActiveSim> = None;
    let mut last_seq: Option<u64> = None;
    let mut last_wheel_position: Option<f32> = None;
    let tick = Duration::from_millis(2);
    let mut last_log = Instant::now();
    let mut last_tick = Instant::now();
    let start = Instant::now();

    while running.load(Ordering::SeqCst) {
        let snapshot = *latest.lock().unwrap();
        let now_ms = start.elapsed().as_secs_f64() * 1000.0;
        let dt_seconds = last_tick.elapsed().as_secs_f32();
        last_tick = Instant::now();

        match snapshot {
            Some((sim, snapshot, seq)) => {
                if current_sim != Some(sim) {
                    state = ffb::FfbState::new();
                    history.reset();
                    current_sim = Some(sim);
                    last_seq = None;
                }

                if last_seq != Some(seq) {
                    history.push(snapshot.steering_torque_nm, now_ms);
                    last_seq = Some(seq);
                }

                let cfg = match sim {
                    ActiveSim::Lmu => &ffb_lmu,
                    ActiveSim::Acc => &ffb_acc,
                };

                let interpolated_signal = history.sample(now_ms);
                let latest_signal = history.latest();
                let base_torque = ffb::compute_torque(interpolated_signal, latest_signal, cfg, &mut state);

                let steering_effects = ffb::compute_steering_effects(
                    &ffb::SteeringEffectsInput {
                        steering_angle_rad: snapshot.steering_angle,
                        speed_mps: snapshot.speed_mps,
                        yaw_rate_rad_s: snapshot.yaw_rate,
                        velocity_x: snapshot.velocity_x,
                        velocity_y: snapshot.velocity_y,
                        lat_accel_mps2: snapshot.lat_accel_mps2,
                    },
                    &steering_effects_cfg,
                );

                let max_shock_velocity = [
                    snapshot.cf_shock_velocity,
                    snapshot.cr_shock_velocity,
                    snapshot.lf_shock_velocity,
                    snapshot.lr_shock_velocity,
                    snapshot.rf_shock_velocity,
                    snapshot.rr_shock_velocity,
                ]
                .into_iter()
                .fold(0.0f32, |max, v| max.max(v.abs()));

                let wheel_position = wheel.poll_axis().unwrap_or(0.0);
                let wheel_velocity = match last_wheel_position {
                    Some(previous) if dt_seconds > 0.0 => (wheel_position - previous) / dt_seconds,
                    _ => 0.0,
                };
                last_wheel_position = Some(wheel_position);

                let torque = ffb::apply_force_layers(
                    base_torque,
                    &ffb::ForceLayersInput {
                        dt_seconds,
                        speed_mps: snapshot.speed_mps,
                        gear: snapshot.gear,
                        abs_active: snapshot.abs_active,
                        long_accel_mps2: snapshot.long_accel_mps2,
                        lat_accel_mps2: snapshot.lat_accel_mps2,
                        yaw_rate_rad_s: snapshot.yaw_rate,
                        velocity_y: snapshot.velocity_y,
                        max_shock_velocity,
                        steering_effects,
                        steering_angle_rad: snapshot.steering_angle,
                        steering_angle_max_rad: snapshot.steering_angle_max,
                        is_on_track: snapshot.is_on_track,
                        is_lmu: sim == ActiveSim::Lmu,
                        wheel_position,
                        wheel_velocity,
                    },
                    cfg,
                    &steering_effects_cfg,
                    &mut state,
                );

                if let Err(error) = wheel.set_torque(torque) {
                    tracing::error!(%error, "failed to update wheel torque");
                }

                if last_log.elapsed() > Duration::from_millis(100) {
                    tracing::debug!(
                        torque,
                        base_torque,
                        interpolated_signal,
                        latest_signal,
                        raw_signal = snapshot.steering_torque_nm,
                        speed_mps = snapshot.speed_mps,
                        understeer = steering_effects.understeer,
                        oversteer = steering_effects.oversteer,
                        seat_of_pants = steering_effects.seat_of_pants,
                        sim = ?sim,
                        "ffb tick"
                    );
                    last_log = Instant::now();
                }
            }
            None => {
                let _ = wheel.set_torque(0.0);
            }
        }

        thread::sleep(tick);
    }

    let _ = wheel.set_torque(0.0);
}

fn run_telemetry_test(sim_name: &str, mut backend: impl telemetry::SimBackend) {
    if let Err(error) = backend.connect() {
        tracing::error!(%error, "failed to connect telemetry backend");
        return;
    }

    tracing::info!(sim = sim_name, "polling for 10s — go on track for meaningful numbers (Ctrl+C to stop early)");

    let start = std::time::Instant::now();
    while start.elapsed() < std::time::Duration::from_secs(10) {
        match backend.poll() {
            Some(snapshot) => tracing::info!(
                torque_or_ff = snapshot.steering_torque_nm,
                speed_kmh = snapshot.speed_mps * 3.6,
                steer_angle = snapshot.steering_angle,
                steer_angle_max = snapshot.steering_angle_max,
                on_track = snapshot.is_on_track,
                dt_ms = snapshot.delta_seconds * 1000.0,
                velocity_x = snapshot.velocity_x,
                velocity_y = snapshot.velocity_y,
                long_accel_g = snapshot.long_accel_mps2 / 9.80665,
                lat_accel_g = snapshot.lat_accel_mps2 / 9.80665,
                yaw_rate = snapshot.yaw_rate,
                abs_active = snapshot.abs_active,
                gear = snapshot.gear,
                lf_shock_vel = snapshot.lf_shock_velocity,
                rf_shock_vel = snapshot.rf_shock_velocity,
                lr_shock_vel = snapshot.lr_shock_velocity,
                rr_shock_vel = snapshot.rr_shock_velocity,
                "telemetry"
            ),
            None if backend.is_connected() => tracing::info!("connected, waiting for player to be in a car"),
            None => tracing::warn!(sim = sim_name, "not detected (is it running?)"),
        }
        std::thread::sleep(std::time::Duration::from_millis(200));
    }
}

/// Tracks peak raw signal magnitude for 30s against whichever backend(s)
/// `sim_backend` selects (both, for `Auto`) and prints a suggested
/// `max_force_nm` for each sim seen. Doesn't touch the wheel or write to
/// config.toml — purely informational.
fn run_calibration(sim_backend: SimBackendKind) {
    use telemetry::SimBackend;

    let mut lmu = matches!(sim_backend, SimBackendKind::Lmu | SimBackendKind::Auto).then(telemetry::LmuBackend::new);
    let mut acc = matches!(sim_backend, SimBackendKind::Acc | SimBackendKind::Auto).then(telemetry::AccBackend::new);

    let mut lmu_tracker = ffb::PeakTorqueTracker::new();
    let mut acc_tracker = ffb::PeakTorqueTracker::new();

    tracing::info!("calibrating for 30s — drive normally, including a few hard corners/braking zones (Ctrl+C to stop early)");

    let start = Instant::now();
    let mut last_log = Instant::now();

    while start.elapsed() < Duration::from_secs(30) {
        if let Some(backend) = lmu.as_mut()
            && let Some(snapshot) = backend.poll()
        {
            lmu_tracker.update(snapshot.steering_torque_nm);
        }

        if let Some(backend) = acc.as_mut()
            && let Some(snapshot) = backend.poll()
        {
            acc_tracker.update(snapshot.steering_torque_nm);
        }

        if last_log.elapsed() > Duration::from_secs(2) {
            tracing::info!(lmu_peak = lmu_tracker.peak(), acc_peak = acc_tracker.peak(), "calibrating...");
            last_log = Instant::now();
        }

        thread::sleep(Duration::from_millis(16));
    }

    if lmu.is_some() {
        tracing::info!(
            peak_nm = lmu_tracker.peak(),
            suggested_max_force_nm = lmu_tracker.suggested_max_force_nm(0.1),
            "LMU calibration done — set ffb_lmu.wheel_rated_torque_nm/strength in config.toml so wheel_rated_torque_nm/strength equals this suggested value"
        );
    }
    if acc.is_some() {
        tracing::info!(
            peak_final_ff = acc_tracker.peak(),
            suggested_max_force_nm = acc_tracker.suggested_max_force_nm(0.1),
            "ACC calibration done — set ffb_acc.wheel_rated_torque_nm/strength in config.toml so wheel_rated_torque_nm/strength equals this suggested value"
        );
    }
}
