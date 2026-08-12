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

    if cli.acc_test {
        run_telemetry_test("ACC", telemetry::AccBackend::new());
        return Ok(());
    }

    if cli.lmu_test {
        run_telemetry_test("LMU", telemetry::LmuBackend::new());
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
        let running = running.clone();
        thread::spawn(move || ffb_loop(wheel, ffb_lmu, ffb_acc, latest, running))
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
    latest: Arc<Mutex<Option<(ActiveSim, telemetry::TelemetrySnapshot, u64)>>>,
    running: Arc<AtomicBool>,
) {
    let mut state = ffb::FfbState::new();
    let mut history = ffb::TorqueHistory::new();
    let mut current_sim: Option<ActiveSim> = None;
    let mut last_seq: Option<u64> = None;
    let tick = Duration::from_millis(2);
    let mut last_log = Instant::now();
    let start = Instant::now();

    while running.load(Ordering::SeqCst) {
        let snapshot = *latest.lock().unwrap();
        let now_ms = start.elapsed().as_secs_f64() * 1000.0;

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
                let torque = ffb::compute_torque(interpolated_signal, cfg, &mut state);

                if let Err(error) = wheel.set_torque(torque) {
                    tracing::error!(%error, "failed to update wheel torque");
                }

                if last_log.elapsed() > Duration::from_millis(100) {
                    tracing::debug!(
                        torque,
                        interpolated_signal,
                        raw_signal = snapshot.steering_torque_nm,
                        speed_mps = snapshot.speed_mps,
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
                "telemetry"
            ),
            None if backend.is_connected() => tracing::info!("connected, waiting for player to be in a car"),
            None => tracing::warn!(sim = sim_name, "not detected (is it running?)"),
        }
        std::thread::sleep(std::time::Duration::from_millis(200));
    }
}
