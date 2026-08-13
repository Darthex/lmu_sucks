//! Ported from the original app's "auto margin" feature
//! (`RacingWheel.cs`'s `_peakTorque` tracking + `AutoSetMaxForce`), adapted
//! to this app's config-file model: rather than continuously auto-adjusting
//! `max_force_nm` live during driving (a moving target that's hard to
//! reason about without a live settings UI to watch it change), this is
//! used as a one-off calibration aid — run it for a while during normal
//! driving, then use [`PeakTorqueTracker::suggested_max_force_nm`] to pick
//! a `wheel_rated_torque_nm`/`strength` pair for `config.toml`.

/// Slow-rise, never-decaying peak follower: only grows, and grows by at
/// most 1% of the gap to each new sample per update — so a single large
/// spike doesn't immediately set the peak, but sustained large torque does.
#[derive(Debug, Clone, Copy, Default)]
pub struct PeakTorqueTracker {
    peak: f32,
}

impl PeakTorqueTracker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn update(&mut self, raw_signal: f32) {
        let toward_sample = self.peak + (raw_signal.abs() - self.peak) * 0.01;
        self.peak = self.peak.max(toward_sample);
    }

    pub fn peak(&self) -> f32 {
        self.peak
    }

    /// `margin` of 0.1 means "suggest 10% of headroom above the observed peak."
    pub fn suggested_max_force_nm(&self, margin: f32) -> f32 {
        self.peak * (1.0 + margin)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peak_only_grows_never_shrinks() {
        let mut tracker = PeakTorqueTracker::new();
        for _ in 0..1000 {
            tracker.update(10.0);
        }
        let peak_after_high = tracker.peak();
        assert!(peak_after_high > 9.0, "expected peak to converge near 10.0, got {peak_after_high}");

        for _ in 0..1000 {
            tracker.update(1.0);
        }
        assert_eq!(tracker.peak(), peak_after_high, "peak should never decrease");
    }

    #[test]
    fn a_single_spike_does_not_immediately_set_the_peak() {
        let mut tracker = PeakTorqueTracker::new();
        tracker.update(100.0);
        assert!(tracker.peak() < 5.0, "a single sample shouldn't snap the peak to 100.0, got {}", tracker.peak());
    }

    #[test]
    fn suggested_max_force_applies_the_margin() {
        let mut tracker = PeakTorqueTracker::new();
        for _ in 0..2000 {
            tracker.update(20.0);
        }
        let suggested = tracker.suggested_max_force_nm(0.1);
        assert!((suggested - tracker.peak() * 1.1).abs() < 1e-3);
    }

    #[test]
    fn negative_signals_are_tracked_by_magnitude() {
        let mut tracker = PeakTorqueTracker::new();
        for _ in 0..1000 {
            tracker.update(-15.0);
        }
        assert!(tracker.peak() > 14.0, "expected peak to track magnitude of negative samples, got {}", tracker.peak());
    }
}
