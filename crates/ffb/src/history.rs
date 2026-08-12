const CAPACITY: usize = 32;

#[derive(Debug, Clone, Copy)]
struct Sample {
    value: f32,
    timestamp_ms: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct TorqueHistory {
    samples: [Sample; CAPACITY],
    write_index: usize,
    count: usize,
}

impl TorqueHistory {
    pub fn new() -> Self {
        Self {
            samples: [Sample { value: 0.0, timestamp_ms: 0.0 }; CAPACITY],
            write_index: 0,
            count: 0,
        }
    }

    pub fn push(&mut self, value: f32, timestamp_ms: f64) {
        let mut timestamp_ms = timestamp_ms;

        if self.count > 0 {
            let last_index = (self.write_index + CAPACITY - 1) % CAPACITY;
            let last_timestamp_ms = self.samples[last_index].timestamp_ms;
            if timestamp_ms <= last_timestamp_ms {
                timestamp_ms = last_timestamp_ms + 0.001;
            }
        }

        self.samples[self.write_index] = Sample { value, timestamp_ms };
        self.write_index = (self.write_index + 1) % CAPACITY;
        self.count = (self.count + 1).min(CAPACITY);
    }

    pub fn latest(&self) -> f32 {
        if self.count == 0 {
            return 0.0;
        }
        let latest_index = (self.write_index + CAPACITY - 1) % CAPACITY;
        self.samples[latest_index].value
    }

    pub fn sample(&self, timestamp_ms: f64) -> f32 {
        if self.count == 0 {
            return 0.0;
        }

        let oldest_index = (self.write_index + CAPACITY - self.count) % CAPACITY;
        let mut previous = self.samples[oldest_index];

        if timestamp_ms <= previous.timestamp_ms {
            return previous.value;
        }

        for i in 1..self.count {
            let current_index = (oldest_index + i) % CAPACITY;
            let current = self.samples[current_index];

            if timestamp_ms <= current.timestamp_ms {
                let interval_ms = current.timestamp_ms - previous.timestamp_ms;
                if interval_ms <= 0.000_001 {
                    return current.value;
                }
                let lerp_factor = ((timestamp_ms - previous.timestamp_ms) / interval_ms) as f32;
                return previous.value + (current.value - previous.value) * lerp_factor;
            }

            previous = current;
        }

        self.latest()
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

impl Default for TorqueHistory {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_history_samples_as_zero() {
        let history = TorqueHistory::new();
        assert_eq!(history.sample(1000.0), 0.0);
        assert_eq!(history.latest(), 0.0);
    }

    #[test]
    fn single_sample_holds_flat_in_both_directions() {
        let mut history = TorqueHistory::new();
        history.push(5.0, 100.0);
        assert_eq!(history.sample(0.0), 5.0);
        assert_eq!(history.sample(100.0), 5.0);
        assert_eq!(history.sample(1000.0), 5.0);
    }

    #[test]
    fn interpolates_linearly_between_two_samples() {
        let mut history = TorqueHistory::new();
        history.push(0.0, 0.0);
        history.push(10.0, 100.0);

        assert_eq!(history.sample(0.0), 0.0);
        assert_eq!(history.sample(50.0), 5.0);
        assert_eq!(history.sample(100.0), 10.0);
    }

    #[test]
    fn holds_latest_value_past_the_newest_sample() {
        let mut history = TorqueHistory::new();
        history.push(0.0, 0.0);
        history.push(10.0, 100.0);

        assert_eq!(history.sample(150.0), 10.0);
    }

    #[test]
    fn duplicate_or_non_increasing_timestamps_are_nudged_forward() {
        let mut history = TorqueHistory::new();
        history.push(1.0, 100.0);
        history.push(2.0, 100.0);
        history.push(3.0, 50.0);

        assert_eq!(history.latest(), 3.0);
    }

    #[test]
    fn wraps_around_capacity_without_corrupting_recent_samples() {
        let mut history = TorqueHistory::new();
        for i in 0..(CAPACITY * 2) {
            history.push(i as f32, i as f64 * 10.0);
        }
        let newest_ts = (CAPACITY * 2 - 1) as f64 * 10.0;
        assert_eq!(history.sample(newest_ts), (CAPACITY * 2 - 1) as f32);
    }

    #[test]
    fn reset_clears_history_back_to_empty() {
        let mut history = TorqueHistory::new();
        history.push(5.0, 100.0);
        history.reset();
        assert_eq!(history.sample(100.0), 0.0);
    }
}
