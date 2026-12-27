//! Decimates the raw sample stream into low-rate points for live plotting.

use crate::config::SAMPLE_RATE_HZ;
use crate::data_series::PlotPoint;

/// Number of hardware samples per live GUI plot point (20 ms @ 256 kS/s = 50 Hz refresh)
const SAMPLES_PER_GUI_POINT: u64 = 5120;

pub struct GuiDecimator {
    start_sample: u64,
    n: u64,
    sum: i64,
    min: i32,
    max: i32,
}

impl GuiDecimator {
    /// `start_sample` is the global timeline index of the first sample that will be pushed.
    pub fn new(start_sample: u64) -> Self {
        Self {
            start_sample,
            n: 0,
            sum: 0,
            min: i32::MAX,
            max: i32::MIN,
        }
    }

    fn finish_window(&mut self, offset: f64, slope: f64) -> PlotPoint {
        let cur = |adc: f64| (adc - offset) * slope;
        PlotPoint {
            time_s: self.start_sample as f64 / SAMPLE_RATE_HZ as f64,
            avg_na: cur(self.sum as f64 / self.n as f64),
            min_na: cur(self.min as f64),
            max_na: cur(self.max as f64),
        }
    }

    /// Accumulate one ADC sample; returns a finished point once enough samples are collected.
    pub fn push(&mut self, adc: i32, offset: f64, slope: f64) -> Option<PlotPoint> {
        self.n += 1;
        self.sum += adc as i64;
        self.min = self.min.min(adc);
        self.max = self.max.max(adc);

        if self.n < SAMPLES_PER_GUI_POINT {
            return None;
        }

        let point = self.finish_window(offset, slope);
        *self = Self::new(self.start_sample + self.n);
        Some(point)
    }

    /// Flush any partial window before a lost-frame gap and advance the timeline
    /// so GUI timestamps remain strictly monotonic and synchronized with the CSV log.
    pub fn advance_gap(&mut self, gap_samples: u64, offset: f64, slope: f64) -> Option<PlotPoint> {
        let emitted = (self.n > 0).then(|| self.finish_window(offset, slope));
        let next_start = self.start_sample + self.n + gap_samples;
        *self = Self::new(next_start);
        emitted
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_emits_one_point_per_window_and_advances_time() {
        let mut d = GuiDecimator::new(SAMPLE_RATE_HZ as u64);
        let mut points = Vec::new();
        for i in 0..(2 * SAMPLES_PER_GUI_POINT) {
            let adc = if i % SAMPLES_PER_GUI_POINT == 0 {
                110
            } else {
                100
            };
            points.extend(d.push(adc, 100.0, 10.0));
        }
        assert_eq!(points.len(), 2);
        assert_eq!(points[0].time_s, 1.0);
        assert_eq!(points[0].min_na, 0.0);
        assert_eq!(points[0].max_na, 100.0);
        assert_eq!(
            points[1].time_s,
            1.0 + SAMPLES_PER_GUI_POINT as f64 / SAMPLE_RATE_HZ as f64
        );
    }

    #[test]
    fn test_advance_gap_flushes_partial_and_keeps_monotonic_time() {
        let mut d = GuiDecimator::new(0);
        for _ in 0..100 {
            assert!(d.push(110, 100.0, 10.0).is_none());
        }
        let partial = d
            .advance_gap(SAMPLE_RATE_HZ as u64, 100.0, 10.0)
            .expect("partial window should flush");
        assert_eq!(partial.time_s, 0.0);
        assert_eq!(partial.avg_na, 100.0);

        let mut next = None;
        for _ in 0..SAMPLES_PER_GUI_POINT {
            next = d.push(120, 100.0, 10.0);
        }
        let p = next.expect("next window should emit");
        let expected_t = (100 + SAMPLE_RATE_HZ as u64) as f64 / SAMPLE_RATE_HZ as f64;
        assert!((p.time_s - expected_t).abs() < 1e-12);
    }
}
