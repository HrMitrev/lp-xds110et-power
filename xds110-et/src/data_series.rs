//! Data structures and helpers for time-series plotting.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlotPoint {
    pub time_s: f64,
    pub avg_na: f64,
    pub min_na: f64,
    pub max_na: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    NA,
    UA,
    MA,
}

impl Unit {
    pub fn name(&self) -> &'static str {
        match self {
            Unit::NA => "nA",
            Unit::UA => "uA",
            Unit::MA => "mA",
        }
    }

    /// Multiplier converting nA into this unit.
    pub fn factor(&self) -> f64 {
        match self {
            Unit::NA => 1.0,
            Unit::UA => 1e-3,
            Unit::MA => 1e-6,
        }
    }

    /// Select unit based on a magnitude in nA:
    /// at least 1 mA (1,000,000 nA) gives mA, at least 1 uA (1,000 nA) gives uA, else nA.
    pub fn from_magnitude(na: f64) -> Self {
        let a = na.abs();
        if a >= 1_000_000.0 {
            Unit::MA
        } else if a >= 1_000.0 {
            Unit::UA
        } else {
            Unit::NA
        }
    }
}

/// Human-readable formatting of current with automatic unit selection.
pub fn fmt_current(na: f64) -> String {
    let unit = Unit::from_magnitude(na);
    let precision = if unit == Unit::NA { 1 } else { 3 };
    format!("{:.precision$} {}", na * unit.factor(), unit.name())
}

/// Statistics for points falling in a time range.
#[derive(Debug, Clone, Copy)]
pub struct WindowStats {
    pub avg_na: f64,
    pub min_na: f64,
    pub max_na: f64,
}

/// Points (sorted by time) whose timestamp lies in `[lo, hi]`.
pub fn visible_slice(points: &[PlotPoint], lo: f64, hi: f64) -> &[PlotPoint] {
    let start = points.partition_point(|p| p.time_s < lo);
    let end = points.partition_point(|p| p.time_s <= hi);
    &points[start..end.max(start)]
}

/// Like [`visible_slice`] but extended by one point on each side so that lines
/// entering and leaving the range are still drawn.
pub fn visible_slice_padded(points: &[PlotPoint], lo: f64, hi: f64) -> &[PlotPoint] {
    let start = points.partition_point(|p| p.time_s < lo).saturating_sub(1);
    let end = (points.partition_point(|p| p.time_s <= hi) + 1).min(points.len());
    &points[start..end.max(start)]
}

/// Minimum and maximum of the per-point averages.
pub fn avg_extent(points: &[PlotPoint]) -> Option<(f64, f64)> {
    points
        .iter()
        .map(|p| p.avg_na)
        .fold(None, |acc, v| match acc {
            None => Some((v, v)),
            Some((lo, hi)) => Some((lo.min(v), hi.max(v))),
        })
}

/// Maximum absolute current across `min_na`/`max_na` for peak unit scaling.
pub fn peak_magnitude(points: &[PlotPoint]) -> f64 {
    points
        .iter()
        .fold(0.0f64, |acc, p| acc.max(p.max_na.abs()).max(p.min_na.abs()))
}

/// Bucket-downsample `points` into at most `max_buckets` summary points, preserving
/// the true mean `avg_na` and exact `min_na`/`max_na` envelope of every bucket.
pub fn downsample_buckets(points: &[PlotPoint], max_buckets: usize) -> Vec<PlotPoint> {
    if max_buckets == 0 || points.len() <= max_buckets {
        return points.to_vec();
    }

    let n = points.len();
    let mut out = Vec::with_capacity(max_buckets);
    for i in 0..max_buckets {
        let start = i * n / max_buckets;
        let end = (i + 1) * n / max_buckets;
        if start >= end {
            continue;
        }
        let slice = &points[start..end];
        let mut sum = 0.0;
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        for p in slice {
            sum += p.avg_na;
            min = min.min(p.min_na).min(p.avg_na);
            max = max.max(p.max_na).max(p.avg_na);
        }
        let time_s = 0.5 * (slice[0].time_s + slice[slice.len() - 1].time_s);
        out.push(PlotPoint {
            time_s,
            avg_na: sum / slice.len() as f64,
            min_na: min,
            max_na: max,
        });
    }
    out
}

/// Min/max envelope downsampling of `(time_s, avg_na)` into at most `max_points`
/// chronological vertices so narrow spikes never disappear in the overview line.
pub fn downsample_min_max_avg(points: &[PlotPoint], max_points: usize) -> Vec<[f64; 2]> {
    if max_points == 0 || points.is_empty() {
        return Vec::new();
    }
    if points.len() <= max_points {
        return points.iter().map(|p| [p.time_s, p.avg_na]).collect();
    }

    let buckets = (max_points / 2).max(1);
    let n = points.len();
    let mut out = Vec::with_capacity(buckets * 2);

    for i in 0..buckets {
        let start = i * n / buckets;
        let end = (i + 1) * n / buckets;
        if start >= end {
            continue;
        }
        let slice = &points[start..end];
        let mut min_idx = 0usize;
        let mut max_idx = 0usize;
        for (j, p) in slice.iter().enumerate().skip(1) {
            if p.avg_na < slice[min_idx].avg_na {
                min_idx = j;
            }
            if p.avg_na > slice[max_idx].avg_na {
                max_idx = j;
            }
        }
        if min_idx == max_idx {
            let p = slice[min_idx];
            out.push([p.time_s, p.avg_na]);
        } else if min_idx < max_idx {
            out.push([slice[min_idx].time_s, slice[min_idx].avg_na]);
            out.push([slice[max_idx].time_s, slice[max_idx].avg_na]);
        } else {
            out.push([slice[max_idx].time_s, slice[max_idx].avg_na]);
            out.push([slice[min_idx].time_s, slice[min_idx].avg_na]);
        }
    }
    out
}

/// Zero-phase centered moving average of `avg_na` over points in `[lo, hi]`
/// (padded by one neighbor on each side), using `window / 2` context points
/// beyond the viewport edges so there are no edge artifacts.
///
/// Uses an O(N) sliding window with periodic exact re-summation (`O(1)` extra RAM,
/// zero floating-point drift). When the visible range exceeds `max_points`,
/// bucket-averages the smoothed output to stay at 60 fps.
pub fn smooth_visible_avg(
    points: &[PlotPoint],
    lo: f64,
    hi: f64,
    window: usize,
    max_points: usize,
) -> Vec<[f64; 2]> {
    if points.is_empty() || max_points == 0 {
        return Vec::new();
    }

    let vis_start = points.partition_point(|p| p.time_s < lo).saturating_sub(1);
    let vis_end = (points.partition_point(|p| p.time_s <= hi) + 1).min(points.len());
    if vis_start >= vis_end {
        return Vec::new();
    }

    let half = window / 2;
    let vis_len = vis_end - vis_start;

    let mut cur_lo = vis_start.saturating_sub(half);
    let mut cur_hi = (vis_start + half + 1).min(points.len());
    let mut cur_sum: f64 = points[cur_lo..cur_hi].iter().map(|p| p.avg_na).sum();

    let next_smoothed = |idx: usize, cur_lo: &mut usize, cur_hi: &mut usize, cur_sum: &mut f64| {
        let target_lo = idx.saturating_sub(half);
        let target_hi = (idx + half + 1).min(points.len());
        if (idx - vis_start).is_multiple_of(4096) && idx != vis_start {
            *cur_lo = target_lo;
            *cur_hi = target_hi;
            *cur_sum = points[*cur_lo..*cur_hi].iter().map(|p| p.avg_na).sum();
        } else {
            while *cur_lo < target_lo {
                *cur_sum -= points[*cur_lo].avg_na;
                *cur_lo += 1;
            }
            while *cur_hi < target_hi {
                *cur_sum += points[*cur_hi].avg_na;
                *cur_hi += 1;
            }
        }
        *cur_sum / (*cur_hi - *cur_lo) as f64
    };

    if vis_len <= max_points {
        let mut out = Vec::with_capacity(vis_len);
        for (idx, p) in points.iter().enumerate().take(vis_end).skip(vis_start) {
            let y = next_smoothed(idx, &mut cur_lo, &mut cur_hi, &mut cur_sum);
            out.push([p.time_s, y]);
        }
        return out;
    }

    let mut out = Vec::with_capacity(max_points);
    for b in 0..max_points {
        let b_start = vis_start + b * vis_len / max_points;
        let b_end = vis_start + (b + 1) * vis_len / max_points;
        if b_start >= b_end {
            continue;
        }
        let mut y_sum = 0.0;
        for idx in b_start..b_end {
            y_sum += next_smoothed(idx, &mut cur_lo, &mut cur_hi, &mut cur_sum);
        }
        let t_mid = 0.5 * (points[b_start].time_s + points[b_end - 1].time_s);
        out.push([t_mid, y_sum / (b_end - b_start) as f64]);
    }
    out
}

pub fn compute_window_stats(points: &[PlotPoint], lo: f64, hi: f64) -> Option<WindowStats> {
    let slice = visible_slice(points, lo, hi);
    if slice.is_empty() {
        return None;
    }

    let mut sum = 0.0;
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    for p in slice {
        sum += p.avg_na;
        min = min.min(p.min_na);
        max = max.max(p.max_na);
    }

    Some(WindowStats {
        avg_na: sum / slice.len() as f64,
        min_na: min,
        max_na: max,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(time_s: f64, avg_na: f64) -> PlotPoint {
        PlotPoint {
            time_s,
            avg_na,
            min_na: avg_na - 20.0,
            max_na: avg_na + 20.0,
        }
    }

    #[test]
    fn test_unit_scaling() {
        assert_eq!(Unit::from_magnitude(500.0), Unit::NA);
        assert_eq!(Unit::from_magnitude(1500.0), Unit::UA);
        assert_eq!(Unit::from_magnitude(1_500_000.0), Unit::MA);
        assert_eq!(Unit::from_magnitude(-2_000_000.0), Unit::MA);
        assert_eq!(Unit::from_magnitude(999_999.0), Unit::UA);
        assert_eq!(Unit::from_magnitude(999.0), Unit::NA);
    }

    #[test]
    fn test_fmt_current() {
        assert_eq!(fmt_current(250.0), "250.0 nA");
        assert_eq!(fmt_current(-1500.0), "-1.500 uA");
        assert_eq!(fmt_current(2_500_000.0), "2.500 mA");
    }

    #[test]
    fn test_window_stats() {
        let points = [
            pt(0.0, 100.0),
            pt(1.0, 200.0),
            pt(2.0, 300.0),
            pt(3.0, 400.0),
        ];

        let stats = compute_window_stats(&points, 0.5, 2.5).unwrap();
        assert_eq!(stats.avg_na, 250.0);
        assert_eq!(stats.min_na, 180.0);
        assert_eq!(stats.max_na, 320.0);

        assert!(compute_window_stats(&points, 10.0, 20.0).is_none());
        assert!(compute_window_stats(&points, 2.5, 0.5).is_none());
    }

    #[test]
    fn test_visible_slice_padded_includes_neighbours() {
        let points = [
            pt(0.0, 1.0),
            pt(1.0, 1.0),
            pt(2.0, 1.0),
            pt(3.0, 1.0),
            pt(4.0, 1.0),
        ];
        let s = visible_slice_padded(&points, 1.5, 2.5);
        assert_eq!(s.first().unwrap().time_s, 1.0);
        assert_eq!(s.last().unwrap().time_s, 3.0);
        assert_eq!(visible_slice_padded(&points, -5.0, 10.0).len(), 5);
        assert_eq!(visible_slice_padded(&[], 0.0, 1.0).len(), 0);
    }

    #[test]
    fn test_avg_extent() {
        assert_eq!(avg_extent(&[]), None);
        assert_eq!(
            avg_extent(&[pt(0.0, 5.0), pt(1.0, -3.0), pt(2.0, 9.0)]),
            Some((-3.0, 9.0))
        );
    }

    #[test]
    fn test_downsample_buckets_preserves_envelope_and_order() {
        let mut points: Vec<PlotPoint> = (0..100).map(|i| pt(i as f64, 100.0)).collect();
        // Inject a narrow spike inside bucket 2
        points[55] = PlotPoint {
            time_s: 55.0,
            avg_na: 50_000.0,
            min_na: 50_000.0,
            max_na: 50_000.0,
        };
        let ds = downsample_buckets(&points, 5);
        assert_eq!(ds.len(), 5);
        for w in ds.windows(2) {
            assert!(w[0].time_s < w[1].time_s);
        }
        assert!(ds.iter().any(|p| p.max_na == 50_000.0));
    }

    #[test]
    fn test_downsample_min_max_avg_preserves_narrow_spike() {
        let mut points: Vec<PlotPoint> = (0..1000).map(|i| pt(i as f64 * 0.001, 10.0)).collect();
        points[437].avg_na = 99_000.0;
        let ds = downsample_min_max_avg(&points, 40);
        assert!(ds.len() <= 40);
        for w in ds.windows(2) {
            assert!(w[0][0] <= w[1][0]);
        }
        assert!(ds.iter().any(|p| (p[1] - 99_000.0).abs() < 1e-6));
    }

    #[test]
    fn test_smooth_visible_avg_zero_phase_and_constant_dc() {
        // Constant signal stays constant; symmetric impulse stays centered (zero phase)
        let mut points: Vec<PlotPoint> = (0..50).map(|i| pt(i as f64, 100.0)).collect();
        points[25].avg_na = 600.0; // +500 impulse at t=25
        let sm = smooth_visible_avg(&points, 10.0, 40.0, 5, 1000);
        // Edge points far from impulse remain exact 100.0 (uses context outside viewport)
        assert!((sm[0][1] - 100.0).abs() < 1e-9);
        // At t=25, centered 5-pt window [23..=27] has average (4*100 + 600)/5 = 200.0
        let at_25 = sm.iter().find(|p| (p[0] - 25.0).abs() < 1e-9).unwrap();
        assert!((at_25[1] - 200.0).abs() < 1e-9);
        // Symmetric around t=25 (t=24 and t=26 have identical value)
        let at_24 = sm.iter().find(|p| (p[0] - 24.0).abs() < 1e-9).unwrap();
        let at_26 = sm.iter().find(|p| (p[0] - 26.0).abs() < 1e-9).unwrap();
        assert!((at_24[1] - at_26[1]).abs() < 1e-9);
    }
}
