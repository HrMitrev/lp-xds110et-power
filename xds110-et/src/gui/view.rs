//! Pure helpers for manipulating plot view ranges (no UI dependencies).

/// Smallest time span (seconds) the detail view may be zoomed or resized to (~2.5 samples).
pub const MIN_SPAN_S: f64 = 1e-5;
/// A view whose right edge is within this many seconds of the data end counts as "following live".
pub const END_TOLERANCE_S: f64 = 0.2;

/// Clamp that, unlike `f64::clamp`, tolerates `lo > hi` (the upper bound wins).
pub fn clamp_lenient(v: f64, lo: f64, hi: f64) -> f64 {
    v.max(lo).min(hi)
}

/// Scale `[lo, hi]` around `center` by `factor` (>1 zooms in).
/// Returns the input unchanged if the result would be degenerate or non-finite.
pub fn zoom_range([lo, hi]: [f64; 2], center: f64, factor: f64, min_span: f64) -> [f64; 2] {
    if !(factor.is_finite() && factor > 0.0) {
        return [lo, hi];
    }
    let new_lo = center - (center - lo) / factor;
    let new_hi = center + (hi - center) / factor;
    let span = new_hi - new_lo;
    if span.is_finite() && span >= min_span {
        [new_lo, new_hi]
    } else {
        [lo, hi]
    }
}

/// Move `[lo, hi]` by `delta`, keeping its span and staying inside `[full_lo, full_hi]`.
pub fn slide_range([lo, hi]: [f64; 2], delta: f64, full_lo: f64, full_hi: f64) -> [f64; 2] {
    let span = hi - lo;
    let mut new_lo = lo + delta;
    let mut new_hi = hi + delta;
    if new_lo < full_lo {
        new_lo = full_lo;
        new_hi = (full_lo + span).min(full_hi);
    }
    if new_hi > full_hi {
        new_hi = full_hi;
        new_lo = (full_hi - span).max(full_lo);
    }
    [new_lo, new_hi]
}

/// Interpret mouse wheel / pinch input as `(x_zoom, y_zoom)` factors.
/// With Ctrl held the Y axis is zoomed, otherwise the X axis.
pub fn wheel_zoom(ctrl: bool, zoom_delta: f32, scroll_y: f32) -> (f64, f64) {
    const WHEEL_STEP: f64 = 1.15;
    let pinch = ((zoom_delta - 1.0).abs() > 0.001).then_some(zoom_delta as f64);
    let wheel = (scroll_y.abs() > 0.1).then_some(if scroll_y > 0.0 {
        WHEEL_STEP
    } else {
        1.0 / WHEEL_STEP
    });

    if ctrl {
        (1.0, pinch.or(wheel).unwrap_or(1.0))
    } else {
        (wheel.or(pinch).unwrap_or(1.0), 1.0)
    }
}

/// Whether a view with right edge `hi` is following the end of the data.
pub fn is_at_end(hi: f64, full_hi: f64) -> bool {
    hi >= full_hi - END_TOLERANCE_S
}

/// Stabilize auto-Y bounds during live streaming to prevent high-frequency vertical jiggle.
///
/// Returns `(new_range_na, changed)`:
/// - When `current` is `None`, snaps immediately to `[data_lo, data_hi]` with 15% headroom.
/// - Expands immediately if the signal approaches within 3% of the current bounds (never clips).
/// - Shrinks or recenters only once `cooldown_elapsed` is true AND the signal has shrunk
///   below 50% of the current span or drifted more than 20% off-center.
pub fn stabilize_y_range(
    current: Option<[f64; 2]>,
    data_lo: f64,
    data_hi: f64,
    cooldown_elapsed: bool,
) -> ([f64; 2], bool) {
    let data_span = (data_hi - data_lo).abs();
    let margin = if data_span > 1.0 {
        data_span * 0.15
    } else {
        500.0
    };
    let fitted = [data_lo - margin, data_hi + margin];

    let Some([cur_lo, cur_hi]) = current else {
        return (fitted, true);
    };

    let cur_span = (cur_hi - cur_lo).max(1.0);
    let edge_pad = cur_span * 0.03;

    // Signal approaching or exceeding current bounds: expand immediately so nothing clips.
    if data_lo < cur_lo + edge_pad || data_hi > cur_hi - edge_pad {
        let disjoint = data_lo > cur_hi || data_hi < cur_lo;
        let next = if disjoint {
            fitted
        } else {
            [cur_lo.min(fitted[0]), cur_hi.max(fitted[1])]
        };
        return (next, true);
    }

    if !cooldown_elapsed {
        return ([cur_lo, cur_hi], false);
    }

    let target_span = (fitted[1] - fitted[0]).max(1.0);
    let cur_mid = 0.5 * (cur_lo + cur_hi);
    let target_mid = 0.5 * (fitted[0] + fitted[1]);
    let too_wide = target_span < cur_span * 0.50;
    let off_center = (target_mid - cur_mid).abs() > cur_span * 0.20;

    if too_wide || off_center {
        (fitted, true)
    } else {
        ([cur_lo, cur_hi], false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_zoom_keeps_center_fixed() {
        let [lo, hi] = zoom_range([0.0, 10.0], 5.0, 2.0, MIN_SPAN_S);
        assert_eq!([lo, hi], [2.5, 7.5]);
    }

    #[test]
    fn test_zoom_refuses_degenerate_ranges() {
        assert_eq!(
            zoom_range([0.0, 0.1], 0.05, 20_000.0, MIN_SPAN_S),
            [0.0, 0.1]
        );
        assert_eq!(
            zoom_range([0.0, 1.0], 0.5, f64::NAN, MIN_SPAN_S),
            [0.0, 1.0]
        );
        assert_eq!(zoom_range([0.0, 1.0], 0.5, 0.0, MIN_SPAN_S), [0.0, 1.0]);
    }

    #[test]
    fn test_slide_clamps_and_preserves_span() {
        assert_eq!(slide_range([2.0, 4.0], -5.0, 0.0, 10.0), [0.0, 2.0]);
        assert_eq!(slide_range([2.0, 4.0], 20.0, 0.0, 10.0), [8.0, 10.0]);
        assert_eq!(slide_range([2.0, 4.0], 1.0, 0.0, 10.0), [3.0, 5.0]);
    }

    #[test]
    fn test_clamp_lenient_does_not_panic_on_inverted_bounds() {
        assert_eq!(clamp_lenient(5.0, 3.0, 1.0), 1.0);
        assert_eq!(clamp_lenient(5.0, 0.0, 10.0), 5.0);
    }

    #[test]
    fn test_wheel_zoom_axis_selection() {
        assert_eq!(wheel_zoom(false, 1.0, 5.0), (1.15, 1.0));
        assert_eq!(wheel_zoom(true, 1.0, -5.0), (1.0, 1.0 / 1.15));
        assert_eq!(wheel_zoom(false, 1.0, 0.0), (1.0, 1.0));
    }

    #[test]
    fn test_stabilize_y_range_holds_steady_on_small_jiggle() {
        let (r0, changed0) = stabilize_y_range(None, 0.0, 1000.0, false);
        assert!(changed0);
        // Small fluctuation well inside current bounds: held even after cooldown
        let (r1, changed1) = stabilize_y_range(Some(r0), 50.0, 950.0, true);
        assert!(!changed1);
        assert_eq!(r1, r0);

        // Spike exceeding current bounds: expands immediately even before cooldown
        let (r2, changed2) = stabilize_y_range(Some(r0), 0.0, 5000.0, false);
        assert!(changed2);
        assert!(r2[1] > 5000.0);

        // After spike leaves, holds during cooldown, then shrinks once cooldown elapses
        let (r3, changed3) = stabilize_y_range(Some(r2), 0.0, 1000.0, false);
        assert!(!changed3);
        assert_eq!(r3, r2);
        let (r4, changed4) = stabilize_y_range(Some(r2), 0.0, 1000.0, true);
        assert!(changed4);
        assert!(r4[1] < 2000.0);
    }
}
