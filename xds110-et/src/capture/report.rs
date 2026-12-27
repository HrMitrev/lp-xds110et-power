//! Terminal progress and summary output for headless capture.

use std::io::Write;
use std::time::Duration;

use super::CaptureStats;
use crate::data_series::fmt_current;

/// Print the single-line live status (overwrites itself).
pub fn print_status(elapsed: Duration, stats: &CaptureStats, rows_written: u64) {
    if stats.total_samples == 0 {
        return;
    }
    eprint!(
        "\r{:9.1} s  {:>13} samples  {:>8} rows  rc={}  min {:>10}  max {:>10}  avg {:>10}   ",
        elapsed.as_secs_f64(),
        stats.total_samples,
        rows_written,
        stats.reconnects,
        fmt_current(stats.cur_min_na),
        fmt_current(stats.cur_max_na),
        fmt_current(stats.cur_avg_na()),
    );
    let _ = std::io::stderr().flush();
}

/// Print the end-of-capture summary.
pub fn print_summary(elapsed: Duration, stats: &CaptureStats, rows_written: u64) {
    eprintln!();
    eprintln!(
        "Capture finished: {} samples, {rows_written} rows written, {} frames lost, {} reconnects",
        stats.total_samples, stats.frames_lost, stats.reconnects
    );
    eprintln!("Elapsed time: {:.2} s", elapsed.as_secs_f64());

    if stats.total_samples > 0 {
        eprintln!(
            "Current: min {}, max {}, avg {}",
            fmt_current(stats.cur_min_na),
            fmt_current(stats.cur_max_na),
            fmt_current(stats.cur_avg_na()),
        );
    }
}
