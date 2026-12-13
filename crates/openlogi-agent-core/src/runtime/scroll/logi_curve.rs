//! 1:1 port of Logi Options+'s macOS `wheel_mouse_handler.mm` scroll curve.
//!
//! Converts each HID++ `0x2121` hi-res wheel report directly into continuous
//! macOS pixel deltas using the exact velocity-smoothed 5-point piecewise
//! linear acceleration curve from `logioptionsplus_agent`:
//!
//! - `inches_per_notch = 7 / 54` (`1 / 7.714285714285714`)
//! - `period = clamp(elapsed, 0.008, 0.100)` s (idle `>= 0.100` s resets EMA)
//! - `wips = inches / period`
//! - `smoo = smoo * 0.95 + |wips| * 0.05`
//! - `scroll_x = [0.0, 0.3, 0.6, 60.0, 120.0]` IPS
//! - `scroll_y = [1.0, 1.0, 12.0, 12.0, 6.0]`
//! - `gain_y[i] = 1.0 + (scroll_y[i] - 1.0) * (0.5 * sensitivity)`
//! - `pixels = inches * 100.0 * lerp(smoo, scroll_x, gain_y)`

use std::time::Instant;

/// Physical wheel circumference travel per ratchet notch (`1 / (54/7)` inches).
const INCHES_PER_NOTCH: f64 = 7.0 / 54.0;
/// Lower clamp for report period (8 ms).
const MIN_PERIOD_SECS: f64 = 0.008;
/// Upper clamp / idle reset threshold for report period (100 ms).
const MAX_PERIOD_SECS: f64 = 0.100;
/// Exponential moving average weights for wheel speed (`|wips|`).
const EMA_PREV_WEIGHT: f64 = 0.95;
const EMA_NEW_WEIGHT: f64 = 0.05;
/// Screen DPI constant from `-[wheel_mouse_handler init]` (`0x64 = 100`).
const SCREEN_DPI: f64 = 100.0;
/// Default `scrollingSpeed` from `-[wheel_mouse_handler init]` (`0.5`).
const DEFAULT_SCROLLING_SPEED: f64 = 0.5;

/// Breakpoints (wheel inches per second) from `scroll_x`.
const SCROLL_X: [f64; 5] = [0.0, 0.3, 0.6, 60.0, 120.0];
/// Raw gain multipliers before `scrollingSpeed` scaling from `scroll_y`.
const SCROLL_Y: [f64; 5] = [1.0, 1.0, 12.0, 12.0, 6.0];

/// Per-wheel state matching `wheel_mouse_handler` on macOS.
#[derive(Default)]
pub(super) struct LogiWheelCurve {
    last_at: Option<Instant>,
    smoothed_wips: f64,
}

impl LogiWheelCurve {
    /// Convert one hi-res wheel report into continuous macOS scroll pixels.
    ///
    /// `impulse_y` carries the signed sensitivity-scaled notch delta (sign
    /// already accounts for `invert_scroll` and OS natural scrolling), while
    /// `notches` is the raw signed notch count (`delta / per_notch`).
    pub(super) fn step(&mut self, impulse_y: f64, notches: f64, at: Instant) -> f64 {
        if !impulse_y.is_finite() || !notches.is_finite() || notches == 0.0 || impulse_y == 0.0 {
            return 0.0;
        }

        let period = match self.last_at {
            None => {
                self.smoothed_wips = 0.0;
                MAX_PERIOD_SECS
            }
            Some(prev) => {
                let elapsed = at.saturating_duration_since(prev).as_secs_f64();
                if elapsed >= MAX_PERIOD_SECS {
                    self.smoothed_wips = 0.0;
                    MAX_PERIOD_SECS
                } else if elapsed < MIN_PERIOD_SECS {
                    MIN_PERIOD_SECS
                } else {
                    elapsed
                }
            }
        };
        self.last_at = Some(at);

        let inches = notches.abs() * INCHES_PER_NOTCH;
        let wips = inches / period;
        self.smoothed_wips = self.smoothed_wips * EMA_PREV_WEIGHT + wips * EMA_NEW_WEIGHT;

        let sensitivity = (impulse_y / notches).abs();
        let scrolling_speed = DEFAULT_SCROLLING_SPEED * sensitivity;
        let gain = eval_accel_curve(self.smoothed_wips, scrolling_speed);

        // `period * (gain * wips * SCREEN_DPI)` simplifies to `inches * SCREEN_DPI * gain`.
        inches * SCREEN_DPI * gain * impulse_y.signum()
    }
}

fn eval_accel_curve(smoothed_wips: f64, scrolling_speed: f64) -> f64 {
    let scaled_y = |i: usize| 1.0 + (SCROLL_Y[i] - 1.0) * scrolling_speed;
    if smoothed_wips <= SCROLL_X[0] {
        return scaled_y(0);
    }
    for i in 1..SCROLL_X.len() {
        if smoothed_wips < SCROLL_X[i] {
            let t = (smoothed_wips - SCROLL_X[i - 1]) / (SCROLL_X[i] - SCROLL_X[i - 1]);
            let y0 = scaled_y(i - 1);
            let y1 = scaled_y(i);
            return y0 + t * (y1 - y0);
        }
    }
    scaled_y(SCROLL_X.len() - 1)
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use super::{INCHES_PER_NOTCH, LogiWheelCurve, SCREEN_DPI, eval_accel_curve};

    #[test]
    fn accel_curve_matches_logi_options_plus_breakpoints() {
        assert!((eval_accel_curve(0.0, 0.5) - 1.0).abs() < 1e-12);
        assert!((eval_accel_curve(0.3, 0.5) - 1.0).abs() < 1e-12);
        assert!((eval_accel_curve(0.45, 0.5) - 3.75).abs() < 1e-12);
        assert!((eval_accel_curve(0.6, 0.5) - 6.5).abs() < 1e-12);
        assert!((eval_accel_curve(60.0, 0.5) - 6.5).abs() < 1e-12);
        assert!((eval_accel_curve(90.0, 0.5) - 5.0).abs() < 1e-12);
        assert!((eval_accel_curve(120.0, 0.5) - 3.5).abs() < 1e-12);
        assert!((eval_accel_curve(200.0, 0.5) - 3.5).abs() < 1e-12);
    }

    #[test]
    fn slow_single_tick_produces_precise_pixels_and_fast_spin_accelerates() {
        let mut curve = LogiWheelCurve::default();
        let t0 = Instant::now();

        // Single hi-res tick (1/8 notch) after idle: gain = 1.0x (~1.62 px).
        let slow = curve.step(0.125, 0.125, t0);
        assert!((slow - 0.125 * INCHES_PER_NOTCH * SCREEN_DPI).abs() < 1e-9);

        // Sustained brisk scroll: 1/8 notch every 8ms (~15.6 notches/s, ~2.0 IPS).
        let mut t = t0;
        let mut last = 0.0;
        for _ in 0..80 {
            t += Duration::from_millis(8);
            last = curve.step(0.125, 0.125, t);
        }
        // At smoo >= 0.6 IPS, gain saturates at 6.5x (~10.53 px per 1/8 notch).
        let expected_fast = 0.125 * INCHES_PER_NOTCH * SCREEN_DPI * 6.5;
        assert!((last - expected_fast).abs() < 1e-6, "got {last}, expected {expected_fast}");

        // Pause >= 100ms resets EMA back to slow precision (1.0x).
        t += Duration::from_millis(120);
        let after_pause = curve.step(-0.125, -0.125, t);
        assert!((after_pause + 0.125 * INCHES_PER_NOTCH * SCREEN_DPI).abs() < 1e-9);
    }
}
