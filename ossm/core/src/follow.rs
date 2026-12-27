//! How far the rod trails its commands when nothing holds it.
//!
//! A drive only moves because it is behind: the faster it goes, the further.
//! With a soft position gain that is several times the distance that counts
//! as resistance. [`Follower`] predicts where a free rod is, so what is left
//! is resistance (or a Force too low for the speed).
//!
//! The drive reaches each command with a first-order lag that goes with its
//! position gain. Measured on a 57AIM with every pattern, 60 to 600 mm/s and
//! Force 20 to 100%: a delay of 8 ms and a lag of 45 ms at position gain 1250,
//! 22 ms at 2500 and 14 ms at 5000, whatever the Force. A free rod then trails
//! by 4 mm at 60 mm/s and 38 mm at 600 mm/s, of which this leaves about
//! 0.5 mm unexplained up to 300 mm/s and 3 mm at 600 mm/s. The lag is corrected
//! while running, within limits, so that resistance cannot be learned as normal.
//!
//! In `f32`: the ESP32-S3 has no hardware for `f64`, and this runs every update.
use num_traits::float::Float;

use crate::tuning::Gains;

/// From sending a command until the drive acts on it (µs).
const DELAY_US: u64 = 8_000;
/// The lag (s) times the position gain, as the 57AIM's register holds it.
const LAG_GAIN: f32 = 56.25;
/// The lag for drives that do not tell their gains (s).
const LAG_UNKNOWN: f32 = 0.045;
/// Updates between two corrections of the lag, and the largest one (s).
const LEARN_UPDATES: u32 = 200;
const LEARN_STEP: f32 = 0.002;
/// Distance that is never resistance: a fixed part (mm), and one that grows
/// with speed (s): at 600 mm/s the 57AIM trails about 5 ms more than at low speed.
const QUIET_MM: f32 = 0.5;
const QUIET_S: f32 = 0.005;
/// Commands waiting for the delay: enough at 200 per second.
const WAITING: usize = 4;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Follower {
    /// Lag expected from the gains (s), and the corrected one.
    expected: f32,
    lag: f32,
    /// Where a free rod is (mm), and the command it is heading for.
    free: f32,
    heading: f32,
    /// How `free` changes with the lag (mm/s).
    slope: f32,
    at_us: u64,
    /// Commands sent but not acted on yet: when they take effect, and where.
    waiting: [(u64, f32); WAITING],
    count: usize,
    newest: f64,
    /// Whether the prediction started from where the rod is.
    known: bool,
    /// Sums for the next correction.
    sum_rs: f32,
    sum_ss: f32,
    sum_rr: f32,
    samples: u32,
}

impl Follower {
    pub fn new(mm: f64) -> Self {
        Self {
            expected: LAG_UNKNOWN,
            lag: LAG_UNKNOWN,
            free: mm as f32,
            heading: mm as f32,
            slope: 0.0,
            at_us: 0,
            waiting: [(0, 0.0); WAITING],
            count: 0,
            newest: mm,
            known: false,
            sum_rs: 0.0,
            sum_ss: 0.0,
            sum_rr: 0.0,
            samples: 0,
        }
    }

    /// The drive now runs with these gains.
    pub fn set_gains(&mut self, gains: Option<Gains>) {
        let expected = gains
            .filter(|g| g.position_p > 0)
            .map_or(LAG_UNKNOWN, |g| (LAG_GAIN / f32::from(g.position_p)).clamp(0.005, 0.15));
        if expected != self.expected {
            self.expected = expected;
            self.lag = expected;
            self.forget();
        }
    }

    /// Starts over: the rod is at `actual` and was sent to `command`.
    pub fn restart(&mut self, actual: f64, command: f64, now: u64) {
        self.free = actual as f32;
        self.heading = command as f32;
        self.newest = command;
        self.known = true;
        self.slope = 0.0;
        self.at_us = now;
        self.count = 0;
        self.forget();
    }

    fn forget(&mut self) {
        (self.sum_rs, self.sum_ss, self.sum_rr, self.samples) = (0.0, 0.0, 0.0, 0);
    }

    /// `mm` was sent to the drive just now.
    pub fn sent(&mut self, mm: f64, now: u64) {
        if self.count == WAITING {
            self.next_command();
        }
        self.waiting[self.count] = (now + DELAY_US, mm as f32);
        self.count += 1;
        self.newest = mm;
    }

    /// The motor was off or homed: the rod may be anywhere.
    pub fn lose(&mut self) {
        self.known = false;
    }

    /// Whether the prediction goes on from `command`. If not, it needs a
    /// [`restart`](Self::restart).
    pub fn follows(&self, command: f64) -> bool {
        self.known && self.newest == command
    }

    fn next_command(&mut self) {
        let (at, mm) = self.waiting[0];
        self.relax(at);
        self.heading = mm;
        self.waiting.copy_within(1.., 0);
        self.count -= 1;
    }

    fn relax(&mut self, until: u64) {
        let dt = until.saturating_sub(self.at_us) as f32 / 1e6;
        if dt == 0.0 {
            return;
        }
        let keep = Float::exp(-dt / self.lag);
        let behind = self.heading - self.free;
        self.slope = self.slope * keep - behind * keep * dt / (self.lag * self.lag);
        self.free = self.heading - behind * keep;
        self.at_us = until;
    }

    /// Moves the prediction on to `now`.
    pub fn advance(&mut self, now: u64) {
        while self.count > 0 && self.waiting[0].0 <= now {
            self.next_command();
        }
        self.relax(now);
    }

    /// How far the rod is from where it can be without resistance (mm,
    /// positive when it is short of an increasing position). A drive that
    /// follows more closely than predicted is not held by anything.
    pub fn excess(&self, actual: f64) -> f64 {
        let free = f64::from(self.free);
        actual.clamp(free.min(self.newest), free.max(self.newest)) - actual
    }

    /// How far a free rod is behind its commands at this speed (mm).
    pub fn trailing(&self, speed: f64) -> f64 {
        speed * (f64::from(self.lag) + DELAY_US as f64 / 1e6)
    }

    /// Part of the excess that only comes with speed (mm).
    fn allowance(&self) -> f32 {
        QUIET_S * (self.heading - self.free).abs() / self.lag
    }

    /// Whether an excess is a possible resistance event.
    pub fn resisted(&self, excess: f64, error_mm: f64) -> bool {
        excess.abs() as f32 >= error_mm as f32 + self.allowance()
    }

    /// Resistance from 0 (moves freely) to 1 (Torque reacts).
    pub fn resistance(&self, excess: f64, error_mm: f64) -> f32 {
        let over = excess.abs() as f32 - self.allowance() - QUIET_MM;
        (over / (error_mm as f32 - QUIET_MM)).clamp(0.0, 1.0)
    }

    /// Corrects the lag from a measured position of a free stroke.
    pub fn learn(&mut self, actual: f64) {
        let rest = actual as f32 - self.free;
        self.sum_rs += rest * self.slope;
        self.sum_ss += self.slope * self.slope;
        self.sum_rr += rest * rest;
        self.samples += 1;
        if self.samples < LEARN_UPDATES {
            return;
        }
        // Only with enough movement, and when a different lag explains most
        // of the difference: resistance has another shape
        let moved = self.sum_ss > 400.0 * self.samples as f32;
        if moved && self.sum_rs * self.sum_rs > 0.5 * self.sum_ss * self.sum_rr {
            let step = (self.sum_rs / self.sum_ss).clamp(-LEARN_STEP, LEARN_STEP);
            let room = 0.004 + 0.15 * self.expected;
            self.lag = (self.lag + step).clamp((self.expected - room).max(0.002), self.expected + room);
        }
        self.forget();
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::{vec, vec::Vec};

    const GAINS: Gains = Gains { speed_p: 3000, speed_i: 10, position_p: 1250 };

    /// A drive with this lag (s) and a wall, stepped every 0.5 ms.
    struct Rod {
        lag: f64,
        at: f64,
        heading: f64,
        sent: Vec<(u64, f64)>,
        wall: f64,
    }

    impl Rod {
        fn run(&mut self, from: u64, to: u64) {
            for t in (from..to).step_by(500) {
                while self.sent.first().is_some_and(|c| c.0 + DELAY_US <= t) {
                    self.heading = self.sent.remove(0).1;
                }
                self.at += (self.heading - self.at) * (1.0 - (-0.0005 / self.lag).exp());
                self.at = self.at.min(self.wall);
            }
        }
    }

    /// Strokes of 120 mm with this peak speed. Returns the largest excess and
    /// resistance of the second half, and the follower.
    fn strokes(lag: f64, speed: f64, step_us: u64, seconds: u64, wall: f64) -> (f64, f64, Follower) {
        let mut f = Follower::new(40.0);
        f.set_gains(Some(GAINS));
        let mut rod = Rod { lag, at: 40.0, heading: 40.0, sent: vec![], wall };
        f.restart(40.0, 40.0, 0);
        let (mut excess, mut resistance) = (0.0f64, 0.0f64);
        let w = speed / 60.0;
        let steps = seconds * 1_000_000 / step_us;
        for i in 1..=steps {
            let now = i * step_us;
            rod.run(now - step_us, now);
            f.advance(now);
            if now > seconds * 500_000 {
                excess = excess.max(f.excess(rod.at).abs());
                resistance = resistance.max(f64::from(f.resistance(f.excess(rod.at), 3.0)));
            }
            if !f.resisted(f.excess(rod.at), 3.0) {
                f.learn(rod.at);
            }
            let mm = 100.0 - 60.0 * (w * now as f64 / 1e6).cos();
            f.sent(mm, now);
            rod.sent.push((now, mm));
        }
        (excess, resistance, f)
    }

    #[test]
    fn a_free_rod_has_no_resistance_at_any_speed_and_rate() {
        for step_us in [5_000, 10_000] {
            for speed in [20.0, 150.0, 300.0, 600.0] {
                let (excess, resistance, _) = strokes(0.045, speed, step_us, 5, f64::INFINITY);
                assert!(excess < 0.3, "{speed} mm/s: {excess}");
                assert_eq!(resistance, 0.0);
            }
        }
    }

    #[test]
    fn learns_a_lag_that_differs_a_little() {
        for lag in [0.037, 0.053] {
            let (excess, resistance, f) = strokes(lag, 300.0, 10_000, 30, f64::INFINITY);
            assert!((f64::from(f.lag) - lag).abs() < 0.001, "{lag}: {}", f.lag);
            assert!(excess < 0.3 && resistance == 0.0);
        }
        // Far more than the gains explain is not taken for normal
        let (_, resistance, f) = strokes(0.12, 300.0, 10_000, 20, f64::INFINITY);
        assert!(f.lag < 0.056 && resistance == 1.0);
    }

    #[test]
    fn a_wall_is_resistance() {
        for speed in [20.0, 150.0, 300.0] {
            let (_, resistance, f) = strokes(0.045, speed, 10_000, 20, 130.0);
            assert_eq!(resistance, 1.0);
            assert!((f.lag - 0.045).abs() < 0.0108);
        }
    }

    #[test]
    fn a_stiffer_drive_is_not_resistance() {
        let mut f = Follower::new(50.0);
        assert!(!f.follows(50.0));
        f.restart(50.0, 50.0, 0);
        assert!(f.follows(50.0) && !f.follows(51.0));
        for i in 1..100 {
            let now = i * 10_000;
            f.advance(now);
            assert_eq!(f.excess(f.newest), 0.0);
            f.sent(50.0 + i as f64, now);
        }
        // Standing still, a push by hand shows in full
        f.advance(2_000_000);
        assert!((f.excess(146.0) - 3.0).abs() < 1e-6);
        assert!(f.resisted(3.0 + 1e-6, 3.0) && !f.resisted(-2.5, 3.0));
        assert!((f.resistance(1.75, 3.0) - 0.5).abs() < 1e-3);
    }

    #[test]
    fn expects_the_lag_of_the_gains() {
        let mut f = Follower::new(0.0);
        f.set_gains(Some(GAINS));
        assert_eq!(f.lag, 0.045);
        f.set_gains(Some(Gains { position_p: 5000, ..GAINS }));
        assert_eq!(f.lag, 0.01125);
        f.set_gains(None);
        assert_eq!(f.lag, LAG_UNKNOWN);
    }
}
