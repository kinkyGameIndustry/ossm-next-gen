//! Per-machine safety limits, set by the owner and kept across restarts.
//!
//! Each limit is a fraction of what the machine can do ([`MotionLimits`](crate::MotionLimits)
//! and the measured rail). The [`MotionController`](crate::MotionController)
//! applies speed, acceleration and depth to every move, whatever sent it
//! (patterns, manual control, Torque recovery, any remote). The stroke limit
//! applies where depth and stroke become positions, in the pattern engine.
//!
//! Lowering a limit takes effect with the next move. Raising one is up to the
//! caller to allow (the WebSocket server only allows it while the machine
//! stands still).

use core::sync::atomic::{AtomicU32, Ordering};

/// Safety limits as fractions (0..1) of the machine's maxima.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SafetyLimits {
    /// Highest velocity, fraction of the machine's max velocity.
    pub speed: f32,
    /// Deepest position, fraction of the range (0 = shallow end).
    pub depth: f32,
    /// Longest stroke, fraction of the range.
    pub stroke: f32,
    /// Highest acceleration, fraction of the machine's max acceleration.
    pub acceleration: f32,
}

impl SafetyLimits {
    /// No limits beyond the machine's own.
    pub const NONE: Self = Self { speed: 1.0, depth: 1.0, stroke: 1.0, acceleration: 1.0 };

    /// The lowest limits that can be set. Lower would make the machine
    /// unusable rather than safer (a depth of 0 holds at the shallow end).
    pub const MIN: Self = Self { speed: 0.05, depth: 0.1, stroke: 0.05, acceleration: 0.05 };

    /// Every limit is a number within [`MIN`](Self::MIN)..=1.
    pub fn valid(&self) -> bool {
        let ok = |value: f32, min: f32| value.is_finite() && (min..=1.0).contains(&value);
        ok(self.speed, Self::MIN.speed)
            && ok(self.depth, Self::MIN.depth)
            && ok(self.stroke, Self::MIN.stroke)
            && ok(self.acceleration, Self::MIN.acceleration)
    }

    /// Whether any limit is higher than in `current`.
    pub fn raises(&self, current: &Self) -> bool {
        self.speed > current.speed
            || self.depth > current.depth
            || self.stroke > current.stroke
            || self.acceleration > current.acceleration
    }
}

impl Default for SafetyLimits {
    fn default() -> Self {
        Self::NONE
    }
}

// f32 bits; 0 = not set (no limit)
static SPEED: AtomicU32 = AtomicU32::new(0);
static DEPTH: AtomicU32 = AtomicU32::new(0);
static STROKE: AtomicU32 = AtomicU32::new(0);
static ACCELERATION: AtomicU32 = AtomicU32::new(0);

fn load(cell: &AtomicU32) -> f32 {
    match cell.load(Ordering::Relaxed) {
        0 => 1.0,
        bits => f32::from_bits(bits),
    }
}

/// The limits in force.
pub fn limits() -> SafetyLimits {
    SafetyLimits {
        speed: load(&SPEED),
        depth: load(&DEPTH),
        stroke: load(&STROKE),
        acceleration: load(&ACCELERATION),
    }
}

/// Put `limits` in force. False (and nothing changes) when they are not
/// [`valid`](SafetyLimits::valid).
pub fn set(limits: SafetyLimits) -> bool {
    if !limits.valid() {
        return false;
    }
    SPEED.store(limits.speed.to_bits(), Ordering::Relaxed);
    DEPTH.store(limits.depth.to_bits(), Ordering::Relaxed);
    STROKE.store(limits.stroke.to_bits(), Ordering::Relaxed);
    ACCELERATION.store(limits.acceleration.to_bits(), Ordering::Relaxed);
    true
}

/// A change to some of the limits.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Update {
    pub speed: Option<f32>,
    pub depth: Option<f32>,
    pub stroke: Option<f32>,
    pub acceleration: Option<f32>,
}

impl Update {
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    /// `current` with the values of this update.
    pub fn apply(&self, current: SafetyLimits) -> SafetyLimits {
        SafetyLimits {
            speed: self.speed.unwrap_or(current.speed),
            depth: self.depth.unwrap_or(current.depth),
            stroke: self.stroke.unwrap_or(current.stroke),
            acceleration: self.acceleration.unwrap_or(current.acceleration),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_every_limit() {
        assert!(SafetyLimits::NONE.valid());
        assert!(SafetyLimits::MIN.valid());
        for bad in [
            SafetyLimits { speed: 0.04, ..SafetyLimits::NONE },
            SafetyLimits { depth: 0.05, ..SafetyLimits::NONE },
            SafetyLimits { stroke: 1.01, ..SafetyLimits::NONE },
            SafetyLimits { acceleration: f32::NAN, ..SafetyLimits::NONE },
            SafetyLimits { speed: f32::INFINITY, ..SafetyLimits::NONE },
            SafetyLimits { depth: -1.0, ..SafetyLimits::NONE },
        ] {
            assert!(!bad.valid(), "{bad:?}");
        }
    }

    #[test]
    fn knows_when_a_change_raises_a_limit() {
        let current = SafetyLimits { speed: 0.5, depth: 0.8, stroke: 0.6, acceleration: 0.3 };
        assert!(!current.raises(&current));
        assert!(!SafetyLimits { speed: 0.4, ..current }.raises(&current));
        assert!(SafetyLimits { speed: 0.4, depth: 0.9, ..current }.raises(&current));
        assert!(SafetyLimits { acceleration: 0.31, ..current }.raises(&current));
        let update = Update { stroke: Some(0.7), ..Update::default() };
        assert!(update.apply(current).raises(&current));
        assert!(Update::default().is_empty());
        assert_eq!(Update::default().apply(current), current);
    }

    // One test touches the globals, so tests running in parallel do not race
    #[test]
    fn invalid_limits_are_not_put_in_force() {
        assert_eq!(limits(), SafetyLimits::NONE);
        let set_to = SafetyLimits { speed: 0.5, depth: 0.7, stroke: 0.4, acceleration: 0.2 };
        assert!(set(set_to));
        assert_eq!(limits(), set_to);
        assert!(!set(SafetyLimits { speed: 0.0, ..SafetyLimits::NONE }));
        assert_eq!(limits(), set_to);
        assert!(set(SafetyLimits::NONE));
        assert_eq!(limits(), SafetyLimits::NONE);
    }
}
