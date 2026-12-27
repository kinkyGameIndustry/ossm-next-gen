use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use ossm::safety::SafetyLimits;

/// The depth, stroke, speed and sensation the user has chosen for the
/// running pattern.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PatternState {
    /// Maximum depth as a fraction of the machine range (0.0–1.0).
    pub depth: f64,
    /// Stroke length as a fraction of the machine range (0.0–1.0), limited
    /// to `depth`. Shallowest point = `depth - stroke` (see `pattern.rs`).
    pub stroke: f64,
    /// Speed as a fraction of max velocity (0.0–1.0).
    pub speed: f64,
    /// Sensation value (-1.0 to 1.0). Meaning is pattern-specific.
    pub sensation: f64,
}

impl PatternState {
    pub const DEFAULT: Self = Self {
        depth: 0.5,
        stroke: 0.5,
        speed: 0.0,
        sensation: 0.0,
    };

    /// Apply one update, clamped to its range and to the safety limits.
    pub fn apply(&mut self, update: PatternUpdate) -> Result<(), InvalidUpdate> {
        if !update.value().is_finite() {
            return Err(InvalidUpdate);
        }
        match update {
            PatternUpdate::Speed(value) => self.speed = value.clamp(0.0, 1.0),
            PatternUpdate::Stroke(value) => self.stroke = value.clamp(0.0, 1.0),
            PatternUpdate::Depth(value) => self.depth = value.clamp(0.0, 1.0),
            PatternUpdate::Sensation(value) => self.sensation = value.clamp(-1.0, 1.0),
        }
        *self = self.limited();
        Ok(())
    }

    /// Within the safety limits in force, see [`limited_by`](Self::limited_by).
    pub fn limited(&self) -> Self {
        self.limited_by(&ossm::safety::limits())
    }

    /// Speed, depth and stroke no higher than `limits`. A lower depth keeps
    /// the stroke, so the pattern moves shallower instead of shorter.
    pub fn limited_by(&self, limits: &SafetyLimits) -> Self {
        Self {
            speed: self.speed.min(f64::from(limits.speed)),
            depth: self.depth.min(f64::from(limits.depth)),
            stroke: self.stroke.min(f64::from(limits.stroke)),
            sensation: self.sensation,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvalidUpdate;

impl Default for PatternState {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// A change to one part of the [`PatternState`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PatternUpdate {
    /// 0.0-1.0 (fraction of max velocity).
    Speed(f64),
    /// 0.0-1.0 (fraction of depth).
    Stroke(f64),
    /// 0.0-1.0 (fraction of machine range).
    Depth(f64),
    /// -1.0-1.0 (pattern-specific).
    Sensation(f64),
}

impl PatternUpdate {
    fn value(self) -> f64 {
        match self {
            Self::Speed(value)
            | Self::Stroke(value)
            | Self::Depth(value)
            | Self::Sensation(value) => value,
        }
    }
}

/// A change to playback. Unlike updates to the state, every event
/// counts, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PatternEvent {
    Play(usize),
    /// Change over to this pattern if one plays now. Unlike `Play` it never
    /// starts or resumes the machine, also not when a stop came just before.
    Select(usize),
    Pause,
    Resume,
    Stop,
    Home,
    /// Follow the manual target (see [`PatternSender::move_to`](crate::PatternSender::move_to)).
    Manual,
}

pub type SharedPatternState = Watch<CriticalSectionRawMutex, PatternState, 1>;

/// Where manual control wants the machine, as a fraction of its range.
pub type SharedManualTarget = Watch<CriticalSectionRawMutex, f64, 1>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn safety_limits_cap_speed_depth_and_stroke() {
        // Exact in f32 and f64
        let limits = SafetyLimits { speed: 0.5, depth: 0.75, stroke: 0.25, acceleration: 1.0 };
        let state = PatternState { depth: 0.9, stroke: 0.8, speed: 0.7, sensation: -0.4 };
        assert_eq!(
            state.limited_by(&limits),
            PatternState { depth: 0.75, stroke: 0.25, speed: 0.5, sensation: -0.4 }
        );
        // Values below the limits stay
        let low = PatternState { depth: 0.2, stroke: 0.1, speed: 0.1, sensation: 0.0 };
        assert_eq!(low.limited_by(&limits), low);
        assert_eq!(state.limited_by(&SafetyLimits::NONE), state);
    }
}
