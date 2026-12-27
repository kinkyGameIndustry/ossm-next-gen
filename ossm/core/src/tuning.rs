//! Tuning of how smoothly the motor runs: how often it gets a position, how
//! softly patterns turn around, and how the drive follows.
//!
//! Without stored settings every restart begins with the defaults. The platform keeps the settings a client saves, see
//! [`Saved`]. The motion controller applies a change where it is
//! safe: the update rate between two updates, the softness with the next
//! stroke, and the drive's registers while the rod stands still.
use core::cell::Cell;

use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use num_traits::float::Float;

/// The normal update rate.
pub const BASE_RATE_HZ: u16 = 100;
pub const RATES_HZ: [u16; 2] = [BASE_RATE_HZ, 200];

/// From this value on, the 57AIM's acceleration register switches its own
/// acceleration curve off; what is above it is the position feedforward in
/// percent (0-98).
const NO_CURVE: u16 = 60_000;
pub const MAX_FEEDFORWARD_PCT: u8 = 98;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    /// Positions sent to the motor per second, one of [`RATES_HZ`].
    pub rate_hz: u16,
    /// Softer turns of patterns (0-100%, 0 = as the pattern asks).
    pub softness_pct: u8,
    /// The drive's own acceleration curve (rpm/s), used without feedforward.
    pub acceleration: u16,
    /// Position feedforward (0-98%) instead of the drive's own curve.
    pub feedforward_pct: Option<u8>,
    /// The drive's gains, in percent of its own values.
    pub speed_p_pct: u16,
    pub speed_i_pct: u16,
    pub position_p_pct: u16,
}

impl Settings {
    /// Without stored settings: the baseline found by ear and feel on an OSSM
    /// with a 57AIM. The viewer has the same values (`TUNE_NORMAL`).
    pub const DEFAULT: Self =
        Self { rate_hz: 200, speed_p_pct: 60, position_p_pct: 25, ..Self::NEUTRAL };

    /// As without this module: the normal rate and the drive's own gains.
    pub const NEUTRAL: Self = Self {
        rate_hz: BASE_RATE_HZ,
        softness_pct: 0,
        acceleration: 50_000,
        feedforward_pct: None,
        speed_p_pct: 100,
        speed_i_pct: 100,
        position_p_pct: 100,
    };

    pub fn valid(&self) -> bool {
        RATES_HZ.contains(&self.rate_hz)
            && self.softness_pct <= 100
            && (15_000..=50_000).contains(&self.acceleration)
            && self.feedforward_pct.is_none_or(|pct| pct <= MAX_FEEDFORWARD_PCT)
            && (25..=200).contains(&self.speed_p_pct)
            && (50..=400).contains(&self.speed_i_pct)
            && (25..=200).contains(&self.position_p_pct)
    }

    /// The value for the drive's acceleration register.
    pub fn ramp(&self) -> u16 {
        match self.feedforward_pct {
            Some(pct) => NO_CURVE + u16::from(pct.min(MAX_FEEDFORWARD_PCT)),
            None => self.acceleration,
        }
    }

    /// What the jerk of a pattern's stroke is multiplied with: 1 at 0%, 0.1
    /// at 100% (the turn then takes about twice as long).
    pub(crate) fn jerk_factor(&self) -> f64 {
        10.0.powf(-f64::from(self.softness_pct) / 100.0)
    }

    /// The gains to run with, given the drive's own.
    pub(crate) fn gains(&self, own: &Gains) -> Gains {
        // The lowest bit of both proportional gains is a switch of its own
        // (polarity of an input and an output of the drive): keep it
        let scale = |own: u16, pct: u16, min: u32, max: u32, keep_bit: bool| {
            if pct == 100 {
                return own;
            }
            let value = (u32::from(own) * u32::from(pct) / 100).clamp(min, max) as u16;
            if keep_bit { (value & !1) | (own & 1) } else { value }
        };
        Gains {
            speed_p: scale(own.speed_p, self.speed_p_pct, 0, 9_998, true),
            speed_i: scale(own.speed_i, self.speed_i_pct, 2, 2_000, false),
            position_p: scale(own.position_p, self.position_p_pct, 60, 29_998, true),
        }
    }
}

/// Whether a value of the acceleration register is an acceleration curve.
pub fn is_curve(ramp: u16) -> bool {
    ramp < NO_CURVE
}

/// The gains of the drive's position and speed loop, as its registers hold
/// them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Gains {
    pub speed_p: u16,
    /// Integration time (ms): lower is stiffer.
    pub speed_i: u16,
    pub position_p: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gain {
    SpeedP,
    SpeedI,
    PositionP,
}

impl Gains {
    pub(crate) fn get(&self, gain: Gain) -> u16 {
        match gain {
            Gain::SpeedP => self.speed_p,
            Gain::SpeedI => self.speed_i,
            Gain::PositionP => self.position_p,
        }
    }

    pub(crate) fn set(&mut self, gain: Gain, value: u16) {
        match gain {
            Gain::SpeedP => self.speed_p = value,
            Gain::SpeedI => self.speed_i = value,
            Gain::PositionP => self.position_p = value,
        }
    }

    /// The first gain in which `self` differs from `other`.
    pub(crate) fn difference(&self, other: &Self) -> Option<Gain> {
        [Gain::SpeedP, Gain::SpeedI, Gain::PositionP]
            .into_iter()
            .find(|gain| self.get(*gain) != other.get(*gain))
    }
}

/// Settings to keep across restarts, with the drive's own gains at the time.
/// A controller that restarted while the drive kept its power finds the tuned
/// gains in it, and must not take those for the drive's own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Saved {
    pub settings: Settings,
    pub own: Option<Gains>,
}

impl Saved {
    pub const BYTES: usize = 18;

    pub fn to_bytes(&self) -> [u8; Self::BYTES] {
        let s = &self.settings;
        // A position gain of 0 is out of range: no gains
        let own = self.own.unwrap_or_default();
        let mut out = [0; Self::BYTES];
        out[0] = s.softness_pct;
        out[1] = s.feedforward_pct.unwrap_or(u8::MAX);
        let words =
            [s.rate_hz, s.acceleration, s.speed_p_pct, s.speed_i_pct, s.position_p_pct, own.speed_p, own.speed_i, own.position_p];
        for (bytes, word) in out[2..].chunks_exact_mut(2).zip(words) {
            bytes.copy_from_slice(&word.to_le_bytes());
        }
        out
    }

    /// `None` when a setting is out of range.
    pub fn from_bytes(bytes: &[u8; Self::BYTES]) -> Option<Self> {
        let word = |i: usize| u16::from_le_bytes([bytes[2 + 2 * i], bytes[3 + 2 * i]]);
        let settings = Settings {
            softness_pct: bytes[0],
            feedforward_pct: (bytes[1] != u8::MAX).then_some(bytes[1]),
            rate_hz: word(0),
            acceleration: word(1),
            speed_p_pct: word(2),
            speed_i_pct: word(3),
            position_p_pct: word(4),
        };
        let own = Gains { speed_p: word(5), speed_i: word(6), position_p: word(7) };
        settings.valid().then_some(Self { settings, own: (own.position_p != 0).then_some(own) })
    }

    /// The drive's own gains, given those read from it at start.
    fn original(&self, read: Gains) -> Gains {
        let Some(own) = self.own else { return read };
        let tuned = self.settings.gains(&own);
        let mut original = read;
        for gain in [Gain::SpeedP, Gain::SpeedI, Gain::PositionP] {
            if read.get(gain) == tuned.get(gain) {
                original.set(gain, own.get(gain));
            }
        }
        original
    }
}

/// Some of the settings. Fields left `None` keep their current value.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Update {
    pub rate_hz: Option<u16>,
    pub softness_pct: Option<u8>,
    pub acceleration: Option<u16>,
    /// `Some(None)` switches feedforward off.
    pub feedforward_pct: Option<Option<u8>>,
    pub speed_p_pct: Option<u16>,
    pub speed_i_pct: Option<u16>,
    pub position_p_pct: Option<u16>,
}

impl Update {
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }

    pub fn apply(&self, now: Settings) -> Settings {
        Settings {
            rate_hz: self.rate_hz.unwrap_or(now.rate_hz),
            softness_pct: self.softness_pct.unwrap_or(now.softness_pct),
            acceleration: self.acceleration.unwrap_or(now.acceleration),
            feedforward_pct: self.feedforward_pct.unwrap_or(now.feedforward_pct),
            speed_p_pct: self.speed_p_pct.unwrap_or(now.speed_p_pct),
            speed_i_pct: self.speed_i_pct.unwrap_or(now.speed_i_pct),
            position_p_pct: self.position_p_pct.unwrap_or(now.position_p_pct),
        }
    }
}

/// What the position in the drive's answers to position commands is. Torque
/// needs the measured position, and can run at the higher rates when it comes
/// with the answers. The drive's manual does not tell, so Torque compares the
/// answers with the position it reads.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Reply {
    /// Not known yet: nothing compared, or not enough.
    #[default]
    Unknown,
    /// The measured position.
    Measured,
    /// Something else, such as the command repeated.
    Other,
}

impl Reply {
    pub fn name(self) -> &'static str {
        match self {
            Self::Unknown => "unknown",
            Self::Measured => "measured",
            Self::Other => "other",
        }
    }
}

/// Finds out what the answers are.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ReplyCheck {
    pub verdict: Reply,
    judged: u8,
    echoes: u8,
    misses: u8,
}

impl ReplyCheck {
    /// Answers compared before the verdict, and how many of them may look
    /// like something else (by chance, or a delayed read).
    const JUDGED: u8 = 40;
    const ALLOWED: u8 = 6;
    /// Differences (mm) that count as the same step, and as measured.
    const SAME_MM: f64 = 0.003;
    const MARGIN_MM: f64 = 0.3;

    /// `reply` came between the reads `before` and `after`. `commands` are
    /// the last commands, `step` the distance between the newest two: only
    /// an answer during a movement tells anything.
    pub fn compare(&mut self, reply: f64, before: f64, after: f64, step: f64, commands: impl IntoIterator<Item = f64>) {
        if self.verdict == Reply::Other || step.abs() < 0.2 {
            return;
        }
        let measured = reply >= before.min(after) - Self::MARGIN_MM && reply <= before.max(after) + Self::MARGIN_MM;
        let echo = commands.into_iter().any(|c| (c - reply).abs() <= Self::SAME_MM);
        self.judged += 1;
        self.misses += u8::from(!measured);
        self.echoes += u8::from(echo);
        if self.misses > Self::ALLOWED || self.echoes > Self::ALLOWED {
            log::warn!("The drive's answers do not hold its position ({} of {} off, {} repeated)", self.misses, self.judged, self.echoes);
            self.verdict = Reply::Other;
        } else if self.judged >= Self::JUDGED {
            if self.verdict == Reply::Unknown {
                log::info!("The drive's answers hold its position");
            }
            // Keeps being checked
            *self = Self { verdict: Reply::Measured, ..Self::default() };
        }
    }
}

/// What the motion controller made of the settings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// The platform can change the update rate.
    pub rate_supported: bool,
    /// The update rate now.
    pub rate_hz: u16,
    /// Updates took too long at the chosen rate: back to the normal one.
    pub too_fast: bool,
    /// The drive's own gains, once read. `None` on boards without them.
    pub own: Option<Gains>,
    /// The gains in the drive now.
    pub now: Option<Gains>,
    /// The acceleration register now.
    pub ramp: u16,
    /// Writing to the drive failed; tried again at the next start.
    pub failed: bool,
    /// What the drive's answers to position commands are.
    pub reply: Reply,
}

static SETTINGS: Mutex<CriticalSectionRawMutex, Cell<Settings>> = Mutex::new(Cell::new(Settings::DEFAULT));
static STATUS: Mutex<CriticalSectionRawMutex, Cell<Status>> = Mutex::new(Cell::new(Status {
    rate_supported: false,
    rate_hz: BASE_RATE_HZ,
    too_fast: false,
    own: None,
    now: None,
    ramp: Settings::NEUTRAL.acceleration,
    failed: false,
    reply: Reply::Unknown,
}));

static SAVED: Mutex<CriticalSectionRawMutex, Cell<Option<Saved>>> = Mutex::new(Cell::new(None));

/// At start, before the motion controller runs: the settings stored earlier.
pub fn restore(saved: Saved) {
    if configure(saved.settings) {
        SAVED.lock(|cell| cell.set(Some(saved)));
    }
}

/// The settings that apply after a restart. `None` when never saved.
pub fn saved() -> Option<Saved> {
    SAVED.lock(Cell::get)
}

/// Keeps the settings in force. The caller stores them.
pub fn save() -> Saved {
    let own = status().own.or(saved().and_then(|s| s.own));
    let new = Saved { settings: settings(), own };
    SAVED.lock(|cell| cell.set(Some(new)));
    new
}

/// See [`Saved::original`].
pub(crate) fn original_gains(read: Gains) -> Gains {
    saved().map_or(read, |saved| saved.original(read))
}

pub fn settings() -> Settings {
    SETTINGS.lock(Cell::get)
}

/// False, and nothing changes, when a setting is out of range.
pub fn configure(settings: Settings) -> bool {
    let valid = settings.valid();
    if valid {
        SETTINGS.lock(|cell| cell.set(settings));
    }
    valid
}

pub fn status() -> Status {
    STATUS.lock(Cell::get)
}

pub(crate) fn publish(status: Status) {
    STATUS.lock(|cell| cell.set(status));
}

#[cfg(test)]
mod tests {
    use super::*;

    const OWN: Gains = Gains { speed_p: 3001, speed_i: 100, position_p: 3000 };

    #[test]
    fn the_baseline_is_a_share_of_the_drives_own_gains() {
        let s = Settings::DEFAULT;
        assert!(s.valid());
        assert_eq!((s.rate_hz, s.ramp(), s.softness_pct), (200, 50_000, 0));
        let own = Gains { speed_p: 5000, speed_i: 10, position_p: 5000 };
        assert_eq!(s.gains(&own), Gains { speed_p: 3000, speed_i: 10, position_p: 1250 });
    }

    #[test]
    fn neutral_leaves_the_drive_as_it_is() {
        let s = Settings::NEUTRAL;
        assert!(s.valid());
        assert_eq!(s.gains(&OWN), OWN);
        assert_eq!(s.ramp(), 50_000);
        assert_eq!(s.jerk_factor(), 1.0);
    }

    #[test]
    fn gains_keep_their_switch_bit_and_range() {
        let s = Settings { speed_p_pct: 50, speed_i_pct: 400, position_p_pct: 133, ..Settings::NEUTRAL };
        assert_eq!(s.gains(&OWN), Gains { speed_p: 1501, speed_i: 400, position_p: 3990 });
        let s = Settings { speed_p_pct: 200, speed_i_pct: 400, position_p_pct: 200, ..Settings::NEUTRAL };
        let high = Gains { speed_p: 9001, speed_i: 1900, position_p: 29_000 };
        assert_eq!(s.gains(&high), Gains { speed_p: 9999, speed_i: 2000, position_p: 29_998 });
    }

    #[test]
    fn feedforward_replaces_the_curve() {
        let s = Settings { feedforward_pct: Some(98), ..Settings::NEUTRAL };
        assert_eq!(s.ramp(), 60_098);
        assert!(!is_curve(s.ramp()) && is_curve(50_000));
        assert!(!Settings { feedforward_pct: Some(99), ..s }.valid());
        assert!(!Settings { rate_hz: 150, ..s }.valid());
        assert!(!Settings { acceleration: 14_999, ..s }.valid());
    }

    #[test]
    fn tells_the_measured_position_from_a_repeated_command() {
        // 1.5 mm per update, the rod 2.3 mm behind
        let run = |reply: fn(f64) -> f64| {
            let mut check = ReplyCheck::default();
            for i in 0..60 {
                let command = 10.0 + 1.5 * f64::from(i);
                let commands = [command, command - 1.5, command - 3.0];
                check.compare(reply(command), command - 3.8, command - 2.3, 1.5, commands);
            }
            check.verdict
        };
        assert_eq!(run(|c| c - 3.1), Reply::Measured);
        assert_eq!(run(|c| c), Reply::Other);
        // The command before: about where the rod is, but exactly repeated
        assert_eq!(run(|c| c - 3.0), Reply::Other);
        // The distance to go
        assert_eq!(run(|_| 2.3), Reply::Other);
        // Standing still tells nothing
        let mut check = ReplyCheck::default();
        for _ in 0..200 {
            check.compare(50.0, 50.0, 50.0, 0.0, [50.0]);
        }
        assert_eq!(check.verdict, Reply::Unknown);
    }

    #[test]
    fn saved_settings_survive_a_restart() {
        let settings = Settings { rate_hz: 200, acceleration: 45_000, speed_p_pct: 50, ..Settings::NEUTRAL };
        let saved = Saved { settings, own: Some(OWN) };
        assert_eq!(Saved::from_bytes(&saved.to_bytes()), Some(saved));
        let other = Saved { settings: Settings { feedforward_pct: Some(0), softness_pct: 35, ..settings }, own: None };
        assert_eq!(Saved::from_bytes(&other.to_bytes()), Some(other));
        assert_eq!(Saved::from_bytes(&[0xFF; Saved::BYTES]), None);
        assert_eq!(Saved::from_bytes(&[0; Saved::BYTES]), None);

        // The drive kept its power, with the tuned gains still in it: 50%
        // must not become 50% of 50%
        assert_eq!(saved.original(settings.gains(&OWN)), OWN);
        assert_eq!(saved.original(OWN), OWN);
        // Another drive
        let new = Gains { speed_p: 4000, speed_i: 20, position_p: 2000 };
        assert_eq!(saved.original(new), new);
    }
}
