//! Presets: six slots for a pattern with its settings, kept on the machine so
//! every app sees the same ones. Also the last settings, which apply again
//! after a restart (except the speed: the machine never starts by itself, and
//! always starts from speed 0).
//!
//! A preset is saved from what the machine runs now: the pattern state
//! (depth, stroke, speed, sensation), Torque on or off and its settings.
//! Loading one is up to the client, with the usual `set`, `torque`,
//! `tracking` and `play` messages.

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use ossm::tracking::{After, FORCE_MAX_PERMILLE, FORCE_MIN_PERMILLE, RetryForce, Settings};
use pattern_engine::PatternState;

/// Number of preset slots.
pub const SLOTS: usize = 6;
/// Size of a stored preset (see [`Snapshot::to_bytes`]).
pub const RECORD_BYTES: usize = 32;

/// Stores a preset (`slot` 0..[`SLOTS`]) or the last settings (`slot` ==
/// [`SLOTS`]), or erases it (`None`).
pub type SaveSnapshot = fn(slot: usize, record: Option<&[u8; RECORD_BYTES]>) -> Result<(), &'static str>;

/// A pattern with its settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Snapshot {
    /// Index in `pattern_list()`
    pub pattern: u8,
    pub depth: f32,
    pub stroke: f32,
    pub speed: f32,
    /// -1..1
    pub sensation: f32,
    /// Torque on
    pub torque: bool,
    pub tracking: Settings,
}

/// 2: Torque became a switch for every pattern (byte 31), instead of a pattern.
/// 3: the Torque output in ‰ instead of %
const VERSION: u8 = 3;
/// Version 1 had Torque and None as patterns 14 and 15
const V1_TORQUE: u8 = 14;
const V1_NONE: u8 = 15;

impl Snapshot {
    pub fn new(pattern: u8, state: &PatternState, torque: bool, tracking: Settings) -> Self {
        Self {
            pattern,
            torque,
            depth: state.depth as f32,
            stroke: state.stroke as f32,
            speed: state.speed as f32,
            sensation: state.sensation as f32,
            tracking,
        }
    }

    /// Fractions in 1/10000, so a snapshot survives the round trip exactly.
    pub fn to_bytes(&self) -> [u8; RECORD_BYTES] {
        let fraction = |value: f32| ((value.clamp(0.0, 1.0) * 10_000.0 + 0.5) as u16).to_le_bytes();
        let signed = |value: f32| {
            let scaled = value.clamp(-1.0, 1.0) * 10_000.0;
            (if scaled < 0.0 { scaled - 0.5 } else { scaled + 0.5 } as i16).to_le_bytes()
        };
        let t = &self.tracking;
        let mut out = [0u8; RECORD_BYTES];
        out[0] = VERSION;
        out[1] = self.pattern;
        out[2..4].copy_from_slice(&fraction(self.depth));
        out[4..6].copy_from_slice(&fraction(self.stroke));
        out[6..8].copy_from_slice(&fraction(self.speed));
        out[8..10].copy_from_slice(&signed(self.sensation));
        out[10..12].copy_from_slice(&t.output_permille.to_le_bytes());
        out[12..14].copy_from_slice(&t.acceleration_mm_s2.to_le_bytes());
        out[14..16].copy_from_slice(&t.error_mm.to_le_bytes());
        out[16..18].copy_from_slice(&t.give_mm.to_le_bytes());
        out[18..20].copy_from_slice(&t.hold_ms.to_le_bytes());
        out[20] = t.attempts;
        out[21..23].copy_from_slice(&t.give_speed_mm_s.to_le_bytes());
        out[23..25].copy_from_slice(&t.retry_speed_mm_s.to_le_bytes());
        out[25] = match t.retry_force {
            RetryForce::Softer => 0,
            RetryForce::Same => 1,
            RetryForce::Build => 2,
        };
        out[26] = match t.after {
            After::Shorter => 0,
            After::Reverse => 1,
            After::Pause => 2,
        };
        out[27..29].copy_from_slice(&t.creep_mm.to_le_bytes());
        out[29..31].copy_from_slice(&t.detect_ms.to_le_bytes());
        out[31] = u8::from(self.torque);
        out
    }

    /// `None` for an unknown version or values out of range. A version 1
    /// record with the Torque pattern becomes Simple Stroke with Torque on.
    pub fn from_bytes(bytes: &[u8; RECORD_BYTES]) -> Option<Self> {
        let (pattern, torque) = match bytes[0] {
            VERSION | 2 if bytes[31] <= 1 => (bytes[1], bytes[31] == 1),
            1 => match bytes[1] {
                V1_TORQUE => (0, true),
                V1_NONE => (V1_TORQUE, false),
                other => (other, false),
            },
            _ => return None,
        };
        let u16_at = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
        let fraction = |i: usize| {
            let raw = u16_at(i);
            (raw <= 10_000).then_some(f32::from(raw) / 10_000.0)
        };
        let sensation = i16::from_le_bytes([bytes[8], bytes[9]]);
        if !(-10_000..=10_000).contains(&sensation) {
            return None;
        }
        // Older outputs outside what Force covers now move to its ends
        let output = match bytes[0] {
            VERSION => u16_at(10),
            _ if (5..=100).contains(&u16_at(10)) => (u16_at(10) * 10).clamp(FORCE_MIN_PERMILLE, FORCE_MAX_PERMILLE),
            _ => return None,
        };
        let tracking = Settings {
            output_permille: output,
            acceleration_mm_s2: u16_at(12),
            error_mm: u16_at(14),
            give_mm: u16_at(16),
            hold_ms: u16_at(18),
            attempts: bytes[20],
            give_speed_mm_s: u16_at(21),
            retry_speed_mm_s: u16_at(23),
            retry_force: [RetryForce::Softer, RetryForce::Same, RetryForce::Build].get(usize::from(bytes[25])).copied()?,
            after: [After::Shorter, After::Reverse, After::Pause].get(usize::from(bytes[26])).copied()?,
            creep_mm: u16_at(27),
            detect_ms: u16_at(29),
        };
        if !tracking.valid() || usize::from(pattern) >= pattern_engine::pattern_list().len() {
            return None;
        }
        Some(Self {
            pattern,
            torque,
            depth: fraction(2)?,
            stroke: fraction(4)?,
            speed: fraction(6)?,
            sensation: f32::from(sensation) / 10_000.0,
            tracking,
        })
    }
}

static PRESETS: Mutex<CriticalSectionRawMutex, Cell<[Option<Snapshot>; SLOTS]>> = Mutex::new(Cell::new([None; SLOTS]));
/// Changes with every preset change, so clients get the new ones
static VERSION_COUNTER: AtomicU32 = AtomicU32::new(0);

pub(crate) fn init(presets: [Option<Snapshot>; SLOTS]) {
    PRESETS.lock(|cell| cell.set(presets));
    VERSION_COUNTER.fetch_add(1, Ordering::Relaxed);
}

/// All presets.
pub fn all() -> [Option<Snapshot>; SLOTS] {
    PRESETS.lock(Cell::get)
}

/// Changes whenever a preset changes.
pub(crate) fn version() -> u32 {
    VERSION_COUNTER.load(Ordering::Relaxed)
}

/// Puts `preset` in `slot` (the caller checked the slot).
pub(crate) fn set(slot: usize, preset: Option<Snapshot>) {
    PRESETS.lock(|cell| {
        let mut presets = cell.get();
        presets[slot] = preset;
        cell.set(presets);
    });
    VERSION_COUNTER.fetch_add(1, Ordering::Relaxed);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_snapshot_survives_storage() {
        let tracking = Settings {
            output_permille: 238,
            acceleration_mm_s2: 150,
            error_mm: 4,
            give_mm: 25,
            hold_ms: 2000,
            attempts: 6,
            give_speed_mm_s: 120,
            retry_speed_mm_s: 5,
            retry_force: RetryForce::Build,
            after: After::Pause,
            creep_mm: 10,
            detect_ms: 1000,
        };
        let state = PatternState { depth: 0.8125, stroke: 0.25, speed: 1.0, sensation: -0.5 };
        let snapshot = Snapshot::new(3, &state, true, tracking);
        assert_eq!(Snapshot::from_bytes(&snapshot.to_bytes()), Some(snapshot));
        let default = Snapshot::new(0, &PatternState::DEFAULT, false, Settings::DEFAULT);
        assert_eq!(Snapshot::from_bytes(&default.to_bytes()), Some(default));
        // Not exact in 1/10000: rounded, never out of range
        let odd = Snapshot::new(1, &PatternState { depth: 0.33333, stroke: 1.0, speed: 0.0, sensation: -1.0 }, false, tracking);
        let back = Snapshot::from_bytes(&odd.to_bytes()).unwrap();
        assert!((back.depth - 0.3333).abs() < 1e-6 && back.sensation == -1.0 && back.stroke == 1.0);
    }

    #[test]
    fn rejects_records_that_are_not_presets() {
        let good = Snapshot::new(2, &PatternState::DEFAULT, false, Settings::DEFAULT).to_bytes();
        // Erased flash
        assert_eq!(Snapshot::from_bytes(&[0xFF; RECORD_BYTES]), None);
        assert_eq!(Snapshot::from_bytes(&[0; RECORD_BYTES]), None);
        for (index, value) in [(0, 4), (1, 200), (3, 0xFF), (9, 0x7F), (11, 0xFF), (20, 0), (25, 3), (26, 9), (31, 2)] {
            let mut bad = good;
            bad[index] = value;
            assert_eq!(Snapshot::from_bytes(&bad), None, "byte {index} = {value}");
        }
    }

    #[test]
    fn older_records_keep_their_output() {
        let v2 = |pct: u16| {
            let mut bytes = Snapshot::new(2, &PatternState::DEFAULT, true, Settings::DEFAULT).to_bytes();
            bytes[0] = 2;
            bytes[10..12].copy_from_slice(&pct.to_le_bytes());
            Snapshot::from_bytes(&bytes).map(|s| s.tracking.output_permille)
        };
        assert_eq!([v2(5), v2(18), v2(31), v2(100)], [Some(120), Some(180), Some(310), Some(500)]);
        assert_eq!(v2(4), None);
    }

    #[test]
    fn version_1_records_get_torque_as_a_switch() {
        let v1 = |pattern: u8| {
            let mut bytes = Snapshot::new(pattern, &PatternState::DEFAULT, false, Settings::DEFAULT).to_bytes();
            bytes[0] = 1;
            bytes[10..12].copy_from_slice(&100u16.to_le_bytes());
            bytes[1] = pattern;
            bytes[31] = 0;
            Snapshot::from_bytes(&bytes).map(|s| (s.pattern, s.torque))
        };
        // The Torque pattern: Simple Stroke with Torque on
        assert_eq!(v1(14), Some((0, true)));
        // None moved down one
        assert_eq!(v1(15), Some((14, false)));
        assert_eq!(pattern_engine::pattern_list()[14].name, "None");
        assert_eq!(v1(2), Some((2, false)));
    }
}
