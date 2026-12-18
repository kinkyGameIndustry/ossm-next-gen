//! Storing what clients change (safety limits, presets) and the last settings.
//!
//! Writing the flash pauses the motion core for tens of milliseconds, so it
//! only happens while the machine stands still. A change made while it runs
//! is kept in memory and stored once it stops. The last settings (depth,
//! stroke, sensation, pattern, Torque on or off and its settings) are stored once they stayed the same
//! for a while with the machine still, so a slider being dragged does not
//! wear the flash.

use core::cell::Cell;
use core::sync::atomic::{AtomicU8, Ordering};

use embassy_futures::select::select;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use log::{info, warn};
use modes::{ModeKey, OssmMode};
use ossm::safety::SafetyLimits;
use ossm::{MotionObserver, MotionPhase};
use pattern_engine::{EnginePhase, PatternUpdate};

use crate::WebRemote;
use crate::limits::SaveLimits;
use crate::presets::{self, SLOTS, SaveSnapshot, Snapshot};

/// What the platform keeps across restarts. `None` functions: changes apply
/// until the next restart.
#[derive(Clone, Copy)]
pub struct Storage {
    pub save_limits: Option<SaveLimits>,
    pub save_snapshot: Option<SaveSnapshot>,
    /// The stored presets, read at start
    pub presets: [Option<Snapshot>; SLOTS],
    /// The stored last settings, read at start
    pub last: Option<Snapshot>,
}

impl Storage {
    /// Nothing stored, nothing kept.
    pub const NONE: Self = Self { save_limits: None, save_snapshot: None, presets: [None; SLOTS], last: None };
}

static STORAGE: Mutex<CriticalSectionRawMutex, Cell<Storage>> = Mutex::new(Cell::new(Storage::NONE));
/// Bit 0: limits; bits 1..=SLOTS: presets
static DIRTY: AtomicU8 = AtomicU8::new(0);
const LIMITS: u8 = 1;
const fn preset_bit(slot: usize) -> u8 {
    1 << (slot + 1)
}
static WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// The pattern last played (or restored), for the last settings
static LAST_PATTERN: AtomicU8 = AtomicU8::new(0);

/// How often the machine is checked for standing still, and for new last settings
const CHECK: Duration = Duration::from_millis(500);
/// The last settings are stored once unchanged for this long
const SETTLE: Duration = Duration::from_secs(5);

pub(crate) fn init(storage: Storage) {
    STORAGE.lock(|cell| cell.set(storage));
    presets::init(storage.presets);
    if let Some(last) = storage.last {
        LAST_PATTERN.store(last.pattern, Ordering::Relaxed);
        // Before the first move; the pattern state follows once the mode runs
        ossm::tracking::configure(last.tracking);
        ossm::tracking::set_enabled(last.torque);
    }
}

fn storage() -> Storage {
    STORAGE.lock(Cell::get)
}

/// The pattern last played, or restored after a restart.
pub fn last_pattern() -> u8 {
    LAST_PATTERN.load(Ordering::Relaxed)
}

/// Nothing runs: no pattern or manual control, and the motor is not moving.
/// Between two strokes of a pattern the motor is briefly ready, so the
/// engine counts as well.
pub(crate) fn still(motion: &MotionObserver, remote: &WebRemote) -> bool {
    let status = remote.status();
    let running = status.mode != ModeKey::Idle
        && matches!(status.engine, EnginePhase::Playing(_) | EnginePhase::Manual | EnginePhase::Homing);
    !running && !matches!(motion.state().phase, MotionPhase::Moving | MotionPhase::Stopping)
}

/// Stores `limits` now when the machine stands still, else once it does.
pub(crate) fn limits(limits: &SafetyLimits, still: bool) -> Result<(), &'static str> {
    let Some(save) = storage().save_limits else { return Ok(()) };
    if still {
        DIRTY.fetch_and(!LIMITS, Ordering::Relaxed);
        save(limits)
    } else {
        mark(LIMITS);
        Ok(())
    }
}

/// Stores preset `slot` now when the machine stands still, else once it does.
pub(crate) fn preset(slot: usize, still: bool) -> Result<(), &'static str> {
    let Some(save) = storage().save_snapshot else { return Ok(()) };
    if still {
        DIRTY.fetch_and(!preset_bit(slot), Ordering::Relaxed);
        save(slot, presets::all()[slot].map(|p| p.to_bytes()).as_ref())
    } else {
        mark(preset_bit(slot));
        Ok(())
    }
}

fn mark(bits: u8) {
    DIRTY.fetch_or(bits, Ordering::Relaxed);
    WAKE.signal(());
}

/// Puts the stored last settings back once the pattern mode runs, and keeps
/// storing what changes.
#[embassy_executor::task]
pub(crate) async fn persist_task(motion: MotionObserver, remote: &'static WebRemote) {
    let mut stored_last = storage().last;
    if let Some(last) = stored_last {
        restore(&last, remote).await;
    }
    // What the last settings were, and since when
    let mut seen: Option<(Snapshot, Instant)> = None;
    loop {
        select(WAKE.wait(), Timer::after(CHECK)).await;
        let status = remote.status();
        if let EnginePhase::Playing(idx) | EnginePhase::Paused(idx) = status.engine
            && let Ok(idx) = u8::try_from(idx)
        {
            LAST_PATTERN.store(idx, Ordering::Relaxed);
        }
        if !still(&motion, remote) {
            seen = None;
            continue;
        }
        let storage = storage();
        let dirty = DIRTY.swap(0, Ordering::Relaxed);
        if dirty & LIMITS != 0
            && let Some(save) = storage.save_limits
            && let Err(reason) = save(&ossm::safety::limits())
        {
            warn!("Could not store the safety limits: {}", reason);
        }
        let Some(save) = storage.save_snapshot else { continue };
        let presets = presets::all();
        for (slot, preset) in presets.iter().enumerate() {
            if dirty & preset_bit(slot) != 0
                && let Err(reason) = save(slot, preset.map(|p| p.to_bytes()).as_ref())
            {
                warn!("Could not store preset {}: {}", slot + 1, reason);
            }
        }
        // Not the speed: a restart always starts from 0
        let current = Snapshot::new(last_pattern(), &status.pattern, ossm::tracking::enabled(), ossm::tracking::settings());
        let same = |a: &Snapshot, b: &Snapshot| Snapshot { speed: 0.0, ..*a }.to_bytes() == Snapshot { speed: 0.0, ..*b }.to_bytes();
        if stored_last.is_some_and(|last| same(&last, &current)) {
            seen = None;
            continue;
        }
        match seen {
            Some((earlier, since)) if same(&earlier, &current) => {
                if since.elapsed() >= SETTLE {
                    let current = Snapshot { speed: 0.0, ..current };
                    match save(SLOTS, Some(&current.to_bytes())) {
                        Ok(()) => info!("Stored the last settings"),
                        Err(reason) => warn!("Could not store the last settings: {}", reason),
                    }
                    stored_last = Some(current);
                    seen = None;
                }
            }
            _ => seen = Some((current, Instant::now())),
        }
    }
}

/// Depth, stroke and sensation of the last settings, once the pattern mode
/// takes them. The machine starts as always: not moving, and at speed 0.
async fn restore(last: &Snapshot, remote: &WebRemote) {
    for _ in 0..100 {
        if remote.status().mode == ModeKey::Custom(OssmMode::Patterns) {
            break;
        }
        Timer::after_millis(100).await;
    }
    for update in [
        PatternUpdate::Depth(f64::from(last.depth)),
        PatternUpdate::Stroke(f64::from(last.stroke)),
        PatternUpdate::Sensation(f64::from(last.sensation)),
    ] {
        if let Err(reason) = remote.send(update).await {
            warn!("Could not restore the last settings: {:?}", reason);
            return;
        }
    }
    info!("Restored the last settings");
}
