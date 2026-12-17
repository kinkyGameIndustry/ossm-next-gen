//! Changing the safety limits over the WebSocket (`limits` message) and
//! keeping them across restarts. See [`ossm::safety`] for what they do.
//!
//! The controlling client can lower a limit at any time. Raising one needs
//! the machine to stand still: no pattern or manual control running and the
//! motor not moving. The platform stores them; writing the flash pauses the
//! motion core briefly, so a change made while the machine moves is stored
//! once it stands still.

use core::cell::Cell;

use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};
use log::{info, warn};
use modes::ModeKey;
use ossm::safety::{self, SafetyLimits, Update};
use ossm::{MotionObserver, MotionPhase};
use pattern_engine::EnginePhase;

use crate::WebRemote;

/// Stores the limits in force, so they apply again after a restart.
pub type SaveLimits = fn(&SafetyLimits) -> Result<(), &'static str>;

static SAVE: Mutex<CriticalSectionRawMutex, Cell<Option<SaveLimits>>> = Mutex::new(Cell::new(None));
/// Limits to store once the machine stands still
static PENDING: Signal<CriticalSectionRawMutex, SafetyLimits> = Signal::new();

/// How often a pending change checks whether the machine stands still
const SAVE_RETRY: Duration = Duration::from_millis(500);

pub(crate) fn init(save: Option<SaveLimits>) {
    SAVE.lock(|cell| cell.set(save));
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

/// Applies `update` from the controlling client. Errors: `invalid` (below
/// a minimum), `moving` (raising while the machine runs), `store_failed`.
pub(crate) fn change(update: Update, motion: &MotionObserver, remote: &WebRemote) -> Result<(), &'static str> {
    let current = safety::limits();
    let new = update.apply(current);
    if !new.valid() {
        return Err("invalid");
    }
    let still = still(motion, remote);
    if new.raises(&current) && !still {
        return Err("moving");
    }
    safety::set(new);
    info!(
        "Safety limits: speed {:.0}%, depth {:.0}%, stroke {:.0}%, acceleration {:.0}%",
        new.speed * 100.0,
        new.depth * 100.0,
        new.stroke * 100.0,
        new.acceleration * 100.0
    );
    let Some(save) = SAVE.lock(|cell| cell.get()) else {
        // Kept until the next restart
        return Ok(());
    };
    if still {
        PENDING.reset();
        save(&new)
    } else {
        PENDING.signal(new);
        Ok(())
    }
}

/// Stores a change made while the machine moved, once it stands still.
#[embassy_executor::task]
pub(crate) async fn save_task(motion: MotionObserver, remote: &'static WebRemote) {
    loop {
        let mut limits = PENDING.wait().await;
        loop {
            Timer::after(SAVE_RETRY).await;
            // A newer change replaces this one
            if let Some(newer) = PENDING.try_take() {
                limits = newer;
            }
            if still(&motion, remote) {
                break;
            }
        }
        if let Some(save) = SAVE.lock(|cell| cell.get())
            && let Err(reason) = save(&limits)
        {
            warn!("Could not store the safety limits: {}", reason);
        }
    }
}
