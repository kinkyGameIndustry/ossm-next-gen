//! Changing the safety limits over the WebSocket (`limits` message). See
//! [`ossm::safety`] for what they do.
//!
//! The controlling client can lower a limit at any time. Raising one needs
//! the machine to stand still: no pattern or manual control running and the
//! motor not moving. The platform stores them (see [`crate::persist`]).

use log::info;
use ossm::MotionObserver;
use ossm::safety::{self, SafetyLimits, Update};

use crate::WebRemote;
use crate::persist;

/// Stores the limits in force, so they apply again after a restart.
pub type SaveLimits = fn(&SafetyLimits) -> Result<(), &'static str>;

/// Applies `update` from the controlling client. Errors: `invalid` (below
/// a minimum), `moving` (raising while the machine runs), `store_failed`.
pub(crate) fn change(update: Update, motion: &MotionObserver, remote: &WebRemote) -> Result<(), &'static str> {
    let current = safety::limits();
    let new = update.apply(current);
    if !new.valid() {
        return Err("invalid");
    }
    let still = persist::still(motion, remote);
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
    persist::limits(&new, still)
}
