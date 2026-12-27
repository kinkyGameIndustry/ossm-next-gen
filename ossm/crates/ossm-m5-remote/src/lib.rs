#![no_std]

//! The machine side of the M5 remote (ESP-NOW).
//!
//! [`protocol`], [`frames`] and [`handler`] have no ESP specifics and are
//! tested on the host; the radio tasks need an ESP chip feature (e.g. `esp32s3`).

pub mod frames;
pub mod handler;
pub mod protocol;
#[cfg(feature = "radio")]
mod radio;

pub use handler::LinkState;
pub use protocol::RemoteConfig;
#[cfg(feature = "radio")]
pub use radio::start;

/// The firmware's link to the remotes.
static LINK: LinkState = LinkState::new(modes::machine::shared());

pub fn is_connected() -> bool {
    LINK.is_connected()
}
