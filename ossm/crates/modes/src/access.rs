//! Which apps may use the machine: each with a key of its own, allowed on the
//! remote. The machine keeps the list, the network talks to the apps, and the
//! remotes show what is asked and answer. See `docs/device-link.md`.

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Duration, Instant};
use heapless::Vec;

/// Apps with a key of their own.
pub const MAX_APPS: usize = 8;
/// Longest name of an app.
pub const NAME_SIZE: usize = 24;
/// How long an app can start pairing after a remote opened the window.
pub const WINDOW: Duration = Duration::from_secs(120);
/// How long a request waits for an answer.
pub const ANSWER_TIME: Duration = Duration::from_secs(60);
/// A consent to control ends when the app was away for this long.
pub const CONSENT_AWAY: Duration = Duration::from_secs(600);

/// Chosen by the app for this machine, random.
pub type AppId = [u8; 8];

/// 1 to 24 printable ASCII characters without `"` and `\`, filled up with zeros.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AppName([u8; NAME_SIZE]);

impl AppName {
    pub fn new(text: &str) -> Option<Self> {
        let allowed = |byte: &u8| matches!(byte, b' '..=b'~') && !matches!(byte, b'"' | b'\\');
        let fits = !text.trim().is_empty() && text.len() <= NAME_SIZE && text.as_bytes().iter().all(allowed);
        fits.then(|| {
            let mut name = [0; NAME_SIZE];
            name[..text.len()].copy_from_slice(text.as_bytes());
            Self(name)
        })
    }

    pub fn as_str(&self) -> &str {
        let len = self.0.iter().position(|byte| *byte == 0).unwrap_or(NAME_SIZE);
        core::str::from_utf8(&self.0[..len]).unwrap_or("")
    }

    /// Filled up with zeros.
    pub fn bytes(&self) -> &[u8; NAME_SIZE] {
        &self.0
    }
}

/// An app with its key, as it is stored.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct PairedApp {
    pub id: AppId,
    pub name: AppName,
    pub key: [u8; 32],
}

impl PairedApp {
    /// ID, name and key
    pub const BYTES: usize = 64;

    pub fn to_bytes(&self) -> [u8; Self::BYTES] {
        let mut out = [0; Self::BYTES];
        out[..8].copy_from_slice(&self.id);
        out[8..32].copy_from_slice(self.name.bytes());
        out[32..].copy_from_slice(&self.key);
        out
    }

    /// `None` for a name no app can have.
    pub fn from_bytes(bytes: &[u8; Self::BYTES]) -> Option<Self> {
        let (head, key) = bytes.split_at(32);
        let end = head[8..].iter().rposition(|byte| *byte != 0)? + 1;
        Some(Self {
            id: head[..8].try_into().ok()?,
            name: AppName::new(core::str::from_utf8(&head[8..8 + end]).ok()?)?,
            key: key.try_into().ok()?,
        })
    }
}

/// Not the key: this ends up in logs.
impl core::fmt::Debug for PairedApp {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PairedApp").field("id", &self.id).field("name", &self.name.as_str()).finish_non_exhaustive()
    }
}

/// The number remotes use for an app: the first 3 bytes of its ID, as a
/// command value carries 24 bits exactly. Never 0.
pub fn app_number(id: &AppId) -> u32 {
    u32::from_be_bytes([0, id[0], id[1], id[2]]).max(1)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Ask {
    /// To pair a new app
    Pair = 1,
    /// To let an app control the machine
    Control = 2,
}

/// What came of a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Outcome {
    Allowed = 1,
    Refused = 2,
    Expired = 3,
    /// The app gave up
    Cancelled = 4,
}

/// Why nothing was asked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The window is not open
    Closed,
    /// Another request waits
    Busy,
    /// There is no room for another app
    Full,
    /// No remote that can answer is in reach
    NoRemote,
    /// The machine does not know this app
    Unknown,
}

impl Refusal {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Closed => "closed",
            Self::Busy => "busy",
            Self::Full => "full",
            Self::NoRemote => "no_remote",
            Self::Unknown => "forgotten",
        }
    }
}

struct Entry {
    app: PairedApp,
    /// Its connections now
    online: u8,
    /// When the last one ended
    seen: Option<Instant>,
    /// May take control without asking again
    granted: bool,
}

struct Request {
    number: u32,
    ask: Ask,
    app: PairedApp,
    code: u32,
    until: Instant,
    outcome: Option<Outcome>,
}

struct State {
    available: bool,
    remotes: u8,
    apps: Vec<Entry, MAX_APPS>,
    /// Bumped by every change that is to be stored
    version: u32,
    stored: u32,
    window: Option<Instant>,
    /// An app agrees on a key and has not asked yet
    attempt: bool,
    /// Stays until the app has read what came of it
    request: Option<Request>,
    last: Option<Outcome>,
}

/// What a remote shows about the window and the request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shown {
    /// 0 when no request waits
    pub number: u32,
    pub ask: Option<Ask>,
    pub code: u32,
    pub name: Option<AppName>,
    pub seconds: u8,
    pub window_seconds: u8,
    pub last: Option<Outcome>,
}

impl Shown {
    /// There is something to tell the remotes.
    pub fn active(&self) -> bool {
        self.number != 0 || self.window_seconds != 0
    }
}

/// What a remote lists about an app.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Listed {
    pub number: u32,
    pub name: AppName,
    pub online: bool,
    pub granted: bool,
    /// Since the last connection ended, `None` when not since the start
    pub minutes: Option<u32>,
}

pub struct Access {
    state: Mutex<CriticalSectionRawMutex, RefCell<State>>,
}

impl State {
    /// Whole seconds until `until`, at least 1 while it is not reached.
    fn left(until: Instant, now: Instant) -> u8 {
        let ms = until.as_millis().saturating_sub(now.as_millis());
        ms.div_ceil(1000).min(255) as u8
    }

    /// What ran out of time ends.
    fn expire(&mut self, now: Instant) {
        if self.window.is_some_and(|until| now >= until) && !self.pairing() {
            self.window = None;
        }
        if self.request.as_ref().is_some_and(|request| request.outcome.is_none() && now >= request.until) {
            self.settle(Outcome::Expired);
        }
    }

    /// An app is using the window.
    fn pairing(&self) -> bool {
        self.attempt || self.request.as_ref().is_some_and(|request| request.ask == Ask::Pair && request.outcome.is_none())
    }

    fn settle(&mut self, outcome: Outcome) {
        let Some(request) = &mut self.request else { return };
        if request.outcome.is_some() {
            return;
        }
        request.outcome = Some(outcome);
        self.last = Some(outcome);
        if request.ask == Ask::Pair {
            // One attempt per window, whatever came of it
            self.window = None;
        }
    }

    fn entry(&mut self, id: &AppId) -> Option<&mut Entry> {
        self.apps.iter_mut().find(|entry| entry.app.id == *id)
    }

    fn room_for(&self, id: &AppId) -> bool {
        self.apps.iter().any(|entry| entry.app.id == *id) || !self.apps.is_full()
    }
}

impl Default for Access {
    fn default() -> Self {
        Self::new()
    }
}

impl Access {
    pub const fn new() -> Self {
        Self {
            state: Mutex::new(RefCell::new(State {
                available: false,
                remotes: 0,
                apps: Vec::new(),
                version: 0,
                stored: 0,
                window: None,
                attempt: false,
                request: None,
                last: None,
            })),
        }
    }

    fn with<T>(&self, f: impl FnOnce(&mut State) -> T) -> T {
        self.state.lock(|cell| f(&mut cell.borrow_mut()))
    }

    /// From now on apps can pair (called once by the network).
    pub fn start(&self) {
        self.with(|state| state.available = true);
    }

    /// The apps from the flash. Called at the start, before [`start`](Self::start).
    pub fn restore(&self, apps: &[PairedApp]) {
        self.with(|state| {
            state.apps.clear();
            for app in apps.iter().take(MAX_APPS) {
                let _ = state.apps.push(Entry { app: *app, online: 0, seen: None, granted: false });
            }
        });
    }

    pub fn available(&self) -> bool {
        self.with(|state| state.available)
    }

    /// How many remotes can answer a request now.
    pub fn set_remotes(&self, remotes: usize) {
        self.with(|state| state.remotes = remotes as u8);
    }

    // ---- The remote ----

    /// Opens the window for one app.
    pub fn open(&self, now: Instant) {
        self.with(|state| {
            state.expire(now);
            if !state.pairing() {
                state.last = None;
            }
            state.window = Some(now + WINDOW);
        });
    }

    /// Closes the window, and refuses the app that uses it.
    pub fn close(&self) {
        self.with(|state| {
            state.window = None;
            if state.request.as_ref().is_some_and(|request| request.ask == Ask::Pair) {
                state.settle(Outcome::Refused);
            }
        });
    }

    /// What request `number` asks, while it waits.
    pub fn waiting(&self, number: u32, now: Instant) -> Option<Ask> {
        self.with(|state| {
            state.expire(now);
            state.request.as_ref().filter(|r| r.number == number && r.outcome.is_none()).map(|r| r.ask)
        })
    }

    /// The remote's answer to request `number`. False when it does not wait.
    pub fn answer(&self, number: u32, allow: bool, now: Instant) -> bool {
        self.with(|state| {
            state.expire(now);
            let Some((ask, app)) =
                state.request.as_ref().filter(|r| r.number == number && r.outcome.is_none()).map(|r| (r.ask, r.app))
            else {
                return false;
            };
            let allowed = allow
                && match ask {
                    Ask::Pair => {
                        // Its old key is worth nothing from now on
                        state.apps.retain(|entry| entry.app.id != app.id);
                        let entry = Entry { app, online: 0, seen: None, granted: false };
                        let added = state.apps.push(entry).is_ok();
                        if added {
                            state.version = state.version.wrapping_add(1);
                        }
                        added
                    }
                    Ask::Control => match state.entry(&app.id) {
                        Some(entry) => {
                            entry.granted = true;
                            true
                        }
                        None => false,
                    },
                };
            state.settle(if allowed { Outcome::Allowed } else { Outcome::Refused });
            true
        })
    }

    /// Forgets the app with this [`app_number`]. False when there is none.
    pub fn forget(&self, number: u32) -> bool {
        self.with(|state| {
            let before = state.apps.len();
            state.apps.retain(|entry| app_number(&entry.app.id) != number);
            let gone = state.apps.len() != before;
            if gone {
                state.version = state.version.wrapping_add(1);
                if state.request.as_ref().is_some_and(|r| r.ask == Ask::Control && app_number(&r.app.id) == number) {
                    state.settle(Outcome::Refused);
                }
            }
            gone
        })
    }

    /// What the remotes show now.
    pub fn shown(&self, now: Instant) -> Shown {
        self.with(|state| {
            state.expire(now);
            let request = state.request.as_ref().filter(|request| request.outcome.is_none());
            Shown {
                number: request.map_or(0, |r| r.number),
                ask: request.map(|r| r.ask),
                code: request.map_or(0, |r| r.code),
                name: request.map(|r| r.app.name),
                seconds: request.map_or(0, |r| State::left(r.until, now)),
                window_seconds: state.window.map_or(0, |until| State::left(until, now).max(state.pairing() as u8)),
                last: state.last,
            }
        })
    }

    /// The app at `place`, and how many there are.
    pub fn listed(&self, place: usize, now: Instant) -> (Option<Listed>, u8) {
        self.with(|state| {
            let count = state.apps.len() as u8;
            let listed = state.apps.get(place).map(|entry| Listed {
                number: app_number(&entry.app.id),
                name: entry.app.name,
                online: entry.online > 0,
                granted: entry.granted && !away(entry, now),
                minutes: entry.seen.map(|seen| (now.saturating_duration_since(seen).as_secs() / 60) as u32),
            });
            (listed, count)
        })
    }

    // ---- The app ----

    /// Whether the window is open.
    pub fn is_open(&self, now: Instant) -> bool {
        self.with(|state| {
            state.expire(now);
            state.window.is_some()
        })
    }

    /// An app wants to pair: takes the window. Ends with [`Attempt`].
    pub fn begin(&self, id: &AppId, now: Instant) -> Result<Attempt<'_>, Refusal> {
        self.with(|state| {
            state.expire(now);
            if state.window.is_none() {
                Err(Refusal::Closed)
            } else if state.attempt || state.request.is_some() {
                Err(Refusal::Busy)
            } else if !state.room_for(id)
                || state.apps.iter().any(|entry| entry.app.id != *id && app_number(&entry.app.id) == app_number(id))
            {
                // Two apps with the same number can not be told apart: as rare as it gets
                Err(Refusal::Full)
            } else {
                state.attempt = true;
                Ok(Attempt { access: self, asked: false })
            }
        })
    }

    /// App `id` asks for control. `number`: random, see [`request_number`].
    pub fn ask_control(&self, id: &AppId, number: u32, now: Instant) -> Result<Asked<'_>, Refusal> {
        self.with(|state| {
            state.expire(now);
            if state.attempt || state.request.is_some() {
                return Err(Refusal::Busy);
            }
            let app = state.entry(id).ok_or(Refusal::Unknown)?.app;
            if state.remotes == 0 {
                return Err(Refusal::NoRemote);
            }
            state.request =
                Some(Request { number, ask: Ask::Control, app, code: 0, until: now + ANSWER_TIME, outcome: None });
            state.last = None;
            Ok(Asked { access: self, number })
        })
    }

    pub fn key_of(&self, id: &AppId) -> Option<[u8; 32]> {
        self.with(|state| state.entry(id).map(|entry| entry.app.key))
    }

    /// App `id` connected with `key`. False when it was forgotten or paired
    /// anew just now.
    pub fn connected(&self, id: &AppId, key: &[u8; 32], now: Instant) -> bool {
        self.with(|state| {
            let Some(entry) = state.entry(id).filter(|entry| entry.app.key == *key) else { return false };
            if away(entry, now) {
                entry.granted = false;
            }
            entry.online = entry.online.saturating_add(1);
            true
        })
    }

    /// Whether the connection of app `id` with `key` may go on.
    pub fn valid(&self, id: &AppId, key: &[u8; 32]) -> bool {
        self.with(|state| state.entry(id).is_some_and(|entry| entry.app.key == *key))
    }

    pub fn disconnected(&self, id: &AppId, key: &[u8; 32], now: Instant) {
        self.with(|state| {
            if let Some(entry) = state.entry(id).filter(|entry| entry.app.key == *key) {
                entry.online = entry.online.saturating_sub(1);
                entry.seen = Some(now);
            }
        });
    }

    /// Whether app `id` may take control.
    pub fn granted(&self, id: &AppId) -> bool {
        self.with(|state| state.entry(id).is_some_and(|entry| entry.granted))
    }

    /// The app gave up control: it asks again next time.
    pub fn withdraw(&self, id: &AppId) {
        self.with(|state| {
            if let Some(entry) = state.entry(id) {
                entry.granted = false;
            }
        });
    }

    // ---- The storage ----

    /// The apps to store and their version, when they changed.
    pub fn to_store(&self) -> Option<(Vec<PairedApp, MAX_APPS>, u32)> {
        self.with(|state| {
            (state.version != state.stored)
                .then(|| (state.apps.iter().map(|entry| entry.app).collect(), state.version))
        })
    }

    pub fn stored(&self, version: u32) {
        self.with(|state| state.stored = version);
    }
}

/// Offline for so long that a consent ended.
fn away(entry: &Entry, now: Instant) -> bool {
    entry.online == 0 && entry.seen.is_some_and(|seen| now.saturating_duration_since(seen) >= CONSENT_AWAY)
}

/// A request number from 4 random bytes: 1 to 0xFFFFFF.
pub fn request_number(random: [u8; 4]) -> u32 {
    (u32::from_le_bytes(random) & 0x00FF_FFFF).max(1)
}

/// The window is in use. Dropped before the app asked: the window closes.
pub struct Attempt<'a> {
    access: &'a Access,
    asked: bool,
}

impl<'a> Attempt<'a> {
    /// Both sides have the code: puts the question on the remotes.
    pub fn ask(mut self, app: PairedApp, code: u32, number: u32, now: Instant) -> Asked<'a> {
        self.asked = true;
        let access = self.access;
        access.with(|state| {
            state.attempt = false;
            state.last = None;
            let closed = state.window.is_none();
            state.request = Some(Request { number, ask: Ask::Pair, app, code, until: now + ANSWER_TIME, outcome: None });
            if closed {
                // The remote closed it meanwhile
                state.settle(Outcome::Refused);
            }
        });
        Asked { access, number }
    }
}

impl Drop for Attempt<'_> {
    fn drop(&mut self) {
        if !self.asked {
            self.access.with(|state| {
                state.attempt = false;
                state.window = None;
                state.last = Some(Outcome::Cancelled);
            });
        }
    }
}

/// A question that waits for an answer. Dropped: the app gave up.
pub struct Asked<'a> {
    access: &'a Access,
    number: u32,
}

impl Asked<'_> {
    pub fn outcome(&self, now: Instant) -> Option<Outcome> {
        self.access.with(|state| {
            state.expire(now);
            state.request.as_ref().filter(|r| r.number == self.number).and_then(|r| r.outcome)
        })
    }
}

impl Drop for Asked<'_> {
    fn drop(&mut self) {
        self.access.with(|state| {
            if state.request.as_ref().is_some_and(|request| request.number == self.number) {
                state.settle(Outcome::Cancelled);
                state.request = None;
            }
        });
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::format;

    fn app(first: u8) -> PairedApp {
        PairedApp { id: [first; 8], name: AppName::new("OST on laptop").unwrap(), key: [first; 32] }
    }

    fn at(secs: u64) -> Instant {
        Instant::from_secs(secs)
    }

    fn pair(access: &Access, new: PairedApp, now: Instant) {
        access.open(now);
        let asked = access.begin(&new.id, now).unwrap().ask(new, 481_205, 7, now);
        assert!(access.answer(7, true, now));
        assert_eq!(asked.outcome(now), Some(Outcome::Allowed));
    }

    #[test]
    fn names() {
        for good in ["OST", "OST on Kim's laptop", "123456789012345678901234"] {
            assert_eq!(AppName::new(good).unwrap().as_str(), good);
        }
        for bad in ["", "  ", "1234567890123456789012345", "a\"b", "a\\b", "caf\u{e9}", "a\nb"] {
            assert_eq!(AppName::new(bad), None, "{bad:?}");
        }
    }

    #[test]
    fn as_bytes() {
        let longest = PairedApp { name: AppName::new("123456789012345678901234").unwrap(), ..app(3) };
        for app in [app(1), longest] {
            assert_eq!(PairedApp::from_bytes(&app.to_bytes()), Some(app));
        }
        let mut odd = app(1).to_bytes();
        odd[10] = 0;
        assert_eq!(PairedApp::from_bytes(&odd), None);
        assert_eq!(PairedApp::from_bytes(&[0; 64]), None);
    }

    #[test]
    fn the_key_is_not_printed() {
        let text = format!("{:?}", app(200));
        assert!(text.contains("OST on laptop") && !text.contains("key"), "{text}");
    }

    #[test]
    fn pairing_needs_the_window_and_a_yes() {
        let access = Access::new();
        access.start();
        let new = app(1);
        assert_eq!(access.begin(&new.id, at(1)).err(), Some(Refusal::Closed));
        access.open(at(1));
        assert_eq!(access.shown(at(1)).window_seconds, 120);
        let attempt = access.begin(&new.id, at(2)).unwrap();
        // One at a time, and nothing to answer yet
        assert_eq!(access.begin(&app(2).id, at(2)).err(), Some(Refusal::Busy));
        assert_eq!(access.shown(at(2)).number, 0);
        let asked = attempt.ask(new, 481_205, 77, at(3));
        assert_eq!(access.begin(&app(2).id, at(3)).err(), Some(Refusal::Busy));
        let shown = access.shown(at(3));
        assert_eq!((shown.number, shown.ask, shown.code, shown.seconds), (77, Some(Ask::Pair), 481_205, 60));
        assert_eq!(shown.name.unwrap().as_str(), "OST on laptop");
        // Not known before the yes
        assert_eq!((access.key_of(&new.id), asked.outcome(at(4))), (None, None));
        assert!(!access.answer(78, true, at(4)), "another request");
        assert!(access.answer(77, true, at(4)));
        assert!(!access.answer(77, false, at(4)), "only once");
        assert_eq!(asked.outcome(at(4)), Some(Outcome::Allowed));
        drop(asked);
        assert_eq!(access.key_of(&new.id), Some(new.key));
        // The window took its one attempt
        let shown = access.shown(at(5));
        assert_eq!((shown.active(), shown.last), (false, Some(Outcome::Allowed)));
        assert_eq!(access.begin(&app(2).id, at(5)).err(), Some(Refusal::Closed));
    }

    #[test]
    fn every_other_end_closes_the_window_too() {
        let access = Access::new();
        access.start();
        let new = app(1);
        let ends: [(&dyn Fn(), Instant, Outcome); 3] = [
            (&|| assert!(access.answer(7, false, at(10))), at(10), Outcome::Refused),
            (&|| {}, at(60), Outcome::Expired),
            (&|| access.close(), at(10), Outcome::Refused),
        ];
        for (end, later, outcome) in ends {
            access.open(at(0));
            let asked = access.begin(&new.id, at(0)).unwrap().ask(new, 1, 7, at(0));
            assert_eq!(asked.outcome(at(9)), None);
            end();
            assert_eq!(asked.outcome(later), Some(outcome));
            assert!(!access.answer(7, true, later), "too late");
            drop(asked);
            assert_eq!(access.shown(later).last, Some(outcome));
            assert!(!access.is_open(later) && access.key_of(&new.id).is_none());
        }
        // Gave up while it agreed on the key, and while it waited
        access.open(at(0));
        drop(access.begin(&new.id, at(0)).unwrap());
        assert!(!access.is_open(at(0)));
        access.open(at(0));
        drop(access.begin(&new.id, at(0)).unwrap().ask(new, 1, 7, at(0)));
        assert_eq!((access.is_open(at(0)), access.shown(at(0)).last), (false, Some(Outcome::Cancelled)));
        assert!(!access.answer(7, true, at(0)));
        // Closed by the remote while they agreed on the key
        access.open(at(0));
        let attempt = access.begin(&new.id, at(0)).unwrap();
        access.close();
        assert_eq!(attempt.ask(new, 1, 7, at(0)).outcome(at(0)), Some(Outcome::Refused));
    }

    #[test]
    fn the_window_closes_by_itself_but_not_under_an_attempt() {
        let access = Access::new();
        access.start();
        access.open(at(0));
        assert!(access.is_open(at(119)));
        let asked = access.begin(&[1; 8], at(119)).unwrap().ask(app(1), 1, 7, at(119));
        assert!(access.answer(7, true, at(170)));
        assert_eq!(asked.outcome(at(170)), Some(Outcome::Allowed));
        drop(asked);
        access.open(at(200));
        assert!(!access.is_open(at(320)));
    }

    #[test]
    fn eight_apps_and_one_again() {
        let access = Access::new();
        access.start();
        for first in 1..=8 {
            pair(&access, app(first), at(1));
        }
        access.open(at(2));
        assert_eq!(access.begin(&app(9).id, at(2)).err(), Some(Refusal::Full));
        // A refused one did not use the window up
        let again = PairedApp { key: [99; 32], ..app(3) };
        pair(&access, again, at(3));
        assert_eq!(access.key_of(&again.id), Some([99; 32]));
        assert_eq!(access.listed(0, at(3)).1, 8);
        assert!(access.listed(8, at(3)).0.is_none());
        assert!(access.forget(app_number(&again.id)));
        assert!(!access.forget(app_number(&again.id)));
        assert_eq!((access.key_of(&again.id), access.listed(0, at(3)).1), (None, 7));
    }

    #[test]
    fn control_is_asked_apart() {
        let access = Access::new();
        let known = app(1);
        access.restore(&[known]);
        access.start();
        assert!(access.connected(&known.id, &known.key, at(1)));
        assert_eq!(access.ask_control(&known.id, 5, at(1)).err(), Some(Refusal::NoRemote));
        access.set_remotes(1);
        assert_eq!(access.ask_control(&app(2).id, 5, at(1)).err(), Some(Refusal::Unknown));
        let asked = access.ask_control(&known.id, 5, at(1)).unwrap();
        assert_eq!(access.waiting(5, at(1)), Some(Ask::Control));
        assert!(!access.granted(&known.id));
        assert!(access.answer(5, true, at(2)));
        assert_eq!(asked.outcome(at(2)), Some(Outcome::Allowed));
        drop(asked);
        assert!(access.granted(&known.id));
        // Nothing to store: it ends with a restart
        assert!(access.to_store().is_none());
        // Back soon: it still holds. Away for long: not.
        access.disconnected(&known.id, &known.key, at(100));
        assert!(access.connected(&known.id, &known.key, at(699)) && access.granted(&known.id));
        access.disconnected(&known.id, &known.key, at(700));
        assert!(!access.listed(0, at(1300)).0.unwrap().granted);
        assert!(access.connected(&known.id, &known.key, at(1300)) && !access.granted(&known.id));
        // Given up
        let asked = access.ask_control(&known.id, 6, at(1300)).unwrap();
        access.answer(6, true, at(1300));
        drop(asked);
        access.withdraw(&known.id);
        assert!(!access.granted(&known.id));
    }

    #[test]
    fn a_forgotten_app_is_out_at_once() {
        let access = Access::new();
        let known = app(1);
        access.restore(&[known]);
        access.start();
        access.set_remotes(1);
        access.connected(&known.id, &known.key, at(1));
        let asked = access.ask_control(&known.id, 5, at(1)).unwrap();
        assert!(access.forget(app_number(&known.id)));
        assert_eq!(asked.outcome(at(1)), Some(Outcome::Refused));
        assert!(!access.valid(&known.id, &known.key));
        assert!(!access.connected(&known.id, &known.key, at(2)));
        // Paired anew: the old connection does not go on
        drop(asked);
        pair(&access, PairedApp { key: [9; 32], ..known }, at(3));
        assert!(!access.valid(&known.id, &known.key) && access.valid(&known.id, &[9; 32]));
    }

    #[test]
    fn what_is_stored() {
        let access = Access::new();
        access.restore(&[app(1)]);
        access.start();
        assert!(access.to_store().is_none());
        pair(&access, app(2), at(1));
        let (apps, version) = access.to_store().unwrap();
        assert_eq!(apps.as_slice(), [app(1), app(2)]);
        // It changed again while it was written
        access.forget(app_number(&app(1).id));
        access.stored(version);
        let (apps, version) = access.to_store().unwrap();
        assert_eq!(apps.as_slice(), [app(2)]);
        access.stored(version);
        assert!(access.to_store().is_none());
    }

    #[test]
    fn what_the_remote_lists() {
        let access = Access::new();
        access.restore(&[app(1)]);
        access.start();
        assert_eq!(access.listed(0, at(500)).0.unwrap().minutes, None);
        access.connected(&app(1).id, &app(1).key, at(500));
        assert!(access.listed(0, at(500)).0.unwrap().online);
        access.disconnected(&app(1).id, &app(1).key, at(600));
        let listed = access.listed(0, at(731)).0.unwrap();
        assert_eq!((listed.online, listed.minutes, listed.number), (false, Some(2), 0x01_01_01));
        assert_eq!(app_number(&[0; 8]), 1);
        assert_eq!((request_number([0; 4]), request_number([0xFF; 4])), (1, 0xFF_FFFF));
    }
}
