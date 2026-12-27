//! What the machine does with a packet or frame from the M5 remote. No ESP
//! specifics, so a session is simulated on the host (`tests/`).

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use heapless::Vec;
use log::{info, warn};
use modes::access::{Ask, NAME_SIZE, Outcome};
use modes::machine::{
    Client, CommandResult, FaultCode, LinkRequest, Machine, MachineState, MachineStatus, features, operator_code, operator_name, until_still,
};
use modes::{ModeKey, OssmMode, Rejected, RemoteHandle};
use ossm::MotionObserver;
use pattern_engine::{EnginePhase, PatternEvent, PatternState, PatternUpdate, pattern_list};
use portable_atomic::{AtomicU32, AtomicU64};

use crate::frames::{
    self, Address, FLAG_BLUETOOTH, FLAG_HOME_WIFI, FLAG_HOMED, FLAG_MOVING, FLAG_TORQUE, FLAG_WANTS_WIFI, FLAG_YOU,
    NOTE_SIZE, RemoteFrame, STATUS_SIZE, StatusFrame,
};
use crate::protocol::{
    LINK_DIRECT, LINK_FORGET, LINK_HOME, LINK_NEW_KEY, LINK_SETUP, PAIR_ALLOW, PAIR_FORGET, PAIR_LIST, PAIR_REFUSE, PAIR_WINDOW,
    TAKE_OVER, M5Command, M5Packet, OSSM_ID, RemoteConfig, pattern_index, remote_to_engine, travel_mm,
};

pub type Remote = RemoteHandle<OssmMode>;

/// Without a heartbeat for this long the remote counts as gone (it sends
/// one every 5 s).
pub const MAX_NO_REMOTE_HEARTBEAT_MS: u64 = 10_000;

/// Remotes that can have a session at the same time. One more gets the "no
/// session" status: its commands are not applied, except `Off`.
pub const MAX_SESSIONS: usize = 4;

/// A status is sent at least this often (a check late by one round still
/// makes the second)
const STATUS_INTERVAL_MS: u64 = 900;
/// Time between two statuses that are not an answer
const STATUS_SPACING_MS: u64 = 100;
/// While something waits for an answer of the remote
const NOTE_INTERVAL_MS: u64 = 500;
/// How often the end of it is told, as one can get lost
const NOTE_REPEATS: u8 = 4;

/// A remote that said hello.
struct Session {
    address: Address,
    nonce: u32,
    id: u32,
    heard_ms: u64,
    /// Counter of the last command that came
    counter: u32,
    /// Counter of the last command that was handled, and how it went
    ack: u32,
    result: CommandResult,
    /// The last status sent, with its sequence number
    sent: StatusFrame,
    sent_ms: u64,
    /// The remote shows requests of apps
    pairing: bool,
    /// It can ask to take over
    asks: bool,
    /// Requests and apps sent
    notes: u32,
    /// What it was told last: the request, whether the window is open, and
    /// what came of the request before
    told: (u32, bool, Option<Outcome>),
    told_ms: u64,
    repeats: u8,
}

/// A pressed `On`, or taking over: see [`next_start`].
#[derive(Clone, Copy)]
struct Start {
    from: Address,
    take_over: bool,
    /// Session and counter, `None` for the 36-byte packet
    command: Option<(u32, u32)>,
    generation: u32,
}

/// The link to the remotes: when one was last heard, and their sessions.
pub struct LinkState {
    machine: &'static Machine,
    last_heartbeat_ms: AtomicU64,
    connected: AtomicBool,
    sessions: Mutex<CriticalSectionRawMutex, RefCell<Vec<Session, MAX_SESSIONS>>>,
    /// Sessions started since the machine started
    session_count: AtomicU32,
    /// The remote that last operated with the 36-byte packets, and when it
    /// was last heard: it has no session that ends
    packet_operator: Mutex<CriticalSectionRawMutex, RefCell<Option<(Address, u64)>>>,
    starts: Channel<CriticalSectionRawMutex, Start, 4>,
    /// Bumped by every `Off`: a start from before it is not carried out
    generation: AtomicU32,
    cancel: Signal<CriticalSectionRawMutex, ()>,
}

enum Verdict {
    NoSession,
    Stale,
    /// Overtaken, or came twice
    Old,
    Apply,
}

impl LinkState {
    pub const fn new(machine: &'static Machine) -> Self {
        Self {
            machine,
            last_heartbeat_ms: AtomicU64::new(0),
            connected: AtomicBool::new(false),
            sessions: Mutex::new(RefCell::new(Vec::new())),
            session_count: AtomicU32::new(0),
            packet_operator: Mutex::new(RefCell::new(None)),
            starts: Channel::new(),
            generation: AtomicU32::new(0),
            cancel: Signal::new(),
        }
    }

    pub fn machine(&self) -> &'static Machine {
        self.machine
    }

    pub fn is_connected(&self) -> bool {
        self.connected.load(Ordering::Acquire)
    }

    /// Call about once a second. `Some(false)` when the heartbeat was just
    /// lost (the machine must pause), `Some(true)` when it just came.
    pub fn check_heartbeat(&self, now_ms: u64) -> Option<bool> {
        let last = self.last_heartbeat_ms.load(Ordering::Acquire);
        let was_connected = self.connected.load(Ordering::Acquire);
        let is_connected =
            last > 0 && now_ms.saturating_sub(last) <= MAX_NO_REMOTE_HEARTBEAT_MS;
        self.connected.store(is_connected, Ordering::Release);
        (was_connected != is_connected).then_some(is_connected)
    }

    /// Call about once a second: whether the machine must pause, because the
    /// remote that operates it is gone, or the last one when nobody does.
    /// Someone who only watches can go.
    pub fn operator_lost(&self, now_ms: u64) -> bool {
        let last_gone = self.check_heartbeat(now_ms) == Some(false);
        match self.machine.operator() {
            None => last_gone,
            Some(Client::M5(address)) => {
                let silent = |heard: u64| now_ms.saturating_sub(heard) > MAX_NO_REMOTE_HEARTBEAT_MS;
                let session = self.with_sessions(|sessions| {
                    sessions.iter().find(|session| session.address == address).map(|session| silent(session.heard_ms))
                });
                let packets = self.packet_operator.lock(|cell| {
                    cell.borrow().filter(|(from, _)| *from == address).map(|(_, heard)| silent(heard))
                });
                match (session, packets) {
                    (None, None) => last_gone,
                    (session, packets) => session.unwrap_or(true) && packets.unwrap_or(true),
                }
            }
            Some(_) => false,
        }
    }

    /// Ends the sessions of remotes that are silent for too long: they no
    /// longer operate the machine. Call after [`operator_lost`](Self::operator_lost)
    /// and the pause that may follow it.
    pub fn expire(&self, now_ms: u64) {
        self.expire_sessions(now_ms, true);
    }

    /// Without `operator` the one that operates stays: the machine must pause
    /// before it is free.
    fn expire_sessions(&self, now_ms: u64, operator: bool) {
        let silent = |heard: u64| now_ms.saturating_sub(heard) > MAX_NO_REMOTE_HEARTBEAT_MS;
        let operates = self.machine.operator();
        self.with_sessions(|sessions| {
            sessions.retain(|session| {
                let gone = silent(session.heard_ms) && (operator || operates != Some(Client::M5(session.address)));
                if gone {
                    self.machine.release(Client::M5(session.address));
                }
                !gone
            });
            self.count_remotes(sessions);
        });
        if !operator {
            return;
        }
        self.packet_operator.lock(|cell| {
            let mut operator = cell.borrow_mut();
            if let Some((address, heard)) = *operator
                && silent(heard)
            {
                self.machine.release(Client::M5(address));
                *operator = None;
            }
        });
    }

    /// Whether this remote has a session: it reads the status frames, not the
    /// `On`/`Off` acks.
    pub fn has_session(&self, address: &Address) -> bool {
        self.with_sessions(|sessions| sessions.iter().any(|session| session.address == *address))
    }

    fn with_sessions<T>(&self, f: impl FnOnce(&mut Vec<Session, MAX_SESSIONS>) -> T) -> T {
        self.sessions.lock(|cell| f(&mut cell.borrow_mut()))
    }

    fn heartbeat(&self, now_ms: u64) {
        // Never 0, which means "never heard"
        self.last_heartbeat_ms.store(now_ms.max(1), Ordering::Release);
    }

    /// Any packet or frame from `from` came.
    fn heard(&self, from: &Address, now_ms: u64) {
        self.with_sessions(|sessions| {
            if let Some(session) = sessions.iter_mut().find(|session| session.address == *from) {
                session.heard_ms = now_ms;
            }
        });
        self.packet_operator.lock(|cell| {
            if let Some((address, heard)) = cell.borrow_mut().as_mut()
                && address == from
            {
                *heard = now_ms;
            }
        });
    }

    /// Who can answer the requests of apps.
    fn count_remotes(&self, sessions: &[Session]) {
        self.machine.access.set_remotes(sessions.iter().filter(|session| session.pairing).count());
    }

    /// The session for this hello: the one it has, or a new one. False when
    /// there is no room.
    fn hello(&self, from: &Address, remote_features: u16, nonce: u32, now_ms: u64) -> bool {
        self.expire_sessions(now_ms, false);
        let known = self.with_sessions(|sessions| {
            sessions.iter().find(|session| session.address == *from).map(|session| session.nonce)
        });
        if known == Some(nonce) {
            return true;
        }
        if known.is_some() {
            // It restarted, or lost the machine: what it asked before is old
            self.cancel_starts();
        }
        let session = Session {
            address: *from,
            nonce,
            id: self.new_session_id(),
            heard_ms: now_ms,
            counter: 0,
            ack: 0,
            result: CommandResult::Ok,
            sent: StatusFrame::default(),
            sent_ms: now_ms,
            pairing: remote_features & features::PAIRING != 0,
            asks: remote_features & features::TAKE_OVER != 0,
            notes: 0,
            told: (0, false, None),
            told_ms: 0,
            repeats: 0,
        };
        let id = session.id;
        let stored = self.with_sessions(|sessions| {
            sessions.retain(|session| session.address != *from);
            let stored = sessions.push(session).is_ok();
            self.count_remotes(sessions);
            stored
        });
        if stored {
            info!("New remote session {:08x} for {:02x?}", id, from);
        } else {
            warn!("No room for another remote session: {:02x?}", from);
        }
        stored
    }

    /// Differs from every other session since the start, and with `boot` from
    /// those before it. Not a secret.
    fn new_session_id(&self) -> u32 {
        loop {
            let count = self.session_count.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
            // Every step can be undone, so two counts never give the same
            let mut id = self.machine.boot().wrapping_add(count.wrapping_mul(0x9e37_79b9));
            id = (id ^ (id >> 16)).wrapping_mul(0x85eb_ca6b);
            id = (id ^ (id >> 13)).wrapping_mul(0xc2b2_ae35);
            id ^= id >> 16;
            if id != 0 {
                return id;
            }
        }
    }

    fn judge(&self, from: &Address, command: &frames::Command) -> Verdict {
        self.with_sessions(|sessions| {
            match sessions.iter_mut().find(|session| session.address == *from) {
                None => Verdict::NoSession,
                Some(session) if session.id != command.session => Verdict::Stale,
                Some(session) if command.counter <= session.counter => Verdict::Old,
                Some(session) => {
                    session.counter = command.counter;
                    Verdict::Apply
                }
            }
        })
    }

    /// Remembers how a command of a session went. A later one that was
    /// handled first (an `Off` during a start) stays the last.
    fn finish(&self, from: &Address, session: u32, counter: u32, result: CommandResult) {
        self.with_sessions(|sessions| {
            if let Some(entry) = sessions.iter_mut().find(|s| s.address == *from && s.id == session)
                && counter > entry.ack
            {
                entry.ack = counter;
                entry.result = result;
            }
        });
    }

    /// Queues an `On` for [`next_start`]. False when there is no room.
    fn queue_start(&self, from: &Address, command: Option<(u32, u32)>, take_over: bool) -> bool {
        let generation = self.generation.load(Ordering::Acquire);
        self.starts.try_send(Start { from: *from, take_over, command, generation }).is_ok()
    }

    /// An `On` in a 36-byte packet, carried out by [`next_start`].
    pub fn queue_packet_start(&self, from: &Address, now_ms: u64) {
        self.heard(from, now_ms);
        if !self.queue_start(from, None, false) {
            warn!("Too many starts at once, ignored one");
        }
    }

    /// Every start that was asked for and does not play yet is off, also one
    /// that waits for the mode to change.
    pub fn cancel_starts(&self) {
        self.generation.fetch_add(1, Ordering::AcqRel);
        self.cancel.signal(());
    }

    /// Whether this remote can ask to take over.
    fn asks(&self, from: &Address) -> bool {
        self.with_sessions(|sessions| sessions.iter().any(|session| session.address == *from && session.asks))
    }

    fn claim(&self, from: &Address) {
        self.machine.claim(Client::M5(*from));
    }

    fn claim_packet(&self, from: &Address, now_ms: u64) {
        self.claim(from);
        self.packet_operator.lock(|cell| *cell.borrow_mut() = Some((*from, now_ms)));
    }
}

/// Whether a packet from a sender the machine does not know yet makes it a
/// peer, so the machine answers it (heartbeats and On/Off acks).
///
/// Broadcast or not: a remote that paired before the machine restarted sends
/// to the machine's address directly, and must get its answers again.
pub fn adds_peer(packet: &M5Packet, peer_known: bool) -> bool {
    packet.target == OSSM_ID && !peer_known
}

/// Whether a 36-byte packet gets a heartbeat right away: a remote that looks
/// for its machine listens only briefly on every channel, and the machine may
/// know it from before. Either to every machine in range (`broadcast`), or to
/// this one with value 1, so that others do not take it for their remote.
pub fn answers_search(packet: &M5Packet, broadcast: bool) -> bool {
    (broadcast || packet.value == 1.0) && packet.target == OSSM_ID && packet.command == M5Command::Heartbeat
}

/// The machine as the remotes' packets and frames reach it.
#[derive(Clone, Copy)]
pub struct Host<'a> {
    pub remote: &'a Remote,
    pub link: &'a LinkState,
    pub motion: &'a MotionObserver,
    pub config: RemoteConfig,
}

/// What to send after a packet, a frame or a start.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Answer {
    /// To the remote it came from
    pub status: Option<[u8; STATUS_SIZE]>,
    /// To every remote without a session, which shows it as on or off
    pub ack: Option<M5Command>,
    /// After the status, to the same remote
    pub note: Option<[u8; NOTE_SIZE]>,
}

impl Host<'_> {
    fn machine_status(&self) -> MachineStatus {
        self.link.machine.status(self.remote.status().engine, self.motion.state().phase)
    }

    /// The status as it is now, without what differs per remote.
    fn frame(&self, machine: &MachineStatus) -> StatusFrame {
        let shared = self.link.machine;
        let link = shared.link();
        // Not what the engine has: it follows a moment after the answer
        let PatternState { depth, stroke, speed, sensation } = self.remote.settings();
        let travel = travel_mm(&self.config);
        let max_speed = self.config.max_velocity_mm_s;
        let flag = |on, flag| if on { flag } else { 0 };
        // Rounded; `as` keeps to the range of the type
        let tenths = |value: f64| (value * 10.0 + 0.5) as u16;
        let sensation = sensation * 1000.0;
        StatusFrame {
            features: frames::FEATURES
                // Both need the part of the firmware that stores settings
                | if link.available { features::WIFI_SETUP | features::NAME } else { 0 }
                | if shared.access.available() { features::PAIRING } else { 0 },
            device: shared.id().0,
            state: machine.state as u8,
            fault: machine.fault.map_or(0, |fault| fault as u8),
            boot: shared.boot(),
            operator: operator_code(machine.operator),
            flags: flag(machine.moving, FLAG_MOVING)
                | flag(machine.homed, FLAG_HOMED)
                | flag(ossm::tracking::enabled(), FLAG_TORQUE)
                | flag(shared.home_wifi(), FLAG_HOME_WIFI)
                | flag(link.bluetooth, FLAG_BLUETOOTH)
                | flag(link.wanted, FLAG_WANTS_WIFI),
            pattern: machine.pattern,
            channel: link.channel,
            network: link.network,
            max_speed: (max_speed + 0.5) as u16,
            travel: tenths(travel),
            speed: tenths(speed * max_speed),
            depth: tenths(depth * travel),
            stroke: tenths(stroke * travel),
            sensation: (sensation + if sensation < 0.0 { -0.5 } else { 0.5 }) as i16,
            name: shared.name().1.map_or([0; NAME_SIZE], |name| *name.bytes()),
            ..StatusFrame::default()
        }
    }

    /// The frame for this session, as the next status to its remote.
    fn next_frame(frame: &StatusFrame, machine: &MachineStatus, session: &Session) -> StatusFrame {
        let you = machine.operator == Some(Client::M5(session.address));
        StatusFrame {
            nonce: session.nonce,
            session: session.id,
            seq: session.sent.seq.wrapping_add(1),
            ack: session.ack,
            result: session.result as u8,
            flags: frame.flags | if you { FLAG_YOU } else { 0 },
            ..*frame
        }
    }

    /// The status for `to` right now. `result` replaces that of the last
    /// command, in this status only. Without a session: the "no session" one.
    fn status_for(&self, to: &Address, result: Option<CommandResult>, now_ms: u64) -> [u8; STATUS_SIZE] {
        let machine = self.machine_status();
        let frame = self.frame(&machine);
        self.link.with_sessions(|sessions| {
            let Some(session) = sessions.iter_mut().find(|session| session.address == *to) else {
                let result = CommandResult::StaleSession as u8;
                return StatusFrame { result, ..frame }.encode();
            };
            session.sent = Self::next_frame(&frame, &machine, session);
            session.sent_ms = now_ms;
            let result = result.unwrap_or(session.result) as u8;
            StatusFrame { result, ..session.sent }.encode()
        })
    }

    /// The statuses that are due: something in them changed, or the last was
    /// a while ago. Call about 10 times a second.
    pub fn due_statuses(&self, now_ms: u64) -> Vec<(Address, [u8; STATUS_SIZE]), MAX_SESSIONS> {
        let mut due = Vec::new();
        if self.link.with_sessions(|sessions| sessions.is_empty()) {
            return due;
        }
        let machine = self.machine_status();
        let frame = self.frame(&machine);
        self.link.with_sessions(|sessions| {
            for session in sessions.iter_mut() {
                let next = Self::next_frame(&frame, &machine, session);
                let changed = next != StatusFrame { seq: next.seq, ..session.sent };
                let elapsed = now_ms.saturating_sub(session.sent_ms);
                if elapsed >= STATUS_INTERVAL_MS || (changed && elapsed >= STATUS_SPACING_MS) {
                    session.sent = next;
                    session.sent_ms = now_ms;
                    // As many as there are sessions
                    let _ = due.push((session.address, next.encode()));
                }
            }
        });
        due
    }

    /// What the remotes are to know about apps that ask something. Call about
    /// 10 times a second.
    pub fn due_notes(&self, now_ms: u64) -> Vec<(Address, [u8; NOTE_SIZE]), MAX_SESSIONS> {
        let mut due = Vec::new();
        let machine = self.link.machine;
        if !machine.access.available() {
            return due;
        }
        let shown = machine.access.shown(Instant::from_millis(now_ms));
        let Some(key) = machine.access_key() else { return due };
        self.link.with_sessions(|sessions| {
            for session in sessions.iter_mut().filter(|session| session.pairing) {
                let news = (shown.number, shown.window_seconds != 0, shown.last);
                let changed = session.told != news;
                if changed || shown.active() {
                    session.repeats = NOTE_REPEATS;
                }
                if session.repeats == 0 || !(changed || now_ms.saturating_sub(session.told_ms) >= NOTE_INTERVAL_MS) {
                    continue;
                }
                session.repeats -= 1;
                session.told = news;
                session.told_ms = now_ms;
                session.notes = session.notes.wrapping_add(1);
                let note = frames::encode_request(&key, &machine.id().0, session.id, session.notes, &shown);
                let _ = due.push((session.address, note));
            }
        });
        due
    }

    /// The app at `place` in the list, for the remote that asked.
    fn app_note(&self, to: &Address, place: u32, now_ms: u64) -> Option<[u8; NOTE_SIZE]> {
        let machine = self.link.machine;
        let key = machine.access_key()?;
        let (app, count) = machine.access.listed(place as usize, Instant::from_millis(now_ms));
        self.link.with_sessions(|sessions| {
            let session = sessions.iter_mut().find(|session| session.address == *to)?;
            session.notes = session.notes.wrapping_add(1);
            let (id, seq) = (session.id, session.notes);
            Some(frames::encode_app(&key, &machine.id().0, id, seq, place.min(255) as u8, count, app.as_ref()))
        })
    }

    /// Stands still: the flash may be written, and the network changed.
    fn still(&self) -> bool {
        let status = self.machine_status();
        match status.state {
            MachineState::Ready | MachineState::Paused => true,
            MachineState::Fault => !status.moving,
            MachineState::Homing | MachineState::Active => false,
        }
    }

    /// Whether this remote may start the machine or change how it moves now.
    fn may_operate(&self, from: &Address) -> bool {
        let machine = self.link.machine;
        let may = machine.may_operate(Client::M5(*from), &self.machine_status(), self.link.asks(from));
        if !may {
            info!("Not from this remote: {} operates the machine", operator_name(machine.operator()));
        }
        may
    }

    /// Pauses the machine, ends the control of whoever operates it and gives
    /// it to this remote. It starts nothing.
    async fn take_over(&self, from: &Address) -> CommandResult {
        let me = Client::M5(*from);
        if self.link.machine.operator().is_none_or(|operator| operator == me) {
            self.link.claim(from);
            return CommandResult::Ok;
        }
        let Some(hand_over) = self.link.machine.hand_over() else { return CommandResult::Rejected };
        let _ = self.remote.send(PatternEvent::Pause).await;
        if !until_still(|| self.machine_status()).await {
            warn!("Not taken over: the machine still moves");
            return CommandResult::Rejected;
        }
        hand_over.to(me);
        info!("A remote took over");
        CommandResult::Ok
    }

    /// Whether `command` shows that its remote knows the access key.
    fn proven(&self, command: &frames::Command, name: &[u8]) -> bool {
        let machine = self.link.machine;
        machine.access_key().is_some_and(|key| frames::proven(&key, &machine.id().0, command, name))
    }

    /// Stops, whatever else goes on: also a start that has not played yet.
    async fn off(&self) {
        self.link.cancel_starts();
        // Not accepted: no mode runs that moves, so it stands still already
        let _ = self.remote.send(PatternEvent::Pause).await;
        info!("Paused");
    }
}

/// Apply a packet from the remote. Returns the ack to send to the remotes,
/// if any. `now_ms`: a monotonic clock, for the heartbeat.
///
/// `On` waits until pattern mode runs, up to seconds: queue it instead
/// ([`LinkState::queue_packet_start`]) where a later `Off` must not wait.
pub async fn handle_packet(host: &Host<'_>, from: &Address, packet: &M5Packet, now_ms: u64) -> Option<M5Command> {
    if packet.target != OSSM_ID {
        return None;
    }
    host.link.heard(from, now_ms);
    match packet.command {
        M5Command::On => {
            // The remote treats the ack as the machine's on/off state,
            // so only ack once something is actually playing.
            match turn_on(host, from, false).await {
                Ok(Turned::Not(_)) => {}
                Ok(Turned::Playing) => {
                    host.link.claim_packet(from, now_ms);
                    return Some(M5Command::On);
                }
                Err(rejected) => info!("Not turning on: {:?}", rejected),
            }
        }
        M5Command::Off => {
            // Stopped either way, so the remote may always show off.
            host.off().await;
            return Some(M5Command::Off);
        }
        M5Command::Heartbeat => host.link.heartbeat(now_ms),
        command => {
            if host.may_operate(from) && apply(host, command, packet.value).await == CommandResult::Ok {
                host.link.claim_packet(from, now_ms);
            }
        }
    }
    None
}

/// Apply a frame from the remote. An `On` is only queued: [`next_start`]
/// carries it out and answers it, so an `Off` that comes meanwhile is
/// handled at once.
pub async fn handle_frame(host: &Host<'_>, from: &Address, frame: &RemoteFrame, now_ms: u64) -> Answer {
    let link = host.link;
    link.heard(from, now_ms);
    let command = match frame {
        RemoteFrame::Hello { nonce, features } => {
            link.heartbeat(now_ms);
            link.hello(from, *features, *nonce, now_ms);
            return Answer { status: Some(host.status_for(from, None, now_ms)), ..Answer::default() };
        }
        RemoteFrame::Command(command) => command,
        RemoteFrame::Rename(command, name) => {
            let answer_with = match link.judge(from, command) {
                Verdict::NoSession | Verdict::Old => None,
                Verdict::Stale => Some(CommandResult::StaleSession),
                Verdict::Apply => {
                    link.finish(from, command.session, command.counter, rename(host, command, name));
                    None
                }
            };
            return Answer { status: Some(host.status_for(from, answer_with, now_ms)), ..Answer::default() };
        }
    };

    // Before anything else: a late stop is safe, a refused one is not
    let off = command.command == M5Command::Off as i32;
    if off {
        host.off().await;
    }
    let ack = off.then_some(M5Command::Off);

    let mut answer_with = None;
    let mut note = None;
    match link.judge(from, command) {
        Verdict::NoSession | Verdict::Old => {}
        Verdict::Stale if off => {}
        Verdict::Stale => answer_with = Some(CommandResult::StaleSession),
        Verdict::Apply => {
            let result = if off {
                CommandResult::Ok
            } else if command.command == M5Command::On as i32 {
                match start_now(host, from) {
                    Some(result) => result,
                    None if link.queue_start(from, Some((command.session, command.counter)), false) => {
                        return Answer::default();
                    }
                    None => CommandResult::Rejected,
                }
            } else if command.command == TAKE_OVER {
                // As a start: an `Off` meanwhile must not wait
                if link.queue_start(from, Some((command.session, command.counter)), true) {
                    return Answer::default();
                }
                CommandResult::Rejected
            } else if let Some(request) = link_request(command.command) {
                ask_network(host, request, command).await
            } else if (PAIR_WINDOW..=PAIR_LIST).contains(&command.command) {
                let result = pairing(host, command, now_ms);
                if command.command == PAIR_LIST && result == CommandResult::Ok {
                    note = pattern_index(command.value).and_then(|place| host.app_note(from, place, now_ms));
                }
                result
            } else {
                let result = match M5Command::from_number(command.command) {
                    Some(_) if !host.may_operate(from) => CommandResult::NotInControl,
                    Some(known) => apply(host, known, command.value).await,
                    None => CommandResult::Unsupported,
                };
                if result == CommandResult::Ok {
                    link.claim(from);
                }
                result
            };
            link.finish(from, command.session, command.counter, result);
        }
    }
    Answer { status: Some(host.status_for(from, answer_with, now_ms)), ack, note }
}

/// The WiFi command with this number.
fn link_request(command: i32) -> Option<LinkRequest> {
    match command {
        LINK_SETUP => Some(LinkRequest::Setup),
        LINK_DIRECT => Some(LinkRequest::Direct),
        LINK_HOME => Some(LinkRequest::Home),
        LINK_FORGET => Some(LinkRequest::Forget),
        LINK_NEW_KEY => Some(LinkRequest::NewKey),
        _ => None,
    }
}

/// A name for the machine, from a remote that may open the settings: it is for
/// everyone, and stays. It moves nothing, so whoever operates does not matter.
fn rename(host: &Host<'_>, command: &frames::Command, name: &[u8; NAME_SIZE]) -> CommandResult {
    let machine = host.link.machine;
    let link = machine.link();
    if !link.available {
        return CommandResult::Unsupported;
    }
    if link.locked && !host.proven(command, name) {
        warn!("A name without the right proof");
        return CommandResult::NotPaired;
    }
    let end = name.iter().position(|byte| *byte == 0).unwrap_or(NAME_SIZE);
    match core::str::from_utf8(&name[..end]) {
        Ok(text) if machine.rename(text) => {
            info!("Now called {}", machine.name());
            CommandResult::Ok
        }
        _ => CommandResult::Invalid,
    }
}

/// A WiFi command: for the network to carry out, which also moves this link to
/// another channel. So only while the machine stands still, and from a remote
/// that may: opening the settings also opens the way to the access key.
async fn ask_network(host: &Host<'_>, request: LinkRequest, command: &frames::Command) -> CommandResult {
    let machine = host.link.machine;
    let link = machine.link();
    if !link.available {
        return CommandResult::Unsupported;
    }
    if !host.still() {
        return CommandResult::Rejected;
    }
    // A new key ends every other use of the old one: always with the proof
    let new_key = request == LinkRequest::NewKey;
    if (new_key || (link.locked && request != LinkRequest::Home)) && !host.proven(command, &[]) {
        warn!("WiFi command without the right proof");
        return CommandResult::NotPaired;
    }
    if new_key && link.fixed_key {
        return CommandResult::Rejected;
    }
    if request == LinkRequest::Home {
        if link.network == 0 {
            return CommandResult::Rejected;
        }
    }
    if request == LinkRequest::Setup || new_key {
        // It may restart now, and does once the new WiFi works: that waits for
        // the motor to be off. In a fault it is off already.
        host.link.cancel_starts();
        let _ = host.remote.switch(ModeKey::Idle).await;
    }
    info!("WiFi: {:?}, asked by a remote", request);
    machine.request_link(request);
    CommandResult::Ok
}

/// The commands about apps with a key of their own. The network and the app do
/// the rest: this only passes on what the user says.
fn pairing(host: &Host<'_>, command: &frames::Command, now_ms: u64) -> CommandResult {
    let access = &host.link.machine.access;
    let now = Instant::from_millis(now_ms);
    if !access.available() {
        return CommandResult::Unsupported;
    }
    if !host.proven(command, &[]) {
        warn!("Pairing command without the right proof");
        return CommandResult::NotPaired;
    }
    let Some(value) = pattern_index(command.value) else { return CommandResult::Invalid };
    let done = match command.command {
        PAIR_WINDOW if value == 0 => {
            access.close();
            true
        }
        PAIR_WINDOW => {
            // Agreeing on a key and storing it would hold up the motion
            if !host.still() {
                return CommandResult::Rejected;
            }
            access.open(now);
            info!("An app can pair now");
            true
        }
        PAIR_ALLOW => {
            if access.waiting(value, now) == Some(Ask::Pair) && !host.still() {
                return CommandResult::Rejected;
            }
            access.answer(value, true, now)
        }
        PAIR_REFUSE => access.answer(value, false, now),
        PAIR_FORGET => access.forget(value),
        _ => true,
    };
    if done { CommandResult::Ok } else { CommandResult::Invalid }
}

/// What an `On` gives without starting anything: `None` when it must start.
fn start_now(host: &Host<'_>, from: &Address) -> Option<CommandResult> {
    let machine = host.machine_status();
    match machine.state {
        MachineState::Fault if machine.fault != Some(FaultCode::HomingFailed) => Some(CommandResult::Fault),
        _ if !host.may_operate(from) => Some(CommandResult::NotInControl),
        // Starting homes again
        MachineState::Fault if machine.fault == Some(FaultCode::HomingFailed) && !machine.moving => None,
        MachineState::Fault => Some(CommandResult::Fault),
        MachineState::Active | MachineState::Homing => Some(CommandResult::Ok),
        MachineState::Ready | MachineState::Paused => None,
    }
}

/// Waits for a queued `On` and carries it out, unless an `Off` comes first.
/// Returns the remote it came from and what to answer. `now_ms` is called when
/// it is done.
pub async fn next_start(host: &Host<'_>, now_ms: impl Fn() -> u64) -> (Address, Answer) {
    let link = host.link;
    let start = link.starts.receive().await;
    // From an earlier Off; one after this start changed the generation
    link.cancel.reset();
    let started = if start.generation != link.generation.load(Ordering::Acquire) {
        None
    } else {
        // The first ready branch wins: an Off before a start that is done too
        let carry_out = async {
            if start.take_over {
                Ok(Turned::Not(host.take_over(&start.from).await))
            } else {
                turn_on(host, &start.from, start.command.is_some()).await
            }
        };
        match select(link.cancel.wait(), carry_out).await {
            Either::First(()) => None,
            Either::Second(result) => Some(result),
        }
    };
    let (result, played) = match started {
        None => {
            info!("Stopped before it started");
            (CommandResult::Rejected, false)
        }
        Some(Ok(Turned::Playing)) => (CommandResult::Ok, true),
        Some(Ok(Turned::Not(result))) => (result, false),
        Some(Err(rejected)) => {
            info!("Not turning on: {:?}", rejected);
            (rejected.into(), false)
        }
    };
    let ack = played.then_some(M5Command::On);
    let now = now_ms();
    match start.command {
        Some((session, counter)) => {
            if played {
                link.claim(&start.from);
            }
            link.finish(&start.from, session, counter, result);
            (start.from, Answer { status: Some(host.status_for(&start.from, None, now)), ack, note: None })
        }
        None => {
            if played {
                link.claim_packet(&start.from, now);
            }
            (start.from, Answer { ack, ..Answer::default() })
        }
    }
}

/// The settings and the pattern: everything except `On`, `Off` and the
/// heartbeat.
async fn apply(host: &Host<'_>, command: M5Command, value: f32) -> CommandResult {
    let config = &host.config;
    let value_f64 = f64::from(value);
    let update = match command {
        M5Command::Speed => PatternUpdate::Speed(value_f64 / config.max_velocity_mm_s),
        M5Command::Depth => PatternUpdate::Depth(value_f64 / travel_mm(config)),
        M5Command::Stroke => PatternUpdate::Stroke(value_f64 / travel_mm(config)),
        // Remote sends -100..100; pattern engine expects -1.0..1.0
        M5Command::Sensation => PatternUpdate::Sensation(value_f64 / 100.0),
        M5Command::Pattern => {
            return match pattern_index(value).and_then(remote_to_engine) {
                Some(engine_idx) => select_pattern(host, engine_idx).await.into(),
                None => {
                    warn!("Unknown remote pattern {}", value);
                    CommandResult::Invalid
                }
            };
        }
        M5Command::PatternEngine => {
            return match pattern_index(value) {
                Some(idx) if (idx as usize) < pattern_list().len() => {
                    select_pattern(host, idx as usize).await.into()
                }
                _ => {
                    warn!("Unknown pattern {}", value);
                    CommandResult::Invalid
                }
            };
        }
        // Not supported by this firmware: torque setup, interactive depth
        // setup, reboot and the EJECT add-on
        _ => return CommandResult::Unsupported,
    };
    let result = host.remote.send(update).await;
    if result == Err(Rejected::Invalid) {
        // The 36-byte packet has no answer that tells this to the remote
        warn!("Ignored M5 update: {:?}", update);
    }
    result.into()
}

enum Turned {
    Playing,
    /// Nothing started, this is the result
    Not(CommandResult),
}

/// Enter pattern mode if needed and play the chosen pattern, resuming it if
/// paused. `look_again`: another client may have started the machine while
/// the mode changed, then leave it as it is.
async fn turn_on(host: &Host<'_>, from: &Address, look_again: bool) -> Result<Turned, Rejected> {
    if !host.may_operate(from) {
        return Ok(Turned::Not(CommandResult::NotInControl));
    }
    host.remote.switch(OssmMode::Patterns).await?;
    if look_again && let Some(result) = start_now(host, from) {
        return Ok(Turned::Not(result));
    }
    // Another one may have started it while the mode changed
    if !host.may_operate(from) {
        return Ok(Turned::Not(CommandResult::NotInControl));
    }
    let pattern = usize::from(host.link.machine.pattern(host.remote.status().engine));
    info!("Playing pattern {}", pattern);
    host.remote.send(PatternEvent::Play(pattern)).await?;
    Ok(Turned::Playing)
}

async fn select_pattern(host: &Host<'_>, engine_idx: usize) -> Result<(), Rejected> {
    // Both the legacy roller and direct indices select silently while off. The
    // engine decides: it may be stopping right now.
    if matches!(host.remote.status().engine, EnginePhase::Playing(_)) {
        info!("Switching to pattern {}", pattern_list()[engine_idx].name);
        host.remote.send(PatternEvent::Select(engine_idx)).await?;
    }
    host.link.machine.choose_pattern(engine_idx);
    Ok(())
}
