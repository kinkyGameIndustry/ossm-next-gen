//! What the machine reports about itself, the same to every remote and app:
//! which machine this is, what it is doing, who operates it, and how a
//! command went. See `docs/device-link.md` for the codes and names.

use core::cell::Cell;
use core::fmt;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use ossm::MotionPhase;
use ossm::fault::Fault;
use ossm::homing::HomingStatus;
use pattern_engine::EnginePhase;

use crate::Rejected;
use crate::access::{Access, AppName};

/// What the machine is doing. A client's `unknown` (0) is never sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum MachineState {
    /// Stands still and can start (it may home first).
    Ready = 1,
    Homing = 2,
    /// Playing, held by manual control, or still moving or braking.
    Active = 3,
    /// A pattern is paused and the rod stands still.
    Paused = 4,
    Fault = 5,
}

impl MachineState {
    /// The first line of the table in the contract that applies.
    pub fn derive(
        engine: EnginePhase,
        motion: MotionPhase,
        fault: Option<FaultCode>,
        homing: HomingStatus,
    ) -> Self {
        let moving = matches!(motion, MotionPhase::Moving | MotionPhase::Stopping);
        if fault.is_some() {
            Self::Fault
        } else if engine == EnginePhase::Homing || homing == HomingStatus::Homing {
            Self::Homing
        } else if matches!(engine, EnginePhase::Playing(_) | EnginePhase::Manual) || moving {
            Self::Active
        } else if matches!(engine, EnginePhase::Paused(_)) {
            Self::Paused
        } else {
            Self::Ready
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Ready => "ready",
            Self::Homing => "homing",
            Self::Active => "active",
            Self::Paused => "paused",
            Self::Fault => "fault",
        }
    }
}

/// Why the state is [`MachineState::Fault`]: a raised [`Fault`], or homing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FaultCode {
    MotorUnresponsive = 1,
    MotorPowerCycle = 2,
    BoardSetup = 3,
    Tracking = 4,
    HomingFailed = 5,
}

impl FaultCode {
    /// A raised fault lasts until a restart, so it comes before a failed homing.
    pub fn from_parts(raised: Option<Fault>, homing: HomingStatus) -> Option<Self> {
        match raised {
            Some(Fault::MotorUnresponsive) => Some(Self::MotorUnresponsive),
            Some(Fault::MotorPowerCycle) => Some(Self::MotorPowerCycle),
            Some(Fault::BoardSetup) => Some(Self::BoardSetup),
            Some(Fault::Tracking) => Some(Self::Tracking),
            None if homing == HomingStatus::Failed => Some(Self::HomingFailed),
            None => None,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::MotorUnresponsive => "motor_unresponsive",
            Self::MotorPowerCycle => "motor_power_cycle",
            Self::BoardSetup => "board_setup",
            Self::Tracking => "tracking",
            Self::HomingFailed => "homing_failed",
        }
    }
}

/// How a command went.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum CommandResult {
    Ok = 0,
    /// From before a restart or a lost connection: not applied.
    StaleSession = 1,
    /// The machine can not do this now.
    Rejected = 2,
    /// Unknown pattern, or a value that is not a number.
    Invalid = 3,
    /// This firmware does not know the command.
    Unsupported = 4,
    /// Not while there is a fault.
    Fault = 5,
    NotInControl = 6,
    /// Without a proof that the remote knows the access key.
    NotPaired = 7,
}

impl CommandResult {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Ok => "ok",
            Self::StaleSession => "stale_session",
            Self::Rejected => "rejected",
            Self::Invalid => "invalid",
            Self::Unsupported => "unsupported",
            Self::Fault => "fault",
            Self::NotInControl => "not_in_control",
            Self::NotPaired => "not_paired",
        }
    }
}

impl From<Rejected> for CommandResult {
    fn from(rejected: Rejected) -> Self {
        match rejected {
            Rejected::Invalid => Self::Invalid,
            _ if ossm::fault::raised().is_some() => Self::Fault,
            _ => Self::Rejected,
        }
    }
}

impl From<Result<(), Rejected>> for CommandResult {
    fn from(result: Result<(), Rejected>) -> Self {
        result.map_or_else(Self::from, |()| Self::Ok)
    }
}

/// What a firmware can do, as bits (ESP-NOW) and names (WebSocket).
pub mod features {
    pub const MACHINE: u16 = 1 << 0;
    pub const OPERATOR: u16 = 1 << 1;
    /// ESP-NOW commands with a session and counter.
    pub const ORDERED: u16 = 1 << 2;
    pub const MANUAL: u16 = 1 << 3;
    pub const TORQUE: u16 = 1 << 4;
    /// ESP-NOW only: remotes set up the WiFi, see [`super::Link`].
    pub const WIFI_SETUP: u16 = 1 << 5;
    /// Apps with a key of their own, see [`crate::access`].
    pub const PAIRING: u16 = 1 << 6;
    /// One operator over every remote and app, and asking to take over. In a
    /// hello: the remote can ask, see [`super::Machine::may_operate`].
    pub const TAKE_OVER: u16 = 1 << 7;
    /// The user can name the machine, see [`super::Machine::rename`].
    pub const NAME: u16 = 1 << 8;

    const NAMES: [(u16, &str); 9] = [
        (MACHINE, "machine"),
        (OPERATOR, "operator"),
        (ORDERED, "ordered"),
        (MANUAL, "manual"),
        (TORQUE, "torque"),
        (WIFI_SETUP, "wifi_setup"),
        (PAIRING, "pairing"),
        (TAKE_OVER, "take_over"),
        (NAME, "name"),
    ];

    pub fn names(bits: u16) -> impl Iterator<Item = &'static str> {
        NAMES.into_iter().filter(move |(bit, _)| bits & bit != 0).map(|(_, name)| name)
    }
}

/// How the machine is connected, for remotes that set up its WiFi. Kept up to
/// date by the network.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Link {
    /// Remotes can set up the WiFi: there is a network that takes [`LinkRequest`]s
    pub available: bool,
    /// The radio channel, 0 while unknown
    pub channel: u8,
    /// See [`network_tag`]: the network it tries, uses or remembers, else 0
    pub network: u16,
    /// It wants to be on the home WiFi, whether or not it can be reached now
    pub wanted: bool,
    pub bluetooth: bool,
    /// The settings are locked: only a remote that knows the access key can
    /// open them
    pub locked: bool,
    /// The access key is part of the build and can not be replaced
    pub fixed_key: bool,
}

/// What a remote asks of the network.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkRequest {
    /// Bluetooth on and settings open, off the home WiFi
    Setup,
    /// Without WiFi; remembers the network
    Direct,
    /// On the network it remembers
    Home,
    /// Without WiFi, and the network erased
    Forget,
    /// A new access key and control code, then as `Setup`
    NewKey,
}

/// Tells networks apart without sending their name: CRC-16/CCITT-FALSE of the
/// SSID, never 0.
pub fn network_tag(ssid: &str) -> u16 {
    let crc = ssid.bytes().fold(0xFFFFu16, |crc, byte| {
        (0..8).fold(crc ^ (u16::from(byte) << 8), |crc, _| (crc << 1) ^ if crc & 0x8000 != 0 { 0x1021 } else { 0 })
    });
    crc.max(1)
}

/// What a WebSocket client says it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum App {
    Viewer,
    /// OSSM Streaming Tools.
    Ost,
    Other,
}

impl App {
    pub fn parse(name: Option<&str>) -> Self {
        match name {
            Some("viewer") => Self::Viewer,
            Some("ost") => Self::Ost,
            _ => Self::Other,
        }
    }
}

/// One remote or app. Two of the same kind differ.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Client {
    /// An M5 remote, by its MAC address.
    M5([u8; 6]),
    /// The Bluetooth remote (there is one connection).
    Ble,
    /// A WebSocket client, by its connection.
    Web { id: u8, app: App },
}

/// The operator's code. `None` is `free`, 0.
pub fn operator_code(client: Option<Client>) -> u8 {
    match client {
        None => 0,
        Some(Client::M5(_)) => 1,
        Some(Client::Ble) => 2,
        Some(Client::Web { app: App::Viewer, .. }) => 3,
        Some(Client::Web { app: App::Ost, .. }) => 4,
        Some(Client::Web { app: App::Other, .. }) => 5,
    }
}

pub fn operator_name(client: Option<Client>) -> &'static str {
    ["free", "m5", "ble", "viewer", "ost", "app"][usize::from(operator_code(client))]
}

/// The chip's factory MAC address. `Display` writes 12 lowercase hex digits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceId(pub [u8; 6]);

impl fmt::Display for DeviceId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.0.iter().try_for_each(|byte| write!(f, "{byte:02x}"))
    }
}

/// Room for a name the user gave the machine. A remote's screen has no more.
pub const MAX_OWN_NAME: usize = 20;

/// The machine's name: the one the user gave it, else e.g. `OSSM 42AB`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceName(pub DeviceId, pub Option<AppName>);

impl fmt::Display for DeviceName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(own) = &self.1 {
            return f.write_str(own.as_str());
        }
        let id = self.0.0;
        write!(f, "OSSM {:02X}{:02X}", id[4], id[5])
    }
}

/// What the machine reports at one moment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MachineStatus {
    pub state: MachineState,
    pub moving: bool,
    pub homed: bool,
    pub fault: Option<FaultCode>,
    pub operator: Option<Client>,
    /// The pattern that plays, is paused, or that a remote's `On` would start.
    pub pattern: u8,
}

impl MachineStatus {
    /// Confirmed standstill.
    pub fn still(&self) -> bool {
        !self.moving && !matches!(self.state, MachineState::Homing | MachineState::Active)
    }
}

/// A pattern chosen while another plays counts at once: the engine gets this
/// long to change over before what really plays is reported again.
const PATTERN_CHANGE: Duration = Duration::from_secs(1);

#[derive(Clone, Copy)]
struct PatternChoice {
    chosen: u8,
    chosen_at: Option<Instant>,
    /// The pattern the engine had when last looked at
    engine: Option<u8>,
}

impl PatternChoice {
    /// Follows the engine: what plays, also when another client chose it. A
    /// pattern chosen while one is paused stays, as `On` starts it.
    fn follow(&mut self, engine: EnginePhase, now: Instant) {
        let (idx, playing) = match engine {
            EnginePhase::Playing(idx) => (idx as u8, true),
            EnginePhase::Paused(idx) => (idx as u8, false),
            _ => {
                self.engine = None;
                return;
            }
        };
        let changing = self.chosen_at.is_some_and(|at| now.saturating_duration_since(at) < PATTERN_CHANGE);
        if self.engine != Some(idx) || (playing && !changing) {
            self.chosen = idx;
            self.chosen_at = None;
        }
        self.engine = Some(idx);
    }
}

#[derive(Clone, Copy)]
struct Shared {
    id: DeviceId,
    /// The name the user gave it, and whether that is still to be stored
    own_name: Option<AppName>,
    name_changed: bool,
    boot: u32,
    home_wifi: bool,
    link: Link,
    /// Who last gave a command that starts or changes motion
    last: Option<Client>,
    /// The WebSocket client in control
    in_control: Option<Client>,
    /// Someone takes over: until that is done nobody operates
    handing_over: bool,
    pattern: PatternChoice,
}

/// While it exists nobody may operate the machine, see [`Machine::hand_over`].
pub struct HandOver<'a>(&'a Machine);

impl Drop for HandOver<'_> {
    fn drop(&mut self) {
        self.0.change(|shared| shared.handing_over = false);
    }
}

/// How long a machine that was told to pause gets to stand still.
const STANDSTILL_TIMEOUT: Duration = Duration::from_secs(2);

/// What all remotes share about the machine. The firmware has one, see
/// [`shared`].
pub struct Machine {
    shared: Mutex<CriticalSectionRawMutex, Cell<Shared>>,
    access_key: Mutex<CriticalSectionRawMutex, Cell<Option<[u8; 32]>>>,
    link_request: Signal<CriticalSectionRawMutex, LinkRequest>,
    /// The apps with a key of their own
    pub access: Access,
}

static MACHINE: Machine = Machine::new();

/// The firmware's machine.
pub const fn shared() -> &'static Machine {
    &MACHINE
}

impl Machine {
    pub const fn new() -> Self {
        let shared = Mutex::new(Cell::new(Shared {
            id: DeviceId([0; 6]),
            own_name: None,
            name_changed: false,
            boot: 0,
            home_wifi: false,
            link: Link { available: false, channel: 0, network: 0, wanted: false, bluetooth: false, locked: false, fixed_key: false },
            last: None,
            in_control: None,
            handing_over: false,
            pattern: PatternChoice { chosen: 0, chosen_at: None, engine: None },
        }));
        Self { shared, access_key: Mutex::new(Cell::new(None)), link_request: Signal::new(), access: Access::new() }
    }

    fn read(&self) -> Shared {
        self.shared.lock(Cell::get)
    }

    fn change<T>(&self, f: impl FnOnce(&mut Shared) -> T) -> T {
        self.shared.lock(|cell| {
            let mut shared = cell.get();
            let result = f(&mut shared);
            cell.set(shared);
            result
        })
    }

    /// Called once by the platform, before the remotes start. `boot`: a random
    /// number, new at every start.
    pub fn identify(&self, mac: [u8; 6], boot: u32) {
        self.change(|shared| {
            shared.id = DeviceId(mac);
            shared.boot = boot;
        });
    }

    pub fn id(&self) -> DeviceId {
        self.read().id
    }

    pub fn name(&self) -> DeviceName {
        let shared = self.read();
        DeviceName(shared.id, shared.own_name)
    }

    /// Names the machine, `""` for the name it has by itself. False for a name
    /// that is too long or has characters a remote cannot show. The platform
    /// stores it once the machine stands still, see [`Self::name_to_store`].
    pub fn rename(&self, name: &str) -> bool {
        let name = name.trim();
        let own = match AppName::new(name) {
            Some(own) if name.len() <= MAX_OWN_NAME => Some(own),
            None if name.is_empty() => None,
            _ => return false,
        };
        self.change(|shared| {
            shared.name_changed |= shared.own_name != own;
            shared.own_name = own;
        });
        true
    }

    /// The stored name, at start.
    pub fn restore_name(&self, name: AppName) {
        self.change(|shared| shared.own_name = Some(name));
    }

    /// The name to store when it changed (`Some(None)`: none). Counts as stored
    /// from then on.
    pub fn name_to_store(&self) -> Option<Option<AppName>> {
        self.change(|shared| core::mem::take(&mut shared.name_changed).then_some(shared.own_name))
    }

    pub fn boot(&self) -> u32 {
        self.read().boot
    }

    /// Set by the network when the machine gets on or off the home WiFi.
    pub fn set_home_wifi(&self, connected: bool) {
        self.change(|shared| shared.home_wifi = connected);
    }

    pub fn home_wifi(&self) -> bool {
        self.read().home_wifi
    }

    /// Changes what the network says about the connection. `f` runs with the
    /// interrupts off: nothing in it may wait, such as a call to the radio driver.
    pub fn update_link(&self, f: impl FnOnce(&mut Link)) {
        self.change(|shared| f(&mut shared.link));
    }

    pub fn link(&self) -> Link {
        self.read().link
    }

    /// The key a remote proves to know before it opens locked settings.
    pub fn set_access_key(&self, key: [u8; 32]) {
        self.access_key.lock(|cell| cell.set(Some(key)));
    }

    pub fn access_key(&self) -> Option<[u8; 32]> {
        self.access_key.lock(Cell::get)
    }

    /// For the network to carry out. The last one counts.
    pub fn request_link(&self, request: LinkRequest) {
        self.link_request.signal(request);
    }

    /// Waits for the next request (the network).
    pub async fn next_link_request(&self) -> LinkRequest {
        self.link_request.wait().await
    }

    /// The request that waits, if any (tests).
    pub fn take_link_request(&self) -> Option<LinkRequest> {
        self.link_request.try_take()
    }

    /// `client` gave an accepted command that starts the machine or changes
    /// how it moves. Not for stop and pause.
    ///
    /// Anyone else's control over the WebSocket ends with it.
    pub fn claim(&self, client: Client) {
        self.change(|shared| {
            if shared.last != Some(client) && shared.in_control != Some(client) {
                shared.in_control = None;
            }
            shared.last = Some(client);
        });
    }

    /// Whether `client` may start the machine or change how it moves. While
    /// it moves only its operator may. While it stands still a client that
    /// can ask to take over (`asks`) must do that first; an older one has only
    /// its commands to say so. Not for stop and pause: those are for everyone.
    pub fn may_operate(&self, client: Client, status: &MachineStatus, asks: bool) -> bool {
        if self.read().handing_over {
            return false;
        }
        match self.operator() {
            None => true,
            Some(operator) if operator == client => true,
            Some(_) => !asks && status.still(),
        }
    }

    /// `client` takes over from whoever operates. Hold on to the result, pause
    /// the machine and wait for [`until_still`]; then [`HandOver::to`]. `None`
    /// when someone else is taking over already.
    pub fn hand_over(&self) -> Option<HandOver<'_>> {
        self.change(|shared| !core::mem::replace(&mut shared.handing_over, true)).then(|| HandOver(self))
    }

    /// The WebSocket client in control, if any.
    pub fn in_control(&self) -> Option<Client> {
        self.read().in_control
    }

    /// The WebSocket client `client` is in control: the operator while nobody
    /// else is.
    pub fn take_control(&self, client: Client) {
        self.change(|shared| shared.in_control = Some(client));
    }

    /// `client` is gone, or gave up control.
    pub fn release(&self, client: Client) {
        self.change(|shared| {
            for held in [&mut shared.last, &mut shared.in_control] {
                if *held == Some(client) {
                    *held = None;
                }
            }
        });
    }

    /// A connection of `client` ended, or gave up control. An M5 remote also
    /// operates without one.
    pub fn release_control(&self, client: Client) {
        if !matches!(client, Client::M5(_)) {
            return self.release(client);
        }
        self.change(|shared| {
            if shared.in_control == Some(client) {
                shared.in_control = None;
            }
        });
    }

    pub fn operator(&self) -> Option<Client> {
        let shared = self.read();
        shared.last.or(shared.in_control)
    }

    /// A client chose pattern `idx`: the one a remote's `On` starts.
    pub fn choose_pattern(&self, idx: usize) {
        self.change(|shared| {
            shared.pattern.chosen = idx as u8;
            shared.pattern.chosen_at = Some(Instant::now());
        });
    }

    /// The pattern that plays, is paused, or that a remote's `On` would start.
    pub fn pattern(&self, engine: EnginePhase) -> u8 {
        self.change(|shared| {
            shared.pattern.follow(engine, Instant::now());
            shared.pattern.chosen
        })
    }

    /// The status as far as the engine knows, where the motion is not at hand.
    pub fn engine_status(&self, engine: EnginePhase) -> MachineStatus {
        self.status(engine, MotionPhase::Ready)
    }

    pub fn status(&self, engine: EnginePhase, motion: MotionPhase) -> MachineStatus {
        let homing = ossm::homing::info().status;
        let fault = FaultCode::from_parts(ossm::fault::raised(), homing);
        MachineStatus {
            state: MachineState::derive(engine, motion, fault, homing),
            // The motion controller reports no phase while the board homes
            moving: matches!(motion, MotionPhase::Moving | MotionPhase::Stopping) || homing == HomingStatus::Homing,
            homed: homing == HomingStatus::Homed,
            fault,
            operator: self.operator(),
            pattern: self.pattern(engine),
        }
    }
}

impl HandOver<'_> {
    /// The machine stands still: `client` operates it from now on, and nobody
    /// else is in control.
    pub fn to(self, client: Client) {
        self.0.change(|shared| {
            shared.last = matches!(client, Client::M5(_) | Client::Ble).then_some(client);
            shared.in_control = matches!(client, Client::Web { .. }).then_some(client);
        });
    }
}

/// Waits until the machine stands still. False when that takes too long.
pub async fn until_still(status: impl Fn() -> MachineStatus) -> bool {
    let end = Instant::now() + STANDSTILL_TIMEOUT;
    while !status().still() {
        if Instant::now() >= end {
            return false;
        }
        Timer::after(Duration::from_millis(20)).await;
    }
    true
}

impl Default for Machine {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::string::ToString;
    use std::vec::Vec;

    const ENGINES: [EnginePhase; 6] = [
        EnginePhase::Idle,
        EnginePhase::Homing,
        EnginePhase::Ready,
        EnginePhase::Playing(3),
        EnginePhase::Paused(3),
        EnginePhase::Manual,
    ];
    const MOTIONS: [MotionPhase; 6] = [
        MotionPhase::Disabled,
        MotionPhase::Enabled,
        MotionPhase::Ready,
        MotionPhase::Moving,
        MotionPhase::Stopping,
        MotionPhase::Paused,
    ];
    const HOMINGS: [HomingStatus; 4] =
        [HomingStatus::NotHomed, HomingStatus::Homing, HomingStatus::Homed, HomingStatus::Failed];
    const FAULTS: [Option<Fault>; 5] = [
        None,
        Some(Fault::MotorUnresponsive),
        Some(Fault::MotorPowerCycle),
        Some(Fault::BoardSetup),
        Some(Fault::Tracking),
    ];

    /// Every combination, against the contract's table read from the top.
    #[test]
    fn state_table() {
        for raised in FAULTS {
            for homing in HOMINGS {
                for engine in ENGINES {
                    for motion in MOTIONS {
                        let state = MachineState::derive(engine, motion, FaultCode::from_parts(raised, homing), homing);
                        let still = !matches!(motion, MotionPhase::Moving | MotionPhase::Stopping);
                        let context = std::format!("{raised:?} {homing:?} {engine:?} {motion:?}");
                        let expected = if raised.is_some() || homing == HomingStatus::Failed {
                            "fault"
                        } else if homing == HomingStatus::Homing || engine == EnginePhase::Homing {
                            "homing"
                        } else {
                            match (engine, still) {
                                (EnginePhase::Playing(_) | EnginePhase::Manual, _) | (_, false) => "active",
                                (EnginePhase::Paused(_), true) => "paused",
                                _ => "ready",
                            }
                        };
                        assert_eq!(state.name(), expected, "{context}");
                        // Standstill is only claimed when the rod stands still
                        if matches!(state, MachineState::Ready | MachineState::Paused) {
                            assert!(still, "{context}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn codes_and_names() {
        let states = [MachineState::Ready, MachineState::Homing, MachineState::Active, MachineState::Paused, MachineState::Fault];
        assert_eq!(states.map(|s| s as u8), [1, 2, 3, 4, 5]);
        let faults: Vec<_> = FAULTS.into_iter().flatten()
            .map(|f| FaultCode::from_parts(Some(f), HomingStatus::Failed).unwrap())
            .chain(FaultCode::from_parts(None, HomingStatus::Failed))
            .map(|f| (f as u8, f.name()))
            .collect();
        assert_eq!(faults, [
            (1, "motor_unresponsive"),
            (2, "motor_power_cycle"),
            (3, "board_setup"),
            (4, "tracking"),
            (5, "homing_failed"),
        ]);
        assert_eq!(FaultCode::from_parts(None, HomingStatus::Homed), None);
        use CommandResult::*;
        let results = [Ok, StaleSession, Rejected, Invalid, Unsupported, Fault, NotInControl, NotPaired].map(|r| (r as u8, r.name()));
        assert_eq!(results, [
            (0, "ok"),
            (1, "stale_session"),
            (2, "rejected"),
            (3, "invalid"),
            (4, "unsupported"),
            (5, "fault"),
            (6, "not_in_control"),
            (7, "not_paired"),
        ]);
        assert_eq!(features::names(0b11011).collect::<Vec<_>>(), ["machine", "operator", "manual", "torque"]);
        assert_eq!(features::names(1 << 2 | 1 << 9).collect::<Vec<_>>(), ["ordered"]);
    }

    #[test]
    fn network_tags() {
        // The check value of CRC-16/CCITT-FALSE
        assert_eq!(network_tag("123456789"), 0x29B1);
        assert_eq!(network_tag("MyNetwork"), 32916);
        assert_ne!(network_tag("MyNetwork"), network_tag("MyNetwork_5G"));
        // Never 0, which means none
        let zero = (0..=0xFFFFu32).filter_map(char::from_u32).map(|c| c.to_string()).any(|ssid| network_tag(&ssid) == 0);
        assert!(!zero);
    }

    #[test]
    fn identity() {
        let machine = Machine::new();
        machine.identify([0x24, 0x58, 0x7c, 0x7c, 0x42, 0xab], 0x9f3c_21a7);
        assert_eq!(machine.id().to_string(), "24587c7c42ab");
        assert_eq!(machine.name().to_string(), "OSSM 42AB");
        assert_eq!(machine.name_to_store(), None);
        // The longest there is room for; spaces around it do not count
        for good in ["Bedroom", " Bedroom 2 ", "12345678901234567890"] {
            assert!(machine.rename(good));
            assert_eq!(machine.name().to_string(), good.trim());
            assert_eq!(machine.name_to_store(), Some(AppName::new(good.trim())));
        }
        for bad in ["123456789012345678901", "a\"b", "a\\b", "caf\u{e9}", "a\nb"] {
            assert!(!machine.rename(bad), "{bad:?}");
        }
        assert_eq!(machine.name().to_string(), "12345678901234567890");
        // The same again is not written again
        assert!(machine.rename("12345678901234567890"));
        assert_eq!(machine.name_to_store(), None);
        assert!(machine.rename("  "));
        assert_eq!(machine.name().to_string(), "OSSM 42AB");
        assert_eq!(machine.name_to_store(), Some(None));
        machine.restore_name(AppName::new("Bedroom").unwrap());
        assert_eq!((machine.name().to_string().as_str(), machine.name_to_store()), ("Bedroom", None));
        assert_eq!(machine.boot(), 0x9f3c_21a7);
    }

    #[test]
    fn the_last_claim_operates_until_it_is_released() {
        let machine = Machine::new();
        let (one, two) = (Client::M5([1; 6]), Client::M5([2; 6]));
        let web = |id, app| Client::Web { id, app };
        let name = || operator_name(machine.operator());
        assert_eq!((name(), operator_code(None)), ("free", 0));

        machine.claim(one);
        machine.claim(two);
        // The other remote going away changes nothing
        machine.release(one);
        assert_eq!(machine.operator(), Some(two));
        // In control over the WebSocket: only while nobody else operates
        machine.take_control(web(0, App::Ost));
        assert_eq!(name(), "m5");
        machine.release(two);
        assert_eq!((name(), operator_code(machine.operator())), ("ost", 4));
        machine.claim(web(0, App::Ost));
        // Two of them differ
        machine.release(web(1, App::Ost));
        assert_eq!((name(), machine.in_control()), ("ost", Some(web(0, App::Ost))));
        // Another one operates: that control is over
        machine.claim(Client::Ble);
        assert_eq!((name(), machine.in_control()), ("ble", None));
        machine.release(Client::Ble);
        assert_eq!(name(), "free");
        // An M5 remote goes on without its connection
        machine.claim(one);
        machine.take_control(one);
        machine.release_control(one);
        assert_eq!((name(), machine.in_control()), ("m5", None));
        machine.release(one);
        for (text, expected) in [(Some("viewer"), "viewer"), (Some("ost"), "ost"), (Some("watch"), "app"), (None, "app")] {
            assert_eq!(operator_name(Some(web(0, App::parse(text)))), expected);
        }
    }

    #[test]
    fn who_may_operate() {
        let machine = Machine::new();
        let (m5, ost) = (Client::M5([1; 6]), Client::Web { id: 0, app: App::Ost });
        let status = |state, moving| MachineStatus { state, moving, homed: true, fault: None, operator: None, pattern: 0 };
        let still = [status(MachineState::Ready, false), status(MachineState::Paused, false), status(MachineState::Fault, false)];
        let busy = [
            status(MachineState::Active, false),
            status(MachineState::Active, true),
            status(MachineState::Homing, false),
            status(MachineState::Fault, true),
        ];
        // Nobody does: anyone may
        for status in still.iter().chain(&busy) {
            assert!(machine.may_operate(m5, status, true) && machine.may_operate(ost, status, false));
        }
        machine.claim(m5);
        for status in &busy {
            assert!(machine.may_operate(m5, status, true));
            assert!(!machine.may_operate(ost, status, true) && !machine.may_operate(ost, status, false));
        }
        for status in &still {
            assert!(machine.may_operate(m5, status, true));
            // One that can ask has to; an older one can not
            assert!(!machine.may_operate(ost, status, true) && machine.may_operate(ost, status, false));
        }
        // While someone takes over: nobody, and only one at a time
        let hand_over = machine.hand_over().unwrap();
        assert!(machine.hand_over().is_none());
        assert!(!machine.may_operate(m5, &still[0], true) && !machine.may_operate(ost, &still[0], false));
        // Given up halfway: as before
        drop(hand_over);
        assert!(machine.may_operate(m5, &busy[0], true));
        machine.hand_over().unwrap().to(ost);
        assert_eq!((machine.operator(), machine.in_control()), (Some(ost), Some(ost)));
        assert!(!machine.may_operate(m5, &still[0], true) && machine.may_operate(ost, &busy[0], true));
        machine.hand_over().unwrap().to(m5);
        assert_eq!((machine.operator(), machine.in_control()), (Some(m5), None));
    }

    #[test]
    fn the_pattern_follows_what_plays() {
        let at = Instant::from_millis;
        let mut choice = PatternChoice { chosen: 0, chosen_at: None, engine: None };
        let choose = |choice: &mut PatternChoice, idx, now| {
            choice.chosen = idx;
            choice.chosen_at = Some(now);
        };
        // Chosen while off
        choose(&mut choice, 7, at(0));
        choice.follow(EnginePhase::Idle, at(5_000));
        assert_eq!(choice.chosen, 7);
        // Another client plays 5, then stops
        choice.follow(EnginePhase::Playing(5), at(6_000));
        choice.follow(EnginePhase::Idle, at(7_000));
        assert_eq!(choice.chosen, 5);
        // Chosen while 5 plays: at once, though the engine still changes over
        choice.follow(EnginePhase::Playing(5), at(8_000));
        choose(&mut choice, 2, at(8_100));
        choice.follow(EnginePhase::Playing(5), at(8_200));
        assert_eq!(choice.chosen, 2);
        choice.follow(EnginePhase::Playing(2), at(8_300));
        assert_eq!(choice.chosen, 2);
        // The engine did not follow: what really plays
        choose(&mut choice, 9, at(9_000));
        choice.follow(EnginePhase::Playing(2), at(10_100));
        assert_eq!(choice.chosen, 2);
        // Chosen while paused: `On` starts it, however long it takes
        choice.follow(EnginePhase::Paused(2), at(11_000));
        choose(&mut choice, 4, at(11_100));
        choice.follow(EnginePhase::Paused(2), at(60_000));
        assert_eq!(choice.chosen, 4);
        // Another client resumes the paused one
        choice.follow(EnginePhase::Playing(2), at(61_000));
        assert_eq!(choice.chosen, 2);
        // And pauses another
        choice.follow(EnginePhase::Paused(8), at(62_000));
        assert_eq!(choice.chosen, 8);
    }
}
