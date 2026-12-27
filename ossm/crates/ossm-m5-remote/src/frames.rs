//! The device link frames next to the 36-byte packet: hello and command from
//! the remote, status from the machine. See `docs/device-link.md`.
//!
//! Little endian, read and written field by field, so the buffer may have any
//! alignment. A longer frame is one of a later version: the rest is ignored.

use hmac::{Hmac, Mac};
use modes::access::{Listed, NAME_SIZE, Shown};
use modes::machine::features;
use sha2::Sha256;

use crate::protocol::{PACKET_SIZE, RENAME};

/// A MAC address.
pub type Address = [u8; 6];

const MAGIC: [u8; 4] = *b"OSSM";
const VERSION: u8 = 1;
const KIND_HELLO: u8 = 1;
const KIND_COMMAND: u8 = 2;
const KIND_STATUS: u8 = 3;
const KIND_REQUEST: u8 = 4;
const KIND_APP: u8 = 5;

pub const HELLO_SIZE: usize = 12;
pub const COMMAND_SIZE: usize = 24;
pub const PROOF_SIZE: usize = 16;
/// What the proof says something about: session, counter, command and value
pub const COMMAND_BODY: core::ops::Range<usize> = 8..COMMAND_SIZE;
/// A command that names the machine: behind the proof (zeros without one) the name
pub const RENAME_SIZE: usize = COMMAND_SIZE + PROOF_SIZE + NAME_SIZE;
pub const STATUS_SIZE: usize = 80;
/// Where the name is in it: older firmware ends there
const STATUS_NAME: usize = 56;
pub const NOTE_SIZE: usize = 68;
/// What the proof of a note says something about
const NOTE_BODY: core::ops::Range<usize> = 8..NOTE_SIZE - PROOF_SIZE;

/// What this firmware reports in its status frames, and `WIFI_SETUP` where
/// there is WiFi.
pub const FEATURES: u16 =
    features::MACHINE | features::OPERATOR | features::ORDERED | features::MANUAL | features::TORQUE | features::TAKE_OVER;

pub const FLAG_MOVING: u16 = 1;
pub const FLAG_HOMED: u16 = 2;
/// The operator is the remote this status goes to.
pub const FLAG_YOU: u16 = 4;
pub const FLAG_TORQUE: u16 = 8;
pub const FLAG_HOME_WIFI: u16 = 16;
pub const FLAG_BLUETOOTH: u16 = 32;
pub const FLAG_WANTS_WIFI: u16 = 64;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    pub session: u32,
    pub counter: u32,
    /// A number of the 36-byte protocol, maybe one this firmware does not know
    pub command: i32,
    pub value: f32,
    /// Shows the remote knows the access key, see [`prove`]
    pub proof: Option<[u8; PROOF_SIZE]>,
}

/// A frame from a remote.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RemoteFrame {
    Hello { features: u16, nonce: u32 },
    Command(Command),
    /// A name for the machine, filled up with zeros. None: only zeros.
    Rename(Command, [u8; NAME_SIZE]),
}

fn bytes<const N: usize>(data: &[u8], offset: usize) -> Option<[u8; N]> {
    data.get(offset..offset + N)?.try_into().ok()
}

fn put<const N: usize>(out: &mut [u8], offset: usize, value: [u8; N]) {
    out[offset..offset + N].copy_from_slice(&value);
}

fn header(out: &mut [u8], kind: u8, features: u16) {
    put(out, 0, MAGIC);
    put(out, 4, [VERSION, kind]);
    put(out, 6, features.to_le_bytes());
}

/// The kind and features of a frame, `None` for another magic or version, and
/// for the size of the original packet (which no frame has).
fn read_header(data: &[u8]) -> Option<(u8, u16)> {
    let ours = data.len() != PACKET_SIZE && data.starts_with(&MAGIC) && data.get(4) == Some(&VERSION);
    ours.then_some(())?;
    Some((*data.get(5)?, u16::from_le_bytes(bytes(data, 6)?)))
}

impl RemoteFrame {
    /// `None` for anything that is not a hello or a command, or is too short.
    pub fn decode(data: &[u8]) -> Option<Self> {
        let (kind, features) = read_header(data)?;
        let word = |offset| bytes(data, offset).map(u32::from_le_bytes);
        match kind {
            KIND_HELLO => {
                let nonce = word(8).filter(|nonce| *nonce != 0)?;
                Some(Self::Hello { features, nonce })
            }
            KIND_COMMAND => {
                let command = Command {
                    session: word(8)?,
                    counter: word(12)?,
                    command: i32::from_le_bytes(bytes(data, 16)?),
                    value: f32::from_le_bytes(bytes(data, 20)?),
                    proof: bytes(data, COMMAND_SIZE),
                };
                Some(match bytes(data, COMMAND_SIZE + PROOF_SIZE) {
                    Some(name) if command.command == RENAME => Self::Rename(command, name),
                    _ => Self::Command(command),
                })
            }
            _ => None,
        }
    }
}

/// The remote's hello, for tests and tools.
pub fn encode_hello(features: u16, nonce: u32) -> [u8; HELLO_SIZE] {
    let mut out = [0; HELLO_SIZE];
    header(&mut out, KIND_HELLO, features);
    put(&mut out, 8, nonce.to_le_bytes());
    out
}

/// The remote's command, without its proof.
pub fn encode_command(command: &Command) -> [u8; COMMAND_SIZE] {
    let mut out = [0; COMMAND_SIZE];
    header(&mut out, KIND_COMMAND, 0);
    put(&mut out, 8, command.session.to_le_bytes());
    put(&mut out, 12, command.counter.to_le_bytes());
    put(&mut out, 16, command.command.to_le_bytes());
    put(&mut out, 20, command.value.to_le_bytes());
    out
}

/// The remote's command that names the machine.
pub fn encode_rename(command: &Command, name: &[u8; NAME_SIZE]) -> [u8; RENAME_SIZE] {
    let mut out = [0; RENAME_SIZE];
    put(&mut out, 0, encode_command(command));
    put(&mut out, COMMAND_SIZE, command.proof.unwrap_or_default());
    put(&mut out, COMMAND_SIZE + PROOF_SIZE, *name);
    out
}

/// `HMAC-SHA256(key, "ossm-link" || device || command body || name)`; `name` is
/// empty for every command but [`RENAME`]
fn proof_mac(key: &[u8; 32], device: &Address, command: &Command, name: &[u8]) -> Hmac<Sha256> {
    let mut mac = <Hmac<Sha256> as Mac>::new_from_slice(key).expect("HMAC takes any key length");
    mac.update(b"ossm-link");
    mac.update(device);
    mac.update(&encode_command(command)[COMMAND_BODY]);
    mac.update(name);
    mac
}

/// The proof for `command` that the remote knows the access key.
pub fn prove(key: &[u8; 32], device: &Address, command: &Command, name: &[u8]) -> [u8; PROOF_SIZE] {
    let mac = proof_mac(key, device, command, name).finalize().into_bytes();
    let mut proof = [0; PROOF_SIZE];
    proof.copy_from_slice(&mac[..PROOF_SIZE]);
    proof
}

/// Whether `command` has the right proof (in constant time).
pub fn proven(key: &[u8; 32], device: &Address, command: &Command, name: &[u8]) -> bool {
    command.proof.is_some_and(|proof| proof_mac(key, device, command, name).verify_truncated_left(&proof).is_ok())
}

/// The machine's status for one remote, the raw values of the contract.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StatusFrame {
    pub features: u16,
    pub device: Address,
    pub state: u8,
    pub fault: u8,
    pub boot: u32,
    pub nonce: u32,
    pub session: u32,
    pub seq: u32,
    /// Counter of the last command handled in this session
    pub ack: u32,
    pub result: u8,
    pub operator: u8,
    pub flags: u16,
    pub pattern: u8,
    pub channel: u8,
    /// See `modes::machine::network_tag`
    pub network: u16,
    /// mm/s
    pub max_speed: u16,
    /// 0.1 mm
    pub travel: u16,
    /// 0.1 mm/s
    pub speed: u16,
    /// 0.1 mm
    pub depth: u16,
    /// 0.1 mm
    pub stroke: u16,
    /// -1000 to 1000
    pub sensation: i16,
    /// The name the user gave the machine, filled up with zeros; none: only zeros
    pub name: [u8; NAME_SIZE],
}

impl StatusFrame {
    pub fn encode(&self) -> [u8; STATUS_SIZE] {
        let mut out = [0; STATUS_SIZE];
        header(&mut out, KIND_STATUS, self.features);
        put(&mut out, 8, self.device);
        put(&mut out, 14, [self.state, self.fault]);
        put(&mut out, 16, self.boot.to_le_bytes());
        put(&mut out, 20, self.nonce.to_le_bytes());
        put(&mut out, 24, self.session.to_le_bytes());
        put(&mut out, 28, self.seq.to_le_bytes());
        put(&mut out, 32, self.ack.to_le_bytes());
        put(&mut out, 36, [self.result, self.operator]);
        put(&mut out, 38, self.flags.to_le_bytes());
        put(&mut out, 40, [self.pattern, self.channel]);
        put(&mut out, 42, self.network.to_le_bytes());
        put(&mut out, 44, self.max_speed.to_le_bytes());
        put(&mut out, 46, self.travel.to_le_bytes());
        put(&mut out, 48, self.speed.to_le_bytes());
        put(&mut out, 50, self.depth.to_le_bytes());
        put(&mut out, 52, self.stroke.to_le_bytes());
        put(&mut out, 54, self.sensation.to_le_bytes());
        put(&mut out, STATUS_NAME, self.name);
        out
    }

    /// As the remote reads it, for tests and tools.
    pub fn decode(data: &[u8]) -> Option<Self> {
        let (KIND_STATUS, features) = read_header(data)? else { return None };
        let word = |offset| bytes(data, offset).map(u32::from_le_bytes);
        let half = |offset| bytes(data, offset).map(u16::from_le_bytes);
        Some(Self {
            features,
            device: bytes(data, 8)?,
            state: *data.get(14)?,
            fault: *data.get(15)?,
            boot: word(16)?,
            nonce: word(20)?,
            session: word(24)?,
            seq: word(28)?,
            ack: word(32)?,
            result: *data.get(36)?,
            operator: *data.get(37)?,
            flags: half(38)?,
            pattern: *data.get(40)?,
            channel: *data.get(41)?,
            network: half(42)?,
            max_speed: half(44)?,
            travel: half(46)?,
            speed: half(48)?,
            depth: half(50)?,
            stroke: half(52)?,
            sensation: bytes(data, 54).map(i16::from_le_bytes)?,
            name: bytes(data, STATUS_NAME).unwrap_or_default(),
        })
    }
}

/// `HMAC-SHA256(key, "ossm-note" || device || kind || body)`: nobody else puts
/// a request on the remote's screen.
fn note_mac(key: &[u8; 32], device: &Address, note: &[u8; NOTE_SIZE]) -> Hmac<Sha256> {
    let mut mac = <Hmac<Sha256> as Mac>::new_from_slice(key).expect("HMAC takes any key length");
    mac.update(b"ossm-note");
    mac.update(device);
    mac.update(&note[5..6]);
    mac.update(&note[NOTE_BODY]);
    mac
}

fn note(kind: u8, session: u32, seq: u32, number: u32) -> [u8; NOTE_SIZE] {
    let mut out = [0; NOTE_SIZE];
    header(&mut out, kind, 0);
    put(&mut out, 8, session.to_le_bytes());
    put(&mut out, 12, seq.to_le_bytes());
    put(&mut out, 16, number.to_le_bytes());
    out
}

fn seal(key: &[u8; 32], device: &Address, mut out: [u8; NOTE_SIZE]) -> [u8; NOTE_SIZE] {
    let mac = note_mac(key, device, &out).finalize().into_bytes();
    out[NOTE_BODY.end..].copy_from_slice(&mac[..PROOF_SIZE]);
    out
}

/// What waits for the user's answer, and whether the window is open.
pub fn encode_request(key: &[u8; 32], device: &Address, session: u32, seq: u32, shown: &Shown) -> [u8; NOTE_SIZE] {
    let mut out = note(KIND_REQUEST, session, seq, shown.number);
    put(&mut out, 20, shown.code.to_le_bytes());
    let ask = shown.ask.map_or(0, |ask| ask as u8);
    put(&mut out, 24, [ask, shown.seconds, shown.window_seconds, shown.last.map_or(0, |last| last as u8)]);
    put(&mut out, 28, shown.name.map_or([0; NAME_SIZE], |name| *name.bytes()));
    seal(key, device, out)
}

/// The app at `place` of `count`.
pub fn encode_app(
    key: &[u8; 32],
    device: &Address,
    session: u32,
    seq: u32,
    place: u8,
    count: u8,
    app: Option<&Listed>,
) -> [u8; NOTE_SIZE] {
    let mut out = note(KIND_APP, session, seq, app.map_or(0, |app| app.number));
    let flags = app.map_or(0, |app| app.online as u8 | (app.granted as u8) << 1);
    put(&mut out, 20, [place, count, flags, 0]);
    put(&mut out, 24, app.and_then(|app| app.minutes).unwrap_or(u32::MAX).to_le_bytes());
    put(&mut out, 28, app.map_or([0; NAME_SIZE], |app| *app.name.bytes()));
    seal(key, device, out)
}

/// Whether a request or app frame comes from the machine (tests and tools).
pub fn note_proven(key: &[u8; 32], device: &Address, data: &[u8; NOTE_SIZE]) -> bool {
    note_mac(key, device, data).verify_truncated_left(&data[NOTE_BODY.end..]).is_ok()
}
