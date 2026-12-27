//! Pairing apps over the device link (`docs/device-link.md`, "Pairing Apps"):
//! what the remote is shown, and what its answers do.

mod common;

use std::sync::LazyLock;

use common::{DEVICE, Rig, Sender, now_ms, with_machine};
use embassy_time::{Instant, Timer};
use modes::access::{AppName, Ask, Listed, Outcome, PairedApp, Shown};
use modes::machine::{CommandResult, LinkRequest, features};
use ossm_m5_remote::frames::{
    Command, NOTE_SIZE, RemoteFrame, StatusFrame, encode_app, encode_command, encode_hello, encode_request, note_proven,
    prove,
};
use ossm_m5_remote::handler::handle_frame;
use ossm_m5_remote::protocol::M5Command;
use pattern_engine::EnginePhase;

const KEY: [u8; 32] = [7; 32];
static APP: LazyLock<PairedApp> =
    LazyLock::new(|| PairedApp { id: [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88], name: name(), key: [5; 32] });

fn name() -> AppName {
    AppName::new("OST on laptop").unwrap()
}

const OPEN: i32 = 44;
const ALLOW: i32 = 45;
const REFUSE: i32 = 46;
const FORGET: i32 = 47;
const NEW_KEY: i32 = 48;
const LIST: i32 = 49;

fn word(note: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(note[at..at + 4].try_into().unwrap())
}

async fn give(rig: &Rig, remote: &mut Sender, number: i32, value: f32, key: Option<[u8; 32]>) -> (CommandResult, Option<[u8; NOTE_SIZE]>) {
    remote.counter += 1;
    let mut command = Command { session: remote.session, counter: remote.counter, command: number, value, proof: None };
    command.proof = key.map(|key| prove(&key, &DEVICE, &command, &[]));
    let mut bytes = encode_command(&command).to_vec();
    bytes.extend(command.proof.into_iter().flatten());
    let answer = handle_frame(&rig.host, &remote.address, &RemoteFrame::decode(&bytes).unwrap(), now_ms()).await;
    let status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
    assert_eq!(status.ack, remote.counter);
    let result = [
        CommandResult::Ok, CommandResult::Rejected, CommandResult::Invalid, CommandResult::Unsupported, CommandResult::NotPaired,
    ];
    (result.into_iter().find(|result| *result as u8 == status.result).unwrap(), answer.note)
}

/// A remote that shows requests.
async fn meet(rig: &Rig, remote: &mut Sender, nonce: u32) -> StatusFrame {
    let hello = RemoteFrame::decode(&encode_hello(7 | features::PAIRING, nonce)).unwrap();
    let answer = handle_frame(&rig.host, &remote.address, &hello, now_ms()).await;
    let status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
    (remote.session, remote.counter) = (status.session, 0);
    status
}

fn told(rig: &Rig, remote: &Sender) -> Option<[u8; NOTE_SIZE]> {
    let due = rig.host.due_notes(now_ms());
    let note = due.iter().find(|(address, _)| *address == remote.address).map(|(_, note)| *note)?;
    assert!(note_proven(&KEY, &DEVICE, &note) && !note_proven(&[8; 32], &DEVICE, &note));
    assert_eq!((note[5], word(&note, 8)), (4, remote.session));
    Some(note)
}

fn start(rig: &Rig) {
    rig.machine().set_access_key(KEY);
    rig.machine().access.start();
    rig.machine().update_link(|link| link.available = true);
}

#[test]
fn the_shared_example_notes() {
    let frames = include_str!("../../../../docs/device-link/frames.txt");
    let key: [u8; 32] = core::array::from_fn(|i| i as u8);
    let mut seen = 0;
    for line in frames.lines().filter(|line| line.contains(" kind=4 ") || line.contains(" kind=5 ")) {
        let mut words = line.split(' ');
        let (title, hex) = (words.next().unwrap(), words.next().unwrap());
        let fields: std::collections::BTreeMap<&str, u32> =
            words.map(|word| word.split_once('=').unwrap()).map(|(name, value)| (name, value.parse().unwrap())).collect();
        let get = |name: &str| fields[name];
        let app = (get("number") != 0).then(name);
        let ours = if get("kind") == 4 {
            let shown = Shown {
                number: get("number"),
                ask: [None, Some(Ask::Pair), Some(Ask::Control)][get("ask") as usize],
                code: get("code"),
                name: app,
                seconds: get("seconds") as u8,
                window_seconds: get("window") as u8,
                last: [None, Some(Outcome::Allowed), Some(Outcome::Refused), Some(Outcome::Expired)][get("last") as usize],
            };
            encode_request(&key, &DEVICE, get("session"), get("seq"), &shown)
        } else {
            let listed = app.map(|name| Listed {
                number: get("number"),
                name,
                online: get("flags") & 1 != 0,
                granted: get("flags") & 2 != 0,
                minutes: (get("minutes") != u32::MAX).then(|| get("minutes")),
            });
            encode_app(&key, &DEVICE, get("session"), get("seq"), get("place") as u8, get("count") as u8, listed.as_ref())
        };
        let ours: String = ours.iter().map(|byte| format!("{byte:02x}")).collect();
        assert_eq!(ours, hex, "{title}");
        seen += 1;
    }
    assert_eq!(seen, 7);
}

#[test]
fn a_new_app_is_shown_and_allowed() {
    with_machine(async |rig| {
        start(&rig);
        let access = &rig.machine().access;
        let mut remote = Sender::new(1);
        let mut old = Sender::new(2);
        assert_ne!(meet(&rig, &mut remote, 5).await.features & features::PAIRING, 0);
        old.hello(&rig, 6).await;
        assert_eq!(told(&rig, &remote), None, "nothing to tell");
        assert!(access.begin(&APP.id, Instant::now()).is_err());

        assert_eq!(give(&rig, &mut remote, OPEN, 1.0, Some(KEY)).await.0, CommandResult::Ok);
        let note = told(&rig, &remote).expect("the window is open");
        assert_eq!((word(&note, 12), word(&note, 16), note[26]), (1, 0, 120));
        // A remote from before this gets nothing it does not know
        assert!(told(&rig, &old).is_none());
        assert_eq!(told(&rig, &remote), None, "not every time");
        Timer::after_millis(500).await;
        assert!(told(&rig, &remote).is_some());

        let asked = access.begin(&APP.id, Instant::now()).unwrap().ask(*APP, 481_205, 0xABCDEF, Instant::now());
        let note = told(&rig, &remote).expect("at once");
        assert_eq!((word(&note, 16), word(&note, 20), note[24], note[25]), (0xABCDEF, 481_205, 1, 60));
        assert_eq!(&note[28..42], b"OST on laptop\0");
        // Only with the proof, and only this request
        for key in [None, Some([8; 32])] {
            assert_eq!(give(&rig, &mut remote, ALLOW, 0xABCDEF as f32, key).await.0, CommandResult::NotPaired);
        }
        assert_eq!(give(&rig, &mut remote, ALLOW, 1.0, Some(KEY)).await.0, CommandResult::Invalid);
        assert_eq!(asked.outcome(Instant::now()), None);
        assert_eq!(give(&rig, &mut remote, ALLOW, 0xABCDEF as f32, Some(KEY)).await.0, CommandResult::Ok);
        assert_eq!(asked.outcome(Instant::now()), Some(Outcome::Allowed));
        // The end is told a few times
        let mut times = 0;
        for _ in 0..50 {
            if let Some(note) = told(&rig, &remote) {
                assert_eq!((word(&note, 16), note[26], note[27]), (0, 0, 1));
                times += 1;
            }
            Timer::after_millis(100).await;
        }
        assert_eq!(times, 4);
        drop(asked);

        // The list, and forgetting
        let (result, note) = give(&rig, &mut remote, LIST, 0.0, Some(KEY)).await;
        let note = note.unwrap();
        assert_eq!((result, note[5], word(&note, 16)), (CommandResult::Ok, 5, 0x112233));
        assert_eq!((note[20], note[21], word(&note, 24)), (0, 1, u32::MAX));
        assert!(give(&rig, &mut remote, LIST, 0.0, None).await.1.is_none());
        assert_eq!(give(&rig, &mut remote, FORGET, 0x112234 as f32, Some(KEY)).await.0, CommandResult::Invalid);
        assert_eq!(give(&rig, &mut remote, FORGET, 0x112233 as f32, Some(KEY)).await.0, CommandResult::Ok);
        let note = give(&rig, &mut remote, LIST, 0.0, Some(KEY)).await.1.unwrap();
        assert_eq!((word(&note, 16), note[21]), (0, 0));
    });
}

#[test]
fn a_new_app_waits_for_standstill_but_control_does_not() {
    with_machine(async |rig| {
        start(&rig);
        let access = &rig.machine().access;
        let mut remote = Sender::new(1);
        meet(&rig, &mut remote, 5).await;
        give(&rig, &mut remote, OPEN, 1.0, Some(KEY)).await;
        let asked = access.begin(&APP.id, Instant::now()).unwrap().ask(*APP, 1, 9, Instant::now());
        remote.command(&rig, M5Command::Speed, 200.0).await;
        remote.command(&rig, M5Command::Depth, 100.0).await;
        remote.command(&rig, M5Command::Stroke, 80.0).await;
        remote.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        Timer::after_millis(500).await;
        assert_eq!(give(&rig, &mut remote, ALLOW, 9.0, Some(KEY)).await.0, CommandResult::Rejected);
        assert_eq!(give(&rig, &mut remote, OPEN, 1.0, Some(KEY)).await.0, CommandResult::Rejected);
        assert_eq!(asked.outcome(Instant::now()), None, "it still waits");
        remote.command(&rig, M5Command::Off, 0.0).await;
        rig.wait(EnginePhase::Paused(0)).await;
        rig.still().await;
        assert_eq!(give(&rig, &mut remote, ALLOW, 9.0, Some(KEY)).await.0, CommandResult::Ok);
        drop(asked);

        remote.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        let asked = access.ask_control(&APP.id, 10, Instant::now()).unwrap();
        assert_eq!(give(&rig, &mut remote, REFUSE, 10.0, Some(KEY)).await.0, CommandResult::Ok);
        assert_eq!(asked.outcome(Instant::now()), Some(Outcome::Refused));
        drop(asked);
        let asked = access.ask_control(&APP.id, 11, Instant::now()).unwrap();
        assert_eq!(give(&rig, &mut remote, ALLOW, 11.0, Some(KEY)).await.0, CommandResult::Ok);
        assert_eq!(asked.outcome(Instant::now()), Some(Outcome::Allowed));
        assert!(access.granted(&APP.id));
        // Nothing about it makes the machine start or stop
        assert!(matches!(rig.m5().status().engine, EnginePhase::Playing(0)));
    });
}

#[test]
fn who_can_answer() {
    with_machine(async |rig| {
        start(&rig);
        let access = &rig.machine().access;
        access.restore(&[*APP]);
        let refused = |now| access.ask_control(&APP.id, 3, now).err().map(|refusal| refusal.name());
        // A remote from before this can not
        let mut old = Sender::new(2);
        old.hello(&rig, 6).await;
        assert_eq!(refused(Instant::now()), Some("no_remote"));
        let mut remote = Sender::new(1);
        meet(&rig, &mut remote, 5).await;
        assert_eq!(refused(Instant::now()), None);
        // Switched off
        Timer::after_millis(11_000).await;
        rig.host.link.expire(now_ms());
        assert_eq!(refused(Instant::now()), Some("no_remote"));
    });
}

#[test]
fn a_new_access_key() {
    with_machine(async |rig| {
        start(&rig);
        let mut remote = Sender::new(1);
        meet(&rig, &mut remote, 5).await;
        // Also when the settings are open: it ends every other use of the key
        assert_eq!(give(&rig, &mut remote, NEW_KEY, 0.0, None).await.0, CommandResult::NotPaired);
        assert_eq!(rig.machine().take_link_request(), None);
        assert_eq!(give(&rig, &mut remote, NEW_KEY, 0.0, Some(KEY)).await.0, CommandResult::Ok);
        assert_eq!(rig.machine().take_link_request(), Some(LinkRequest::NewKey));
        rig.machine().update_link(|link| link.fixed_key = true);
        assert_eq!(give(&rig, &mut remote, NEW_KEY, 0.0, Some(KEY)).await.0, CommandResult::Rejected);
        assert_eq!(rig.machine().take_link_request(), None);
    });
}

#[test]
fn without_a_network_there_is_nothing_to_pair() {
    with_machine(async |rig| {
        rig.machine().set_access_key(KEY);
        let mut remote = Sender::new(1);
        assert_eq!(meet(&rig, &mut remote, 5).await.features & features::PAIRING, 0);
        for command in OPEN..=LIST {
            assert_eq!(give(&rig, &mut remote, command, 1.0, Some(KEY)).await.0, CommandResult::Unsupported);
        }
        assert!(rig.host.due_notes(now_ms()).is_empty());
    });
}
