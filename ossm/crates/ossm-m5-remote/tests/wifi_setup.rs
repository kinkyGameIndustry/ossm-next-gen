//! The WiFi commands of the device link (`docs/device-link.md`, "Setting Up
//! The WiFi"): who may give them, and when.

mod common;

use common::{DEVICE, HOMING_MS, Rig, Sender, now_ms, with_machine};
use embassy_time::Timer;
use modes::machine::{CommandResult, LinkRequest, features, network_tag};
use ossm_m5_remote::frames::{
    Command, FLAG_BLUETOOTH, FLAG_HOME_WIFI, FLAG_WANTS_WIFI, RemoteFrame, StatusFrame, encode_command, encode_rename, prove,
};
use ossm_m5_remote::handler::{answers_search, handle_frame, handle_packet};
use ossm_m5_remote::protocol::{M5Command, M5Packet, OSSM_ID};
use pattern_engine::EnginePhase;

const KEY: [u8; 32] = [7; 32];
const SETUP: i32 = 40;
const DIRECT: i32 = 41;
const HOME: i32 = 42;
const FORGET: i32 = 43;

fn result(result: CommandResult) -> u8 {
    result as u8
}

/// The next command of `remote`'s session, with a proof made with `key`.
async fn wifi(rig: &Rig, remote: &mut Sender, number: i32, key: Option<[u8; 32]>) -> StatusFrame {
    remote.counter += 1;
    let mut command =
        Command { session: remote.session, counter: remote.counter, command: number, value: 0.0, proof: None };
    let mut bytes = encode_command(&command).to_vec();
    if let Some(key) = key {
        command.proof = Some(prove(&key, &DEVICE, &command, &[]));
        bytes.extend(command.proof.unwrap());
    }
    let frame = RemoteFrame::decode(&bytes).unwrap();
    let answer = handle_frame(&rig.host, &remote.address, &frame, now_ms()).await;
    StatusFrame::decode(&answer.status.unwrap()).unwrap()
}

fn on_home_wifi(rig: &Rig) {
    rig.machine().set_access_key(KEY);
    rig.machine().set_home_wifi(true);
    rig.machine().update_link(|link| {
        link.available = true;
        link.channel = 11;
        link.network = network_tag("MyNetwork");
        link.wanted = true;
        link.locked = true;
    });
}

#[test]
fn without_a_network_the_commands_are_unsupported() {
    with_machine(async |rig| {
        let mut remote = Sender::new(1);
        let status = remote.hello(&rig, 5).await;
        assert_eq!(status.features & features::WIFI_SETUP, 0);
        assert_eq!((status.channel, status.network), (0, 0));
        for command in [SETUP, DIRECT, HOME, FORGET] {
            let status = wifi(&rig, &mut remote, command, Some(KEY)).await;
            assert_eq!(status.result, result(CommandResult::Unsupported));
            assert_eq!(status.ack, remote.counter);
        }
        assert_eq!(rig.machine().take_link_request(), None);
    });
}

#[test]
fn the_status_says_how_it_is_connected() {
    with_machine(async |rig| {
        on_home_wifi(&rig);
        let mut remote = Sender::new(1);
        let status = remote.hello(&rig, 5).await;
        assert_ne!(status.features & features::WIFI_SETUP, 0);
        assert_eq!((status.channel, status.network), (11, network_tag("MyNetwork")));
        let link = |status: &StatusFrame| status.flags & (FLAG_HOME_WIFI | FLAG_BLUETOOTH | FLAG_WANTS_WIFI);
        assert_eq!(link(&status), FLAG_HOME_WIFI | FLAG_WANTS_WIFI);
        // The router is gone: sent at once, not only with the next regular one
        Timer::after_millis(200).await;
        rig.machine().set_home_wifi(false);
        rig.machine().update_link(|link| {
            link.channel = 1;
            link.bluetooth = true;
        });
        let status = rig.due(&remote).expect("a status");
        assert_eq!((status.channel, link(&status)), (1, FLAG_BLUETOOTH | FLAG_WANTS_WIFI));
    });
}

#[test]
fn locked_settings_need_the_right_proof() {
    with_machine(async |rig| {
        on_home_wifi(&rig);
        let mut remote = Sender::new(1);
        remote.hello(&rig, 5).await;
        for command in [SETUP, DIRECT, FORGET] {
            for key in [None, Some([8; 32])] {
                let status = wifi(&rig, &mut remote, command, key).await;
                assert_eq!(status.result, result(CommandResult::NotPaired));
            }
        }
        assert_eq!(rig.machine().take_link_request(), None);
        // A proof is for one command of one session
        let command = Command {
            session: remote.session,
            counter: remote.counter + 1,
            command: DIRECT,
            value: 0.0,
            proof: None,
        };
        let stolen = prove(&KEY, &DEVICE, &command, &[]);
        remote.counter += 2;
        let other = Command { counter: remote.counter, proof: Some(stolen), ..command };
        let answer = handle_frame(&rig.host, &remote.address, &RemoteFrame::Command(other), now_ms()).await;
        assert_eq!(StatusFrame::decode(&answer.status.unwrap()).unwrap().result, result(CommandResult::NotPaired));
        assert_eq!(rig.machine().take_link_request(), None);

        for (command, request) in
            [(SETUP, LinkRequest::Setup), (DIRECT, LinkRequest::Direct), (FORGET, LinkRequest::Forget)]
        {
            let status = wifi(&rig, &mut remote, command, Some(KEY)).await;
            assert_eq!((status.result, status.ack), (0, remote.counter));
            assert_eq!(rig.machine().take_link_request(), Some(request));
            // Twice on the air: carried out once
            remote.counter -= 1;
            wifi(&rig, &mut remote, command, Some(KEY)).await;
            assert_eq!(rig.machine().take_link_request(), None);
        }
        // Back to the home WiFi opens nothing
        assert_eq!(wifi(&rig, &mut remote, HOME, None).await.result, 0);
        assert_eq!(rig.machine().take_link_request(), Some(LinkRequest::Home));
    });
}

#[test]
fn open_settings_need_no_proof() {
    with_machine(async |rig| {
        rig.machine().update_link(|link| {
            link.available = true;
            link.bluetooth = true;
        });
        let mut remote = Sender::new(1);
        remote.hello(&rig, 5).await;
        assert_eq!(wifi(&rig, &mut remote, SETUP, None).await.result, 0);
        assert_eq!(rig.machine().take_link_request(), Some(LinkRequest::Setup));
        // It remembers no network
        assert_eq!(wifi(&rig, &mut remote, HOME, None).await.result, result(CommandResult::Rejected));
        assert_eq!(rig.machine().take_link_request(), None);
    });
}

#[test]
fn only_while_it_stands_still() {
    with_machine(async |rig| {
        on_home_wifi(&rig);
        HOMING_MS.store(1000, std::sync::atomic::Ordering::Relaxed);
        let mut remote = Sender::new(1);
        remote.hello(&rig, 5).await;
        let refused = async |remote: &mut Sender| {
            for command in [SETUP, DIRECT, HOME, FORGET] {
                let status = wifi(&rig, remote, command, Some(KEY)).await;
                assert_eq!(status.result, result(CommandResult::Rejected));
            }
            assert_eq!(rig.machine().take_link_request(), None);
        };
        remote.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Homing).await;
        refused(&mut remote).await;
        remote.command(&rig, M5Command::Speed, 200.0).await;
        remote.command(&rig, M5Command::Depth, 100.0).await;
        remote.command(&rig, M5Command::Stroke, 80.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        Timer::after_millis(500).await;
        refused(&mut remote).await;
        remote.command(&rig, M5Command::Off, 0.0).await;
        rig.wait(EnginePhase::Paused(0)).await;
        rig.still().await;
        let status = wifi(&rig, &mut remote, SETUP, Some(KEY)).await;
        assert_eq!((status.result, status.state), (0, 1), "and the motor is off for the restart");
        assert_eq!(rig.machine().take_link_request(), Some(LinkRequest::Setup));
        // Nothing starts again by itself, and a new On works as before
        Timer::after_millis(2000).await;
        assert!(!matches!(rig.m5().status().engine, EnginePhase::Playing(_)));
        remote.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
    });
}

#[test]
fn a_36_byte_packet_carries_no_wifi_command() {
    with_machine(async |rig| {
        rig.machine().update_link(|link| link.available = true);
        let packet = M5Packet { command: M5Command::Heartbeat, target: OSSM_ID, ..Default::default() };
        let mut bytes = zerocopy::IntoBytes::as_bytes(&packet).to_vec();
        for number in [SETUP, DIRECT, HOME, FORGET] {
            bytes[24..28].copy_from_slice(&number.to_le_bytes());
            assert_eq!(M5Packet::decode(&bytes), None);
        }
        // What a search is
        assert!(answers_search(&packet, true));
        assert!(!answers_search(&packet, false), "the regular heartbeat of a remote");
        assert!(answers_search(&M5Packet { value: 1.0, ..packet }, false));
        assert!(!answers_search(&M5Packet { target: 99, ..packet }, true));
        assert!(!answers_search(&M5Packet { command: M5Command::Speed, ..packet }, true));
        assert_eq!(handle_packet(&rig.host, &[1; 6], &packet, now_ms()).await, None);
        assert_eq!(rig.machine().take_link_request(), None);
    });
}

/// Names the machine, with a proof made with `key` for `proven`.
async fn rename(rig: &Rig, remote: &mut Sender, name: &str, key: Option<[u8; 32]>, proven: &str) -> StatusFrame {
    let bytes = |name: &str| {
        let mut out = [0; 24];
        out[..name.len()].copy_from_slice(name.as_bytes());
        out
    };
    remote.counter += 1;
    let mut command = Command { session: remote.session, counter: remote.counter, command: 51, value: 0.0, proof: None };
    command.proof = key.map(|key| prove(&key, &DEVICE, &command, &bytes(proven)));
    let frame = RemoteFrame::decode(&encode_rename(&command, &bytes(name))).unwrap();
    let answer = handle_frame(&rig.host, &remote.address, &frame, now_ms()).await;
    StatusFrame::decode(&answer.status.unwrap()).unwrap()
}

#[test]
fn a_remote_names_the_machine() {
    with_machine(async |rig| {
        let (mut remote, mut other) = (Sender::new(1), Sender::new(2));
        // Nothing here stores a name
        assert_eq!(remote.hello(&rig, 5).await.features & features::NAME, 0);
        assert_eq!(rename(&rig, &mut remote, "Bedroom", None, "").await.result, result(CommandResult::Unsupported));

        rig.machine().set_access_key(KEY);
        rig.machine().update_link(|link| link.available = true);
        assert_ne!(other.hello(&rig, 6).await.features & features::NAME, 0);
        let status = rename(&rig, &mut remote, "Bedroom", None, "").await;
        assert_eq!((status.result, status.ack), (result(CommandResult::Ok), remote.counter));
        assert_eq!(&status.name[..8], b"Bedroom\0");
        // It is nobody's turn by that, and nothing moves
        assert_eq!(rig.machine().operator(), None);
        // The other remote hears it
        Timer::after_millis(200).await;
        assert_eq!(&rig.due(&other).unwrap().name[..8], b"Bedroom\0");
        assert_eq!(rename(&rig, &mut remote, "123456789012345678901", None, "").await.result, result(CommandResult::Invalid));
        assert_eq!(rename(&rig, &mut remote, "a\"b", None, "").await.result, result(CommandResult::Invalid));

        // Late, or from another session: not applied
        remote.counter -= 1;
        rename(&rig, &mut remote, "Late", None, "").await;
        let session = remote.session;
        remote.session += 100;
        assert_eq!(rename(&rig, &mut remote, "Stale", None, "").await.result, result(CommandResult::StaleSession));
        remote.session = session;
        assert_eq!(rig.machine().name().to_string(), "Bedroom");

        // On the home WiFi only who knows the key, and only that name
        on_home_wifi(&rig);
        for (key, proven) in [(None, ""), (Some([8; 32]), "Study"), (Some(KEY), "Other")] {
            assert_eq!(rename(&rig, &mut remote, "Study", key, proven).await.result, result(CommandResult::NotPaired));
        }
        assert_eq!(rename(&rig, &mut remote, "Study", Some(KEY), "Study").await.result, result(CommandResult::Ok));
        assert_eq!(rig.machine().name().to_string(), "Study");
        // None of its own
        let status = rename(&rig, &mut remote, "", Some(KEY), "").await;
        assert_eq!((status.result, status.name), (result(CommandResult::Ok), [0; 24]));
        assert_eq!(rig.machine().name().to_string(), "OSSM 42AB");
    });
}
