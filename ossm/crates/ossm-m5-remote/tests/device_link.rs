//! The device link (`docs/device-link.md`): the frames against the shared
//! examples, and whole sessions against the real supervisor.

mod common;

use std::collections::BTreeMap;

use common::{BOOT, CONFIG, DEVICE, Rig, Sender, now_ms, with_machine};
use embassy_time::Timer;
use modes::ModeKey;
use modes::machine::{App, Client, CommandResult};
use ossm_m5_remote::frames::{
    Command, FEATURES, FLAG_HOMED, FLAG_HOME_WIFI, FLAG_MOVING, FLAG_YOU, RemoteFrame, StatusFrame, encode_command,
    encode_hello, encode_rename, prove, proven,
};
use ossm_m5_remote::handler::{MAX_NO_REMOTE_HEARTBEAT_MS, MAX_SESSIONS, handle_packet};
use ossm_m5_remote::protocol::{M5Command, M5Packet, OSSM_ID, travel_mm};
use pattern_engine::{EnginePhase, PatternEvent, PatternUpdate, pattern_list};

/// Made by hand from the contract, not by this code. Never change them here.
const FRAMES: &str = include_str!("../../../../docs/device-link/frames.txt");

/// The access key of the examples
const KEY: [u8; 32] = {
    let mut key = [0; 32];
    let mut i = 0;
    while i < 32 {
        key[i] = i as u8;
        i += 1;
    }
    key
};

const READY: u8 = 1;
const HOMING: u8 = 2;
const ACTIVE: u8 = 3;
const PAUSED: u8 = 4;

struct Example {
    name: &'static str,
    bytes: Vec<u8>,
    fields: BTreeMap<&'static str, f64>,
}

impl Example {
    fn get<T: TryFrom<i64>>(&self, field: &str) -> T {
        let value = self.fields.get(field).unwrap_or_else(|| panic!("{}: no {field}", self.name));
        T::try_from(*value as i64).ok().expect("in range")
    }
}

fn examples() -> Vec<Example> {
    FRAMES
        .lines()
        .filter(|line| !line.starts_with('#') && !line.is_empty())
        .map(|line| {
            let mut words = line.split(' ');
            let (name, hex) = (words.next().unwrap(), words.next().unwrap());
            Example {
                name,
                bytes: (0..hex.len()).step_by(2).map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap()).collect(),
                fields: words.map(|word| word.split_once('=').unwrap()).map(|(k, v)| (k, v.parse().unwrap())).collect(),
            }
        })
        .collect()
}

fn name_of(fields: &BTreeMap<&str, f64>) -> [u8; 24] {
    let mut name = [0; 24];
    if fields.get("named") == Some(&1.0) {
        name[..7].copy_from_slice(b"Bedroom");
    }
    name
}

#[test]
fn the_shared_example_frames() {
    let mut kinds = [0; 6];
    for example in examples() {
        let Example { name, bytes, fields } = &example;
        let kind: usize = example.get("kind");
        kinds[kind] += 1;
        match kind {
            1 => {
                let (features, nonce) = (example.get("features"), example.get("nonce"));
                assert_eq!(RemoteFrame::decode(bytes), Some(RemoteFrame::Hello { features, nonce }), "{name}");
                assert_eq!(encode_hello(features, nonce).as_slice(), bytes, "{name}");
            }
            2 => {
                let mut command = Command {
                    session: example.get("session"),
                    counter: example.get("counter"),
                    command: example.get("command"),
                    value: fields["value"] as f32,
                    proof: None,
                };
                if fields.contains_key("named") {
                    let name = name_of(&fields);
                    let mut rename = command;
                    // A proof covers the name too; without one there are zeros
                    rename.proof = Some([0; 16]);
                    if fields.contains_key("proof") {
                        rename.proof = Some(prove(&KEY, &DEVICE, &command, &name));
                        assert!(proven(&KEY, &DEVICE, &rename, &name) && !proven(&KEY, &DEVICE, &rename, &[0x41; 24]));
                    }
                    assert_eq!(RemoteFrame::decode(bytes), Some(RemoteFrame::Rename(rename, name)), "{name:?}");
                    assert_eq!(encode_rename(&rename, &name).as_slice(), bytes);
                    continue;
                }
                let mut expected = encode_command(&command).to_vec();
                if fields.contains_key("proof") {
                    command.proof = Some(prove(&KEY, &DEVICE, &command, &[]));
                    expected.extend(command.proof.unwrap());
                    assert!(proven(&KEY, &DEVICE, &command, &[]));
                }
                assert_eq!(RemoteFrame::decode(bytes), Some(RemoteFrame::Command(command)), "{name}");
                assert_eq!(&expected, bytes, "{name}");
            }
            3 => {
                let status = StatusFrame {
                    features: example.get("features"),
                    device: DEVICE,
                    state: example.get("state"),
                    fault: example.get("fault"),
                    boot: example.get("boot"),
                    nonce: example.get("nonce"),
                    session: example.get("session"),
                    seq: example.get("seq"),
                    ack: example.get("ack"),
                    result: example.get("result"),
                    operator: example.get("operator"),
                    flags: example.get("flags"),
                    pattern: example.get("pattern"),
                    // Not in the examples from before the WiFi setup
                    channel: fields.get("channel").map_or(0, |_| example.get("channel")),
                    network: fields.get("network").map_or(0, |_| example.get("network")),
                    max_speed: example.get("max_speed"),
                    travel: example.get("travel"),
                    speed: example.get("speed"),
                    depth: example.get("depth"),
                    stroke: example.get("stroke"),
                    sensation: example.get("sensation"),
                    name: name_of(&fields),
                };
                assert_eq!(StatusFrame::decode(bytes), Some(status), "{name}");
                let known = if fields.contains_key("named") { 80 } else { 56 };
                assert_eq!(&status.encode()[..known], &bytes[..known], "{name}");
                // The machine does not take its own kind of frame
                assert_eq!(RemoteFrame::decode(bytes), None, "{name}");
            }
            // See `pairing.rs`; the machine does not take them either
            4 | 5 => assert_eq!(RemoteFrame::decode(bytes), None, "{name}"),
            _ => panic!("{name}"),
        }
    }
    assert!(kinds[1] >= 1 && kinds[2] >= 8 && kinds[3] >= 10, "{kinds:?}");
}

#[test]
fn odd_frames() {
    let hello = encode_hello(7, 5);
    let command = encode_command(&Command { session: 1, counter: 2, command: 10, value: 0.0, proof: None });
    for good in [hello.as_slice(), command.as_slice()] {
        let expected = RemoteFrame::decode(good);
        assert!(expected.is_some());
        // Every shorter one is refused, and longer ones read the same, but
        // for the size of the original packet
        for len in 0..good.len() {
            assert_eq!(RemoteFrame::decode(&good[..len]), None);
        }
        let mut longer = good.to_vec();
        while longer.len() < 80 {
            longer.push(0xee);
            // From 40 bytes a command has a proof, whatever it is
            let read = RemoteFrame::decode(&longer).map(|frame| match frame {
                RemoteFrame::Command(command) => {
                    assert_eq!(command.proof.is_some(), longer.len() >= 40);
                    RemoteFrame::Command(Command { proof: None, ..command })
                }
                hello => hello,
            });
            assert_eq!(read, expected.filter(|_| longer.len() != 36), "{}", longer.len());
        }
        // Any alignment
        for shift in 1..4 {
            let mut shifted = vec![0u8; shift];
            shifted.extend_from_slice(good);
            assert_eq!(RemoteFrame::decode(&shifted[shift..]), expected);
        }
        // Another magic, version or kind
        for (offset, value) in [(0, b'X'), (4, 2), (5, 3), (5, 0)] {
            let mut other = good.to_vec();
            other[offset] = value;
            assert_eq!(RemoteFrame::decode(&other), None);
        }
    }
    assert_eq!(RemoteFrame::decode(&encode_hello(7, 0)), None, "nonce 0 means no session");
}

async fn settle() {
    Timer::after_millis(200).await;
}

/// The whole story of one remote, with an app beside it.
#[test]
fn session() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        // The machine was set up by another client before
        rig.web.send(PatternUpdate::Depth(0.75)).await.unwrap();
        rig.web.send(PatternUpdate::Sensation(-0.4)).await.unwrap();
        rig.machine().choose_pattern(14);
        rig.machine().set_home_wifi(true);
        settle().await;

        // Hello: a session and the machine's own settings to take over
        let status = m5.hello(&rig, 0x1122_3344).await;
        assert_eq!((status.nonce, status.seq, status.ack, status.result), (0x1122_3344, 1, 0, 0));
        assert_eq!((status.device, status.boot, status.features), (DEVICE, BOOT, FEATURES));
        assert_ne!(status.session, 0);
        assert_eq!((status.state, status.operator, status.pattern), (READY, 0, 14));
        assert_eq!(status.flags & !FLAG_HOMED, FLAG_HOME_WIFI);
        assert_eq!((status.max_speed, status.speed, status.sensation), (600, 0, -400));
        assert_eq!(f64::from(status.depth), (travel_mm(&CONFIG) * 7.5).round());
        // It counts as a heartbeat
        assert_eq!(rig.host.link.check_heartbeat(now_ms()), Some(true));
        // The same nonce keeps the session and its counter
        let first = m5.session;
        m5.command(&rig, M5Command::Speed, 0.0).await;
        let again = m5.hello(&rig, 0x1122_3344).await;
        assert_eq!((again.session, again.seq, again.ack), (first, 3, 1));

        // Settings are answered with what the machine made of them
        let status = m5.status(&rig, M5Command::Speed, 150.0).await;
        assert_eq!((status.ack, status.result), (2, 0));
        assert_eq!(status.operator, 1);
        assert_eq!(status.flags & FLAG_YOU, FLAG_YOU);
        assert_eq!(status.speed, 1500);
        settle().await;
        assert_eq!(rig.m5().status().pattern.speed, 0.25);
        let status = m5.status(&rig, M5Command::PatternEngine, 7.0).await;
        assert_eq!((status.pattern, status.state), (7, READY));
        // Refused ones too, and the session goes on
        for (command, value, result) in [
            (M5Command::Speed, f32::NAN, CommandResult::Invalid),
            (M5Command::PatternEngine, 99.0, CommandResult::Invalid),
            (M5Command::Reboot, 0.0, CommandResult::Unsupported),
            (M5Command::Heartbeat, 0.0, CommandResult::Unsupported),
        ] {
            let status = m5.status(&rig, command, value).await;
            assert_eq!((status.ack, status.result), (m5.counter, result as u8), "{command:?}");
        }
        m5.counter += 1;
        let answer = m5.raw(&rig, m5.session, m5.counter, 1234, 0.0).await;
        assert_eq!(StatusFrame::decode(&answer.status.unwrap()).unwrap().result, CommandResult::Unsupported as u8);

        // On: answered once it is carried out; older remotes get their ack
        let on = m5.command(&rig, M5Command::On, 0.0).await;
        assert_eq!((on.status, on.ack), (None, None));
        rig.wait(EnginePhase::Homing).await;
        let (to, started) = rig.started.borrow_mut().pop().unwrap();
        assert_eq!((to, started.ack), (m5.address, Some(M5Command::On)));
        let status = StatusFrame::decode(&started.status.unwrap()).unwrap();
        assert_eq!((status.ack, status.result), (m5.counter, 0));
        // On again while homing or playing changes nothing
        let status = m5.status(&rig, M5Command::On, 0.0).await;
        assert_eq!((status.ack, status.result, status.state), (m5.counter, 0, HOMING));
        rig.wait(EnginePhase::Playing(7)).await;
        let status = m5.status(&rig, M5Command::On, 0.0).await;
        assert_eq!((status.result, status.state), (0, ACTIVE));
        assert_eq!(status.flags & (FLAG_HOMED | FLAG_MOVING), FLAG_HOMED | FLAG_MOVING);
        assert_eq!(rig.m5().status().engine, EnginePhase::Playing(7));

        // An app takes over: the remote sees its settings, pattern and name
        let ost = Client::Web { id: 1, app: App::Ost };
        rig.web.send(PatternUpdate::Speed(0.5)).await.unwrap();
        rig.web.send(PatternEvent::Play(2)).await.unwrap();
        rig.machine().claim(ost);
        rig.wait(EnginePhase::Playing(2)).await;
        settle().await;
        let status = rig.due(&m5).expect("it changed");
        assert_eq!((status.speed, status.pattern, status.operator), (3000, 2, 4));
        assert_eq!(status.flags & FLAG_YOU, 0);
        // While the app moves it the remote changes nothing
        for (command, value) in [(M5Command::PatternEngine, 5.0), (M5Command::Speed, 100.0), (M5Command::On, 0.0)] {
            let status = m5.status(&rig, command, value).await;
            assert_eq!((status.ack, status.result), (m5.counter, CommandResult::NotInControl as u8), "{command:?}");
            assert_eq!((status.speed, status.pattern, status.operator), (3000, 2, 4));
        }
        // It can stop, and then this older one takes over with what it does
        m5.command(&rig, M5Command::Off, 0.0).await;
        rig.wait(EnginePhase::Paused(2)).await;
        rig.still().await;
        assert_eq!(rig.machine().operator(), Some(ost));
        let status = m5.status(&rig, M5Command::PatternEngine, 5.0).await;
        assert_eq!((status.pattern, status.operator, status.flags & FLAG_YOU), (5, 1, FLAG_YOU));
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(5)).await;

        // Overtaken or doubled: ignored but answered
        let before = rig.m5().status();
        for counter in [m5.counter, 1, 0] {
            let answer = m5.raw(&rig, m5.session, counter, M5Command::Speed as i32, 600.0).await;
            let status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
            assert_eq!((status.ack, status.result), (m5.counter, 0));
        }
        assert_eq!(rig.m5().status(), before);

        // Off: braking is not paused yet
        let answer = m5.command(&rig, M5Command::Off, 0.0).await;
        assert_eq!(answer.ack, Some(M5Command::Off));
        assert_eq!(StatusFrame::decode(&answer.status.unwrap()).unwrap().state, ACTIVE);
        rig.wait(EnginePhase::Paused(5)).await;
        while rig.host.motion.state().phase == ossm::MotionPhase::Stopping {
            assert_eq!(m5.hello(&rig, 0x1122_3344).await.state, ACTIVE);
            Timer::after_millis(10).await;
        }
        let status = m5.hello(&rig, 0x1122_3344).await;
        assert_eq!((status.state, status.flags & FLAG_MOVING, status.pattern), (PAUSED, 0, 5));

        // Another pattern while paused: shown, and what On starts
        let status = m5.status(&rig, M5Command::PatternEngine, 3.0).await;
        assert_eq!((status.state, status.pattern), (PAUSED, 3));
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(3)).await;
    });
}

/// The pattern another client played is the one a remote starts next.
#[test]
fn on_plays_what_another_client_chose() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        m5.command(&rig, M5Command::PatternEngine, 7.0).await;
        rig.web.send(PatternUpdate::Speed(0.2)).await.unwrap();
        rig.web.send(PatternEvent::Play(9)).await.unwrap();
        rig.wait(EnginePhase::Playing(9)).await;
        settle().await;
        assert_eq!(rig.due(&m5).map(|status| status.pattern), Some(9));
        rig.web.send(PatternEvent::Pause).await.unwrap();
        rig.wait(EnginePhase::Paused(9)).await;
        Timer::after_millis(3000).await;
        assert_eq!(m5.hello(&rig, 1).await.pattern, 9);
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(9)).await;
    });
}

#[test]
fn old_commands_are_not_applied_but_off_is() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        let old = m5.session;
        // The remote lost the machine and says hello again
        let status = m5.hello(&rig, 2).await;
        assert_ne!(m5.session, old);
        assert_eq!((status.nonce, status.seq, status.ack), (2, 1, 0));

        let status = |answer: ossm_m5_remote::handler::Answer| StatusFrame::decode(&answer.status.unwrap()).unwrap();
        let on = M5Command::On as i32;
        let off = M5Command::Off as i32;
        // An On from before: refused, however high its counter
        let answer = status(m5.raw(&rig, old, 900, on, 0.0).await);
        assert_eq!((answer.result, answer.session, answer.ack), (CommandResult::StaleSession as u8, m5.session, 0));
        settle().await;
        assert_eq!(rig.m5().status().engine, EnginePhase::Idle);
        assert_eq!(rig.machine().operator(), None);
        // Said once: the next status is about the session's own commands
        assert_eq!(m5.hello(&rig, 2).await.result, 0);

        // Off with an old session, an old counter, or no session at all stops
        let stranger = Sender::new(9);
        for case in 0..3 {
            m5.command(&rig, M5Command::Speed, 100.0).await;
            m5.command(&rig, M5Command::On, 0.0).await;
            rig.wait(EnginePhase::Playing(0)).await;
            let answer = match case {
                0 => m5.raw(&rig, old, 901, off, 0.0).await,
                1 => m5.raw(&rig, m5.session, 1, off, 0.0).await,
                _ => stranger.raw(&rig, 77, 5, off, 0.0).await,
            };
            assert_eq!(answer.ack, Some(M5Command::Off));
            let answer = status(answer);
            if case < 2 {
                // Carried out, and not one of this session's: its last stays
                assert_eq!((answer.ack, answer.result), (m5.counter, 0), "{case}");
            } else {
                assert_eq!((answer.nonce, answer.session, answer.seq, answer.result), (0, 0, 0, 1));
            }
            rig.wait(EnginePhase::Paused(0)).await;
            rig.still().await;
            // Stopping makes nobody the operator
            assert_eq!(rig.machine().operator(), Some(m5.client()));
        }

        // Without a session (the machine restarted): nothing else is applied
        let before = rig.m5().status();
        for command in [on, M5Command::Speed as i32] {
            let answer = status(stranger.raw(&rig, 77, 6, command, 300.0).await);
            assert_eq!((answer.nonce, answer.session, answer.result, answer.boot), (0, 0, 1, BOOT));
        }
        settle().await;
        assert_eq!(rig.m5().status(), before);
    });
}

/// The start waits for the mode; what comes after it does not wait.
#[test]
fn off_overtakes_a_start_that_waits() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        // From Idle, where a Bluetooth remote can leave the machine
        rig.web.switch(ModeKey::Idle).await.unwrap();
        m5.command(&rig, M5Command::On, 0.0).await;
        let off = m5.status(&rig, M5Command::Off, 0.0).await;
        assert_eq!((off.ack, off.result, off.state), (2, 0, READY));
        settle().await;
        assert_eq!(rig.m5().status().engine, EnginePhase::Idle);
        let (_, answer) = rig.started.borrow()[0];
        let answer_status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
        // The Off stays the last command that was handled
        assert_eq!((answer.ack, answer_status.ack, answer_status.result), (None, 2, 0));
        assert_eq!(rig.machine().operator(), None);

        // Off while it waits, one round later
        m5.command(&rig, M5Command::On, 0.0).await;
        Timer::after_millis(5).await;
        assert_eq!(rig.started.borrow().len(), 1);
        m5.command(&rig, M5Command::Off, 0.0).await;
        settle().await;
        assert_eq!(rig.m5().status().engine, EnginePhase::Idle);

        // Two Ons and an Off that got in between: only the last On counts
        m5.command(&rig, M5Command::On, 0.0).await;
        m5.command(&rig, M5Command::Off, 0.0).await;
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        assert_eq!(rig.started.borrow().iter().filter(|(_, answer)| answer.ack.is_some()).count(), 1);
        assert_eq!(rig.machine().operator(), Some(m5.client()));
    });
}

#[test]
fn off_right_after_homing() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Homing).await;
        // The simulated homing is done before the Off is read, and the first
        // move may just have been handed over: the remote repeats its Off
        // until the machine says it stands still
        let mut repeats = 0;
        while m5.status(&rig, M5Command::Off, 0.0).await.state == ACTIVE || repeats == 0 {
            repeats += 1;
            assert!(repeats < 5, "still moving: {:?}", rig.host.motion.state());
            settle().await;
        }
        assert!(matches!(rig.m5().status().engine, EnginePhase::Idle | EnginePhase::Paused(0)));
        Timer::after_millis(1000).await;
        assert!([READY, PAUSED].contains(&m5.hello(&rig, 1).await.state));
    });
}

/// Statuses come on their own: at once, but not too often, and every second.
#[test]
fn statuses_on_change_and_every_second() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        // Older remotes would misread them
        let packet = M5Packet { command: M5Command::Heartbeat, target: OSSM_ID, ..Default::default() };
        handle_packet(&rig.host, &m5.address, &packet, now_ms()).await;
        assert!(rig.host.due_statuses(now_ms()).is_empty());
        assert!(!rig.host.link.has_session(&m5.address));

        let seq = m5.hello(&rig, 1).await.seq;
        assert!(rig.host.link.has_session(&m5.address));
        settle().await;
        assert_eq!(rig.due(&m5), None, "nothing changed");
        rig.web.send(PatternUpdate::Speed(0.5)).await.unwrap();
        settle().await;
        let status = rig.due(&m5).unwrap();
        assert_eq!((status.seq, status.speed), (seq + 1, 3000));
        // The next change waits for its turn
        rig.web.send(PatternUpdate::Speed(0.6)).await.unwrap();
        Timer::after_millis(50).await;
        assert_eq!(rig.due(&m5), None);
        Timer::after_millis(50).await;
        assert_eq!(rig.due(&m5).unwrap().speed, 3600);
        // Unchanged: once a second, looked at 10 times a second
        let mut sent = 0;
        for _ in 0..50 {
            Timer::after_millis(100).await;
            sent += u32::from(rig.due(&m5).is_some());
        }
        assert!((5..=6).contains(&sent), "{sent} in 5 s");
        // Playing, which changes all the time: at most 10 in a second
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        let mut sent = 0;
        for _ in 0..200 {
            Timer::after_millis(10).await;
            rig.web.send(PatternUpdate::Speed(0.3 + f64::from(sent) / 100.0)).await.unwrap();
            sent += u32::from(rig.due(&m5).is_some());
        }
        assert!((18..=20).contains(&sent), "{sent} in 2 s");
    });
}

async fn lost_check(rig: &Rig) -> bool {
    // As the radio's check task does each second
    let lost = rig.host.link.operator_lost(now_ms());
    if lost {
        rig.host.link.cancel_starts();
        rig.m5().lost().await;
    }
    rig.host.link.expire(now_ms());
    lost
}

#[test]
fn a_lost_remote_pauses_and_loses_its_session() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        lost_check(&rig).await;
        m5.command(&rig, M5Command::Speed, 200.0).await;
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        assert!(!lost_check(&rig).await);
        let session = m5.session;

        Timer::after_millis(MAX_NO_REMOTE_HEARTBEAT_MS + 100).await;
        assert!(lost_check(&rig).await);
        rig.wait(EnginePhase::Paused(0)).await;
        assert!(!rig.host.link.has_session(&m5.address));
        assert_eq!(rig.machine().operator(), None);

        // Its next start is from before: refused, the machine stays paused
        let answer = m5.raw(&rig, session, m5.counter + 1, M5Command::On as i32, 0.0).await;
        let status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
        assert_eq!((status.nonce, status.session, status.result), (0, 0, 1));
        settle().await;
        rig.still().await;
        assert_eq!(rig.m5().status().engine, EnginePhase::Paused(0));
        // Back: a new session, even with the old nonce, and still paused
        let status = m5.hello(&rig, 1).await;
        assert_ne!(status.session, session);
        assert_eq!((status.state, status.ack), (PAUSED, 0));
    });
}

#[test]
fn two_remotes() {
    with_machine(|rig| async move {
        let (mut one, mut two) = (Sender::new(1), Sender::new(2));
        one.hello(&rig, 11).await;
        two.hello(&rig, 11).await;
        assert_ne!(one.session, two.session);
        // Each has its own counter and sequence
        one.command(&rig, M5Command::Speed, 100.0).await;
        one.command(&rig, M5Command::Depth, 100.0).await;
        // It stands still: a setting is enough to take over for these older ones
        let status = two.status(&rig, M5Command::Speed, 200.0).await;
        assert_eq!((status.ack, status.seq, status.speed), (1, 2, 2000));
        assert_eq!((status.operator, status.flags & FLAG_YOU), (1, FLAG_YOU));
        // The other one sees that an M5 operates, but not itself
        settle().await;
        let status = rig.due(&one).unwrap();
        assert_eq!((status.operator, status.flags & FLAG_YOU, status.ack), (1, 0, 2));
        // One can not use the other's session
        let answer = one.raw(&rig, two.session, 50, M5Command::On as i32, 0.0).await;
        assert_eq!(StatusFrame::decode(&answer.status.unwrap()).unwrap().result, CommandResult::StaleSession as u8);

        // Only the silent one goes, with its claim
        two.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        lost_check(&rig).await;
        Timer::after_millis(MAX_NO_REMOTE_HEARTBEAT_MS - 1000).await;
        one.hello(&rig, 11).await;
        // The other one is still there, but it did not start this
        assert_eq!(one.status(&rig, M5Command::Speed, 10.0).await.result, CommandResult::NotInControl as u8);
        Timer::after_millis(1500).await;
        assert!(lost_check(&rig).await);
        rig.wait(EnginePhase::Paused(0)).await;
        assert!(rig.host.link.has_session(&one.address) && !rig.host.link.has_session(&two.address));
        assert_eq!(rig.machine().operator(), None);
        // Either can stop what the other one started
        rig.still().await;
        one.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        two.hello(&rig, 12).await;
        two.command(&rig, M5Command::Off, 0.0).await;
        rig.wait(EnginePhase::Paused(0)).await;
        rig.still().await;
        // One that only watches can go
        one.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        for _ in 0..12 {
            Timer::after_millis(1000).await;
            one.hello(&rig, 11).await;
            assert!(!lost_check(&rig).await);
        }
        assert!(!rig.host.link.has_session(&two.address));
        assert_eq!(rig.m5().status().engine, EnginePhase::Playing(0));
    });
}

const TAKE_OVER: i32 = 50;

/// Remotes that can ask to take over.
#[test]
fn taking_over() {
    with_machine(|rig| async move {
        let (mut one, mut two) = (Sender::new(1), Sender::new(2));
        (one.features, two.features) = (0xc7, 0xc7);
        let first = one.hello(&rig, 11).await;
        assert_ne!(first.features & 0x80, 0);
        two.hello(&rig, 12).await;
        let take = async |remote: &mut Sender| {
            rig.started.borrow_mut().clear();
            remote.counter += 1;
            let answer = remote.raw(&rig, remote.session, remote.counter, TAKE_OVER, 0.0).await;
            assert_eq!(answer.status, None, "answered when it is done");
            while rig.started.borrow().is_empty() {
                Timer::after_millis(10).await;
            }
            let (to, answer) = rig.started.borrow_mut().pop().unwrap();
            assert_eq!((to, answer.ack), (remote.address, None));
            let status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
            assert_eq!(status.ack, remote.counter);
            status
        };
        one.command(&rig, M5Command::Speed, 200.0).await;
        one.command(&rig, M5Command::Depth, 150.0).await;
        one.command(&rig, M5Command::Stroke, 140.0).await;
        one.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        settle().await;

        // Not without asking, whatever the machine does
        let refused = CommandResult::NotInControl as u8;
        assert_eq!(two.status(&rig, M5Command::Speed, 10.0).await.result, refused);
        one.command(&rig, M5Command::Off, 0.0).await;
        rig.wait(EnginePhase::Paused(0)).await;
        rig.still().await;
        assert_eq!(two.status(&rig, M5Command::Speed, 10.0).await.result, refused);
        assert_eq!(two.status(&rig, M5Command::On, 0.0).await.result, refused);
        one.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        settle().await;

        // It pauses, stands still, and starts nothing. What the other one
        // sends meanwhile comes too late.
        let late = async {
            Timer::after_millis(20).await;
            one.status(&rig, M5Command::On, 0.0).await.result
        };
        let (status, late) = embassy_futures::join::join(take(&mut two), late).await;
        assert_eq!((status.result, status.state, status.flags & (FLAG_MOVING | FLAG_YOU)), (0, PAUSED, FLAG_YOU));
        assert_eq!(late, refused);
        assert_eq!(rig.machine().operator(), Some(two.client()));
        assert_eq!(one.status(&rig, M5Command::Speed, 600.0).await.result, refused);
        assert_eq!(one.status(&rig, M5Command::On, 0.0).await.result, refused);
        settle().await;
        assert_eq!(rig.m5().status().engine, EnginePhase::Paused(0));
        two.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;

        // From an app: its control is over
        let ost = Client::Web { id: 1, app: App::Ost };
        rig.machine().hand_over().unwrap().to(ost);
        assert_eq!(rig.machine().in_control(), Some(ost));
        let status = take(&mut one).await;
        assert_eq!((status.result, status.state, status.operator), (0, PAUSED, 1));
        assert_eq!(rig.machine().in_control(), None);
        // Its own already
        assert_eq!(take(&mut one).await.result, 0);

        // While it homes: that ends, and the machine is not paused but off
        rig.web.send(PatternEvent::Stop).await.unwrap();
        rig.wait(EnginePhase::Idle).await;
        common::HOMING_MS.store(5_000, std::sync::atomic::Ordering::Relaxed);
        one.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Homing).await;
        settle().await;
        let status = take(&mut two).await;
        assert_eq!((status.result, status.state, status.flags & FLAG_YOU), (0, READY, FLAG_YOU));
        common::HOMING_MS.store(0, std::sync::atomic::Ordering::Relaxed);
    });
}

/// A stop while someone takes over: it stops, and nobody took over.
#[test]
fn off_during_taking_over() {
    with_machine(|rig| async move {
        let (mut one, mut two) = (Sender::new(1), Sender::new(2));
        (one.features, two.features) = (0xc7, 0xc7);
        one.hello(&rig, 11).await;
        two.hello(&rig, 12).await;
        one.command(&rig, M5Command::Speed, 600.0).await;
        one.command(&rig, M5Command::Depth, 180.0).await;
        one.command(&rig, M5Command::Stroke, 180.0).await;
        one.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        settle().await;
        two.counter += 1;
        two.raw(&rig, two.session, two.counter, TAKE_OVER, 0.0).await;
        // Before it stands still
        one.command(&rig, M5Command::Off, 0.0).await;
        settle().await;
        rig.still().await;
        assert_eq!(rig.machine().operator(), Some(one.client()));
        assert_eq!(rig.m5().status().engine, EnginePhase::Paused(0));
        // And it is not stuck in between
        one.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
    });
}

#[test]
fn more_remotes_than_there_is_room_for() {
    with_machine(|rig| async move {
        let mut remotes: Vec<_> = (0..MAX_SESSIONS as u8).map(Sender::new).collect();
        for remote in &mut remotes {
            assert_ne!(remote.hello(&rig, 5).await.session, 0);
        }
        // One more: no session, so nothing it does starts anything
        let mut extra = Sender::new(200);
        let status = extra.hello(&rig, 5).await;
        assert_eq!((status.nonce, status.session, status.result), (0, 0, 1));
        extra.command(&rig, M5Command::On, 0.0).await;
        settle().await;
        assert_eq!(rig.m5().status().engine, EnginePhase::Idle);
        // But it can stop
        remotes[0].command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        extra.command(&rig, M5Command::Off, 0.0).await;
        rig.wait(EnginePhase::Paused(0)).await;
        // Room again once one is silent; the others keep theirs
        Timer::after_millis(MAX_NO_REMOTE_HEARTBEAT_MS - 1000).await;
        for remote in &mut remotes[1..] {
            let session = remote.session;
            assert_eq!(remote.hello(&rig, 5).await.session, session);
        }
        Timer::after_millis(1500).await;
        // The operator keeps its place until the machine is paused for it
        assert_eq!(extra.hello(&rig, 5).await.session, 0);
        lost_check(&rig).await;
        assert_ne!(extra.hello(&rig, 5).await.session, 0);
        assert!(!rig.host.link.has_session(&remotes[0].address));
    });
}

/// An older remote's `On` waits for the mode beside the receiver too.
#[test]
fn a_queued_packet_start_ends_with_off() {
    with_machine(|rig| async move {
        let host = &rig.host;
        let old = Sender::new(3);
        let off = M5Packet { command: M5Command::Off, target: OSSM_ID, ..Default::default() };
        host.link.queue_packet_start(&old.address, now_ms());
        assert_eq!(handle_packet(host, &old.address, &off, now_ms()).await, Some(M5Command::Off));
        settle().await;
        assert_eq!(rig.m5().status().engine, EnginePhase::Idle);
        assert_eq!(rig.started.borrow()[0].1.ack, None);
        assert_eq!(rig.machine().operator(), None);

        host.link.queue_packet_start(&old.address, now_ms());
        rig.wait(EnginePhase::Playing(0)).await;
        assert_eq!(rig.started.borrow()[1].1.ack, Some(M5Command::On));
        assert_eq!(rig.machine().operator(), Some(old.client()));
        assert!(pattern_list().len() < 256);
    });
}
