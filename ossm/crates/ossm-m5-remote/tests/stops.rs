//! Stops that come at an awkward moment, and what follows them.

mod common;

use std::sync::atomic::Ordering;

use common::{HOMING_FAILS, HOMING_MS, HOMING_STOPS, Rig, Sender, now_ms, with_machine};
use embassy_time::Timer;
use modes::Rejected;
use modes::machine::{CommandResult, FaultCode};
use ossm::MotionPhase;
use ossm_m5_remote::frames::{FLAG_HOMED, FLAG_MOVING};
use ossm_m5_remote::protocol::M5Command;
use pattern_engine::{EnginePhase, PatternEvent, PatternUpdate};

const READY: u8 = 1;
const HOMING: u8 = 2;
const ACTIVE: u8 = 3;
const PAUSED: u8 = 4;
const FAULT: u8 = 5;

async fn play(rig: &Rig, m5: &mut Sender, speed: f64) {
    m5.command(rig, M5Command::On, 0.0).await;
    rig.wait(EnginePhase::Playing(0)).await;
    rig.web.send(PatternUpdate::Depth(1.0)).await.unwrap();
    rig.web.send(PatternUpdate::Stroke(1.0)).await.unwrap();
    rig.web.send(PatternUpdate::Speed(speed)).await.unwrap();
}

/// Once the machine says it is paused, nothing moves until the next start:
/// also when Off comes just as the next stroke is handed over.
#[test]
fn paused_stays_still_wherever_off_comes() {
    for run in 0..4 {
        with_machine(|rig| async move {
            let mut m5 = Sender::new(1);
            m5.hello(&rig, 1).await;
            play(&rig, &mut m5, 0.5).await;
            Timer::after_millis(3000).await;
            for i in 0..50 {
                Timer::after_millis(300 + (run * 50 + i) * 5).await;
                m5.command(&rig, M5Command::Off, 0.0).await;
                let mut stood = None;
                for _ in 0..100 {
                    let status = m5.hello(&rig, 1).await;
                    let position = rig.host.motion.state().position;
                    if let Some(at) = stood {
                        assert_eq!((status.state, position), (PAUSED, at), "run {run}, stop {i}");
                    } else if status.state == PAUSED {
                        stood = Some(position);
                    }
                    Timer::after_millis(5).await;
                }
                assert!(stood.is_some(), "one Off is enough");
                // And it goes on after that
                m5.command(&rig, M5Command::On, 0.0).await;
                Timer::after_millis(100).await;
                let before = rig.host.motion.state().position;
                Timer::after_millis(100).await;
                assert_ne!(rig.host.motion.state().position, before, "run {run}, start {i}");
            }
        });
    }
}

#[test]
fn choosing_a_pattern_never_starts_the_machine() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        for gap in [0, 5, 10, 15, 20, 50, 100, 150, 200, 300] {
            // An app stops, which brakes and switches the motor off
            play(&rig, &mut m5, 0.5).await;
            Timer::after_millis(700 + gap).await;
            rig.web.send(PatternEvent::Stop).await.unwrap();
            Timer::after_millis(gap).await;
            m5.command(&rig, M5Command::PatternEngine, 3.0).await;
            Timer::after_millis(2000).await;
            assert_eq!(rig.m5().status().engine, EnginePhase::Idle, "{gap} ms after a stop");
            m5.command(&rig, M5Command::PatternEngine, 0.0).await;

            play(&rig, &mut m5, 0.5).await;
            Timer::after_millis(700 + gap).await;
            m5.command(&rig, M5Command::Off, 0.0).await;
            Timer::after_millis(gap).await;
            m5.command(&rig, M5Command::PatternEngine, 3.0).await;
            Timer::after_millis(2000).await;
            let paused = matches!(rig.m5().status().engine, EnginePhase::Paused(_));
            assert!(paused, "{gap} ms after Off: {:?}", rig.m5().status());
            assert_eq!(m5.hello(&rig, 1).await.state, PAUSED);
            // On starts the chosen one; back to the first for the next round
            m5.command(&rig, M5Command::On, 0.0).await;
            rig.wait(EnginePhase::Playing(3)).await;
            m5.command(&rig, M5Command::PatternEngine, 0.0).await;
            rig.wait(EnginePhase::Playing(0)).await;
        }
    });
}

/// Homing takes long, and the remote repeats Off until it is confirmed.
#[test]
fn repeated_off_during_homing_blocks_nothing() {
    with_machine(|rig| async move {
        HOMING_MS.store(20_000, Ordering::Relaxed);
        // Also with a board that has to finish it
        HOMING_STOPS.store(false, Ordering::Relaxed);
        let mut m5 = Sender::new(1);
        let session = m5.hello(&rig, 1).await.session;
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Homing).await;
        Timer::after_millis(500).await;
        for i in 0..90 {
            let sent = now_ms();
            m5.command(&rig, M5Command::Off, 0.0).await;
            if i % 20 == 0 {
                assert_eq!(m5.hello(&rig, 1).await.session, session);
            }
            assert_eq!(rig.host.link.check_heartbeat(now_ms()).filter(|on| !on), None);
            rig.host.link.expire(now_ms());
            assert_eq!(now_ms(), sent, "Off {i} had to wait");
            Timer::after_millis(200).await;
        }
        // Another client's start cannot get in between and win
        let play = rig.web.send(PatternEvent::Play(2));
        let off = async {
            Timer::after_millis(20).await;
            m5.command(&rig, M5Command::Off, 0.0).await;
        };
        let (played, ()) = embassy_futures::join::join(play, off).await;
        assert!(matches!(played, Ok(()) | Err(Rejected::Superseded)));
        Timer::after_millis(5000).await;
        let status = m5.hello(&rig, 1).await;
        assert_eq!((status.session, status.state), (session, READY));
        assert_eq!(rig.m5().status().engine, EnginePhase::Idle);
        assert_eq!(rig.host.motion.state().phase, MotionPhase::Disabled);
    });
}

/// After homing the rod creeps to where patterns start. A stop then switches
/// the motor off too.
#[test]
fn stop_right_after_homing_switches_the_motor_off() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        rig.web.send(PatternEvent::Stop).await.unwrap();
        Timer::after_millis(1000).await;
        assert_eq!(rig.host.motion.state().phase, MotionPhase::Disabled);
        assert_eq!(m5.hello(&rig, 1).await.state, READY);
    });
}

#[test]
fn on_tries_a_failed_homing_again() {
    with_machine(|rig| async move {
        HOMING_FAILS.store(true, Ordering::Relaxed);
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        m5.command(&rig, M5Command::On, 0.0).await;
        Timer::after_millis(500).await;
        let status = m5.hello(&rig, 1).await;
        assert_eq!((status.state, status.fault), (FAULT, FaultCode::HomingFailed as u8));

        HOMING_FAILS.store(false, Ordering::Relaxed);
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        let status = m5.hello(&rig, 1).await;
        assert_eq!((status.state, status.fault), (ACTIVE, 0));
        assert_eq!((status.ack, status.result), (m5.counter, CommandResult::Ok as u8));
    });
}

/// Off ends the homing itself, and the next On homes again.
#[test]
fn off_during_homing_stops_at_once() {
    with_machine(|rig| async move {
        HOMING_MS.store(20_000, Ordering::Relaxed);
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        for _ in 0..2 {
            m5.command(&rig, M5Command::On, 0.0).await;
            rig.wait(EnginePhase::Homing).await;
            Timer::after_millis(3000).await;
            assert_eq!(m5.hello(&rig, 1).await.state, HOMING);
            m5.command(&rig, M5Command::Off, 0.0).await;
            Timer::after_millis(200).await;
            let status = m5.hello(&rig, 1).await;
            assert_eq!((status.state, status.fault, status.flags & (FLAG_MOVING | FLAG_HOMED)), (READY, 0, 0));
            assert_eq!(rig.host.motion.state().phase, MotionPhase::Disabled);
            assert_eq!(rig.m5().status().engine, EnginePhase::Idle);
        }
        HOMING_MS.store(1_000, Ordering::Relaxed);
        m5.command(&rig, M5Command::On, 0.0).await;
        rig.wait(EnginePhase::Playing(0)).await;
        assert_ne!(m5.hello(&rig, 1).await.flags & FLAG_HOMED, 0);
    });
}
