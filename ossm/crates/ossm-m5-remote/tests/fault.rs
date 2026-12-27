//! With a fault raised. A fault lasts as long as the process: one test here.

mod common;

use common::{Sender, with_machine};
use modes::machine::{CommandResult, FaultCode, MachineState};
use embassy_time::Timer;
use ossm::fault::Fault;
use ossm_m5_remote::frames::StatusFrame;
use ossm_m5_remote::protocol::M5Command;
use pattern_engine::EnginePhase;

#[test]
fn a_fault_is_reported_and_blocks_a_start_but_not_a_stop() {
    with_machine(|rig| async move {
        let mut m5 = Sender::new(1);
        m5.hello(&rig, 1).await;
        // Pressed just before the fault came: it still waits for the mode
        m5.command(&rig, M5Command::On, 0.0).await;
        ossm::fault::raise(Fault::Tracking);
        Timer::after_millis(200).await;
        let (_, answer) = rig.started.borrow()[0];
        let status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
        assert_eq!((status.state, status.fault), (MachineState::Fault as u8, FaultCode::Tracking as u8));
        assert_eq!((status.ack, status.result, answer.ack), (1, CommandResult::Fault as u8, None));

        let status = m5.status(&rig, M5Command::On, 0.0).await;
        assert_eq!((status.ack, status.result), (2, CommandResult::Fault as u8));
        let off = m5.command(&rig, M5Command::Off, 0.0).await;
        assert_eq!(off.ack, Some(M5Command::Off));
        assert_eq!(StatusFrame::decode(&off.status.unwrap()).unwrap().result, 0);
        assert_eq!(rig.m5().status().engine, EnginePhase::Idle);
        assert_eq!(rig.machine().operator(), None);
    });
}
