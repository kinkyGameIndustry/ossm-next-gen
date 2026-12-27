//! STOP is quick from every speed and at every moment of a stroke.
use embassy_time::{Duration, MockDriver, Timer};
use ossm_core::{
    Board, MotionChannels, MotionCommand, MotionLimits, MotionPhase, StateResponse,
};
use std::{
    cell::RefCell,
    pin::pin,
    task::{Context, Poll, Waker},
};

#[derive(Default)]
struct Drive {
    positions: RefCell<Vec<f64>>,
}

impl Board for &Drive {
    type Error = ();
    async fn enable(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn disable(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn home(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn tick(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn set_position(&mut self, mm: f64) -> Result<(), ()> {
        self.positions.borrow_mut().push(mm);
        Ok(())
    }
    async fn set_torque(&mut self, _value: f64) -> Result<(), ()> {
        Ok(())
    }
    async fn position_mm(&mut self) -> Result<f64, ()> {
        Ok(self.positions.borrow().last().copied().unwrap_or(0.0))
    }
}

const TICK_S: f64 = 0.01;

fn full(position: f64) -> MotionCommand {
    MotionCommand {
        position,
        speed: 1.0,
        jerk: 1.0,
        torque: None,
        retarget: false,
        acceleration: None,
        arrival_velocity: 0.0,
        min_duration: None,
    }
}

#[test]
fn a_slow_stroke_stops_as_quickly_as_a_fast_one() {
    let machine = MotionLimits {
        min_position_mm: 0.0,
        max_position_mm: 200.0,
        max_velocity_mm_s: 600.0,
        max_acceleration_mm_s2: 30_000.0,
        max_jerk_mm_s3: 2_800_000.0,
    };
    let (rx, observer, tx) = Box::leak(Box::new(MotionChannels::new())).split();
    let drive = Drive::default();
    let mut controller = rx.into_controller(&drive, machine, TICK_S);
    let mut cx = Context::from_waker(Waker::noop());
    let mut test = pin!(async {
        let at = || drive.positions.borrow().last().copied().unwrap_or(0.0);
        let mut tested = 0;
        // 6, 14, 60, 300 and 600 mm/s
        for speed in [0.01, 0.0233, 0.1, 0.5, 1.0] {
            // From speeding up to slowing down, as a part of the stroke's time
            for part in [0.05, 0.2, 0.5, 0.8, 0.95] {
                tx.disable().await;
                assert_eq!(tx.enable().await, StateResponse::Completed);
                assert_eq!(tx.home().await, StateResponse::Completed);
                while tx.state().phase != MotionPhase::Ready {
                    Timer::after_millis(10).await;
                }
                tx.begin_motion(MotionCommand { speed, jerk: 0.5, ..full(0.5) });
                Timer::after_millis((100.0 / (speed * 600.0) * 1500.0 * part) as u64).await;
                if tx.state().phase != MotionPhase::Moving {
                    continue; // there already
                }
                tested += 1;
                let before = at();
                Timer::after_millis(10).await;
                let (start, velocity) = (at(), (at() - before) / TICK_S);
                let began = drive.positions.borrow().len();
                assert_eq!(tx.pause().await, StateResponse::Completed);
                while tx.state().phase != MotionPhase::Paused {
                    Timer::after_millis(10).await;
                }
                let ticks = drive.positions.borrow().len() - began;
                let (time, way) = (ticks as f64 * TICK_S, (at() - start).abs());
                println!("{speed} at {part}: {velocity:.1} mm/s, {time:.2} s, {way:.2} mm");
                assert!(time <= 0.35, "{speed} at {part}: {time} s from {velocity} mm/s");
                assert!(way <= speed * 600.0 * 0.12 + 0.2, "{speed} at {part}: {way} mm from {velocity} mm/s");
            }
        }
        assert!(tested >= 15, "{tested}");
    });
    for _ in 0..1_000_000 {
        assert!(matches!(pin!(controller.update()).as_mut().poll(&mut cx), Poll::Ready(Ok(()))));
        if test.as_mut().poll(&mut cx).is_ready() {
            return;
        }
        MockDriver::get().advance(Duration::from_millis(10));
    }
    panic!("stalled at {:?}", observer.state());
}
