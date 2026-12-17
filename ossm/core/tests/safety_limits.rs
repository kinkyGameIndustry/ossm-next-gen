//! The motion controller holds every move to the safety limits, whatever the
//! command asks for: the last line of defence behind the pattern engine.
use embassy_time::{Duration, MockDriver, Timer};
use ossm_core::{
    Board, MotionChannels, MotionCommand, MotionLimits, MotionPhase, StateResponse,
    safety::{self, SafetyLimits},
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
fn moves_stay_within_the_safety_limits() {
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
        assert_eq!(tx.enable().await, StateResponse::Completed);
        assert_eq!(tx.home().await, StateResponse::Completed);
        // Homing ends with a move to the shallow end
        while tx.state().phase != MotionPhase::Ready {
            Timer::after_millis(10).await;
        }
        // Exact in f32 and f64
        let slow = SafetyLimits { speed: 0.25, depth: 0.5, stroke: 1.0, acceleration: 0.125 };
        // At full speed, acceleration is what limits
        let gentle = SafetyLimits { speed: 1.0, depth: 1.0, stroke: 1.0, acceleration: 0.0625 };
        for (limits, targets) in [(slow, [1.0, 0.0, 1.0, 0.2]), (gentle, [1.0, 0.0, 1.0, 0.0])] {
            assert!(safety::set(limits));
            let max_depth = f64::from(limits.depth) * 200.0;
            let max_speed = f64::from(limits.speed) * 600.0;
            let max_acceleration = f64::from(limits.acceleration) * 30_000.0;
            for target in targets {
                while tx.state().phase != MotionPhase::Ready {
                    Timer::after_millis(10).await;
                }
                let start = drive.positions.borrow().len();
                tx.begin_motion(full(target));
                tx.await_motion().await.unwrap();
                let positions = drive.positions.borrow()[start..].to_vec();
                let deepest = positions.iter().copied().fold(f64::MIN, f64::max);
                let velocities: Vec<f64> = positions.windows(2).map(|w| (w[1] - w[0]) / TICK_S).collect();
                let speed = velocities.iter().map(|v| v.abs()).fold(0.0, f64::max);
                let acceleration =
                    velocities.windows(2).map(|w| ((w[1] - w[0]) / TICK_S).abs()).fold(0.0, f64::max);
                assert!(deepest <= max_depth + 1e-6, "{limits:?} to {target}: {deepest} mm deep");
                assert!(speed <= max_speed * 1.02, "{limits:?} to {target}: {speed} mm/s");
                assert!(acceleration <= max_acceleration * 1.05, "{limits:?} to {target}: {acceleration} mm/s²");
                if target == 1.0 {
                    // It got to the depth limit
                    let last = *positions.last().unwrap();
                    assert!((last - max_depth).abs() < 1e-6, "{limits:?}: ended at {last}");
                }
                if limits == slow && target == 1.0 {
                    assert!(speed > max_speed * 0.95, "only {speed} mm/s");
                }
                if limits == gentle {
                    assert!(acceleration > max_acceleration * 0.9, "only {acceleration} mm/s²");
                }
            }
        }
        assert!(safety::set(SafetyLimits::NONE));
    });
    for _ in 0..100_000 {
        assert!(matches!(pin!(controller.update()).as_mut().poll(&mut cx), Poll::Ready(Ok(()))));
        if test.as_mut().poll(&mut cx).is_ready() {
            return;
        }
        MockDriver::get().advance(Duration::from_millis(10));
    }
    panic!("stalled at {:?}", observer.state());
}
