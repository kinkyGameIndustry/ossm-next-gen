//! A Stop switches the motor off but keeps the zero point when the drive
//! kept counting: the next start needs no homing. A drive that restarted (or
//! reports a position off the rail) homes again.
use embassy_time::{Duration, MockDriver, Timer};
use ossm_core::{Board, MotionChannels, MotionLimits, MotionPhase, StateResponse, homing};
use std::{
    cell::Cell,
    pin::pin,
    task::{Context, Poll, Waker},
};

#[derive(Default)]
struct Drive {
    homed: Cell<u32>,
    position: Cell<f64>,
    /// What the drive tells after a disable
    kept: Cell<Option<f64>>,
    /// What a single position read tells (between checks)
    hand: Cell<Option<f64>>,
    /// The shallowest position commanded
    lowest: Cell<f64>,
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
        self.homed.set(self.homed.get() + 1);
        self.position.set(0.0);
        Ok(())
    }
    async fn tick(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn set_position(&mut self, mm: f64) -> Result<(), ()> {
        self.position.set(mm);
        self.lowest.set(self.lowest.get().min(mm));
        Ok(())
    }
    async fn set_torque(&mut self, _value: f64) -> Result<(), ()> {
        Ok(())
    }
    async fn position_mm(&mut self) -> Result<f64, ()> {
        Ok(self.position.get())
    }
    async fn kept_position_mm(&mut self) -> Result<Option<f64>, ()> {
        Ok(self.kept.get())
    }
    async fn feedback(&mut self, _current: bool) -> Result<Option<(f64, Option<f32>)>, ()> {
        Ok(self.hand.get().map(|mm| (mm, None)))
    }
}

#[test]
fn a_stop_keeps_the_zero_point_while_the_drive_counts() {
    let machine = MotionLimits {
        min_position_mm: 10.0,
        max_position_mm: 200.0,
        max_velocity_mm_s: 600.0,
        max_acceleration_mm_s2: 30_000.0,
        max_jerk_mm_s3: 2_800_000.0,
    };
    let (rx, observer, tx) = Box::leak(Box::new(MotionChannels::new())).split();
    let drive = Drive::default();
    let mut controller = rx.into_controller(&drive, machine, 0.01);
    let mut cx = Context::from_waker(Waker::noop());
    let mut test = pin!(async {
        let start = async |tx: &ossm_core::MotionSender| {
            assert_eq!(tx.enable().await, StateResponse::Completed);
            assert_eq!(tx.home().await, StateResponse::Completed);
            while tx.state().phase != MotionPhase::Ready {
                Timer::after_millis(10).await;
            }
        };
        // Boot: always homes, whatever the drive says
        drive.kept.set(Some(50.0));
        start(&tx).await;
        assert_eq!(drive.homed.get(), 1);
        assert_eq!(homing::info().kept, 0);

        // Stop, rod moved by hand to 120 mm: starts there, no homing
        assert_eq!(tx.disable().await, StateResponse::Completed);
        assert_eq!(homing::info().status, homing::HomingStatus::Homed);
        drive.kept.set(Some(120.0));
        drive.position.set(120.0);
        start(&tx).await;
        assert_eq!(drive.homed.get(), 1);
        assert_eq!(homing::info().kept, 1);
        assert!((drive.position.get() - 120.0).abs() < 1e-6, "moved to {}", drive.position.get());

        // Switched off, moved by hand: the live position follows
        assert_eq!(tx.disable().await, StateResponse::Completed);
        drive.kept.set(Some(67.0));
        Timer::after_millis(600).await;
        let fraction = f64::from(tx.state().position);
        assert!((fraction - (67.0 - 10.0) / 190.0).abs() < 1e-4, "at {fraction}");
        // Between the checks, every update reads the position
        drive.hand.set(Some(70.0));
        Timer::after_millis(30).await;
        let fraction = f64::from(tx.state().position);
        assert!((fraction - (70.0 - 10.0) / 190.0).abs() < 1e-4, "at {fraction}");
        drive.hand.set(None);
        // The drive restarted while off: shown as not homed within a check
        drive.kept.set(None);
        Timer::after_millis(600).await;
        assert_eq!(homing::info().status, homing::HomingStatus::NotHomed);
        drive.kept.set(Some(67.0));
        drive.position.set(67.0);
        start(&tx).await;
        assert_eq!(drive.homed.get(), 2);
        assert_eq!(homing::info().kept, 1);

        // Shallower than the rail allows: moves to the shallow end, slowly
        assert_eq!(tx.disable().await, StateResponse::Completed);
        // (resting against the end stop, a little past the zero point)
        drive.kept.set(Some(-4.0));
        drive.position.set(-4.0);
        drive.lowest.set(f64::MAX);
        start(&tx).await;
        // No jump to 0 first
        assert!(drive.lowest.get() >= -4.0 - 1e-9 && drive.lowest.get() < -3.9, "{}", drive.lowest.get());
        assert_eq!(drive.homed.get(), 2);
        assert_eq!(homing::info().kept, 2);
        assert!((drive.position.get() - 10.0).abs() < 1e-6);

        // The drive restarted: homes again
        assert_eq!(tx.disable().await, StateResponse::Completed);
        drive.kept.set(None);
        start(&tx).await;
        assert_eq!(drive.homed.get(), 3);

        // Off the rail: homes again
        assert_eq!(tx.disable().await, StateResponse::Completed);
        drive.kept.set(Some(260.0));
        start(&tx).await;
        assert_eq!(drive.homed.get(), 4);
        assert_eq!(homing::info().kept, 2);
    });
    for _ in 0..200_000 {
        assert!(matches!(pin!(controller.update()).as_mut().poll(&mut cx), Poll::Ready(Ok(()))));
        if test.as_mut().poll(&mut cx).is_ready() {
            return;
        }
        MockDriver::get().advance(Duration::from_millis(10));
    }
    panic!("stalled at {:?}", observer.state());
}
