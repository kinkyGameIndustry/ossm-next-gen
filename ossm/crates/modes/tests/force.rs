//! Changing Force during a stroke, with plans made in the background as on the
//! ESP32-S3, and resistance that used to switch the motor off.
use embassy_time::{Duration, MockDriver, Timer};
use ossm::{
    Board, MotionChannels, MotionLimits, MotionPhase,
    tracking::{self, Phase, Settings},
};
use pattern_engine::{AnyPattern, EnginePhase, PatternEngine, PatternEvent, PatternUpdate, pattern_list};
use std::{
    cell::Cell,
    pin::pin,
    task::{Context, Waker},
};

#[derive(Default)]
struct Drive {
    enabled: Cell<bool>,
    actual: Cell<f64>,
    command: Cell<f64>,
    jammed: Cell<bool>,
    /// Blocks extending beyond this position (mm).
    wall: Cell<Option<f64>>,
    /// Blocks retracting below this position (mm).
    floor: Cell<Option<f64>>,
    torque: Cell<f64>,
    torque_writes: Cell<usize>,
    recovery: Cell<Option<(f64, f64)>>,
    reads: Cell<usize>,
}

impl Board for &Drive {
    type Error = ();
    async fn enable(&mut self) -> Result<(), ()> {
        self.enabled.set(true);
        Ok(())
    }
    async fn disable(&mut self) -> Result<(), ()> {
        self.enabled.set(false);
        Ok(())
    }
    async fn home(&mut self) -> Result<(), ()> {
        self.recovery.set(None);
        self.actual.set(0.0);
        Ok(())
    }
    async fn tick(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn set_position(&mut self, mm: f64) -> Result<(), ()> {
        self.command.set(mm);
        if !self.jammed.get() {
            let mm = mm.min(self.wall.get().unwrap_or(f64::INFINITY));
            self.actual.set(mm.max(self.floor.get().unwrap_or(f64::NEG_INFINITY)));
        }
        Ok(())
    }
    async fn set_torque(&mut self, value: f64) -> Result<(), ()> {
        self.torque.set(value);
        self.torque_writes.set(self.torque_writes.get() + 1);
        Ok(())
    }
    async fn position_mm(&mut self) -> Result<f64, ()> {
        Ok(self.actual.get())
    }
    async fn feedback(&mut self, current: bool) -> Result<Option<(f64, Option<f32>)>, ()> {
        self.reads.set(self.reads.get() + 1);
        Ok(Some((self.actual.get(), current.then_some(0.3))))
    }
    async fn recovery_limits(&mut self, limits: Option<(f64, f64)>) -> Result<(), ()> {
        self.recovery.set(limits);
        Ok(())
    }
}

fn phase() -> Phase {
    tracking::status().phase
}

#[test]
fn force_changes_gently_and_resistance_does_not_end_the_pattern() {
    let (rx, observer, tx) = Box::leak(Box::new(MotionChannels::new())).split();
    let drive = Drive::default();
    let mut controller = rx.into_controller(
        &drive,
        MotionLimits { min_position_mm: 0.0, max_position_mm: 221.0, ..MotionLimits::default() },
        0.01,
    );
    ossm::background::enable();
    let mut cx = Context::from_waker(Waker::noop());
    let (runner, _, patterns) = Box::leak(Box::new(PatternEngine::new())).split();
    let mut engine = pin!(runner.run(&tx, AnyPattern::all_builtin(), embassy_time::Delay));
    let mut test = pin!(async {
        let simple = pattern_list().iter().position(|p| p.name == "Simple Stroke").unwrap();
        let playing = EnginePhase::Playing(simple);
        let force = |pct: u16| assert!(tracking::configure(Settings { output_permille: pct.min(100) * 10, ..tracking::settings() }));
        tracking::set_enabled(true);
        assert!(tracking::configure(Settings { attempts: tracking::KEEP_TRYING, hold_ms: 200, output_permille: 260, ..Settings::DEFAULT }));
        patterns.update(PatternUpdate::Speed(1.0)).unwrap();
        patterns.update(PatternUpdate::Depth(1.0)).unwrap();
        patterns.update(PatternUpdate::Stroke(1.0)).unwrap();
        patterns.send(PatternEvent::Play(simple));
        while observer.state().phase != MotionPhase::Moving || drive.command.get() < 20.0 {
            Timer::after_millis(10).await;
        }

        // Dragging Force up and down, as fast as the viewer sends it
        let mut samples = observer.subscribe_samples().unwrap();
        let mut last: Option<(f64, f64)> = None;
        let mut last_force = drive.torque.get();
        let (mut low, mut high) = (f64::MAX, 0.0_f64);
        for i in 0..3000_u32 {
            if i % 5 == 0 {
                force([26, 60, 100, 45, 8, 30, 5, 80][(i / 170) as usize % 8] + (i / 5 % 4) as u16);
            }
            Timer::after_millis(10).await;
            let sample = samples.try_next_message_pure().unwrap();
            assert_eq!(patterns.phase(), playing);
            assert_eq!(tracking::status().phase, Phase::Push, "{i}");
            assert!((-0.01..=221.01).contains(&sample.position_mm), "{i}: {sample:?}");
            low = low.min(sample.position_mm);
            high = high.max(sample.position_mm);
            if sample.phase == MotionPhase::Moving {
                if let Some((position, velocity)) = last {
                    // The commands keep the planned pace, without a jump
                    let moved = (sample.position_mm - position) / 0.01;
                    let (min, max) = (velocity.min(sample.velocity_mm_s), velocity.max(sample.velocity_mm_s));
                    assert!(moved >= min - 8.0 && moved <= max + 8.0, "{i}: {moved} mm/s, {velocity} {sample:?}");
                    assert!((sample.velocity_mm_s - velocity).abs() <= 125.0, "{i}: {velocity} {sample:?}");
                    let change = drive.torque.get() - last_force;
                    assert!(change >= -0.351 * last_force && change <= 0.251 * last_force, "{i}: Force changed by {change}");
                }
                last = Some((sample.position_mm, sample.velocity_mm_s));
            } else {
                last = None;
            }
            last_force = drive.torque.get();
        }
        assert!(low < 0.01 && high > 220.99, "{low} {high}");
        drop(samples);

        // Held while giving way, then let go: still playing
        force(26);
        let wait = |wanted: Phase| async move {
            for _ in 0..1000 {
                if phase() == wanted {
                    return;
                }
                Timer::after_millis(10).await;
            }
            panic!("expected {wanted:?}, saw {:?}", tracking::status());
        };
        while drive.actual.get() > 50.0 {
            Timer::after_millis(10).await;
        }
        drive.wall.set(Some(110.0));
        wait(Phase::Give).await;
        drive.jammed.set(true);
        wait(Phase::Hold).await;
        wait(Phase::Retry).await;
        drive.jammed.set(false);
        drive.wall.set(None);
        wait(Phase::Push).await;
        Timer::after_millis(3000).await;
        assert_eq!(patterns.phase(), playing);

        // Something just before the turn, at every distance
        for offset in 0..30 {
            drive.wall.set(None);
            while drive.actual.get() > 100.0 {
                Timer::after_millis(10).await;
            }
            drive.wall.set(Some(221.0 - 0.3 * f64::from(offset)));
            Timer::after_millis(3000).await;
            assert_eq!(patterns.phase(), playing, "{offset}");
            assert!(drive.enabled.get());
        }
        drive.wall.set(None);
        assert_eq!(ossm::fault::raised(), None);

        // Pushed while paused: stays on, and goes on from there
        wait(Phase::Push).await;
        Timer::after_millis(3000).await;
        patterns.send(PatternEvent::Pause);
        while observer.state().phase != MotionPhase::Paused {
            Timer::after_millis(10).await;
        }
        let pushed = if drive.actual.get() > 100.0 { -10.0 } else { 10.0 };
        drive.actual.set(drive.actual.get() + pushed);
        let at = drive.actual.get();
        Timer::after_millis(300).await;
        assert!(drive.enabled.get());
        assert!((drive.command.get() - at).abs() < 0.1);
        patterns.send(PatternEvent::Resume);
        Timer::after_millis(3000).await;
        assert_eq!(patterns.phase(), playing);
        assert!(drive.enabled.get());
    });
    for _ in 0..40_000 {
        assert!(matches!(pin!(controller.update()).as_mut().poll(&mut cx), std::task::Poll::Ready(Ok(()))));
        ossm::background::run_pending();
        assert!(engine.as_mut().poll(&mut cx).is_pending());
        if test.as_mut().poll(&mut cx).is_ready() {
            return;
        }
        MockDriver::get().advance(Duration::from_millis(10));
    }
    panic!("stalled at {:?} {:?}", observer.state(), tracking::status());
}
