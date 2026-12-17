//! Safety limits: every pattern and manual control stay within the speed,
//! depth, stroke and acceleration limits, whatever the settings ask for.
//! Drives the real motion loop and pattern engine.
use embassy_time::{Duration, MockDriver, Timer};
use ossm::{
    Board, MotionChannels, MotionLimits,
    safety::{self, SafetyLimits},
};
use pattern_engine::{AnyPattern, EnginePhase, PatternEngine, PatternEvent, PatternUpdate, pattern_list};
use std::{
    cell::{Cell, RefCell},
    pin::pin,
    task::{Context, Waker},
};

/// Records every position the motion loop sends.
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
const MACHINE: MotionLimits = MotionLimits {
    min_position_mm: 0.0,
    max_position_mm: 200.0,
    max_velocity_mm_s: 600.0,
    max_acceleration_mm_s2: 30_000.0,
    max_jerk_mm_s3: 2_800_000.0,
};

/// The deepest position, the stroke (deepest - shallowest), and the highest
/// velocity and acceleration seen in `positions`.
fn extremes(positions: &[f64]) -> (f64, f64, f64, f64) {
    let deepest = positions.iter().copied().fold(f64::MIN, f64::max);
    let shallowest = positions.iter().copied().fold(f64::MAX, f64::min);
    let velocities: Vec<f64> = positions.windows(2).map(|w| (w[1] - w[0]) / TICK_S).collect();
    let speed = velocities.iter().map(|v| v.abs()).fold(0.0, f64::max);
    let acceleration = velocities.windows(2).map(|w| ((w[1] - w[0]) / TICK_S).abs()).fold(0.0, f64::max);
    (deepest, deepest - shallowest, speed, acceleration)
}

#[test]
fn patterns_and_manual_control_stay_within_the_safety_limits() {
    let (rx, observer, tx) = Box::leak(Box::new(MotionChannels::new())).split();
    let drive = Drive::default();
    let mut controller = rx.into_controller(&drive, MACHINE, TICK_S);
    let mut cx = Context::from_waker(Waker::noop());
    let (runner, _, patterns) = Box::leak(Box::new(PatternEngine::new())).split();
    let mut engine = pin!(runner.run(&tx, AnyPattern::all_builtin(), embassy_time::Delay));
    let done = Cell::new(false);
    let mut test = pin!(async {
        let wait_for = |phase| {
            let patterns = &patterns;
            async move {
                for _ in 0..1000 {
                    if patterns.phase() == phase {
                        return;
                    }
                    Timer::after_millis(10).await;
                }
                panic!("expected {phase:?}, saw {:?}", patterns.phase());
            }
        };
        // Exact in f32 and f64
        let limits = SafetyLimits { speed: 0.25, depth: 0.5, stroke: 0.375, acceleration: 0.125 };
        assert!(safety::set(limits));
        let max_speed = 0.25 * MACHINE.max_velocity_mm_s;
        let max_acceleration = 0.125 * MACHINE.max_acceleration_mm_s2;
        let max_depth = 0.5 * MACHINE.max_position_mm;
        let max_stroke = 0.375 * MACHINE.max_position_mm;

        // Asking for everything gives the limits
        for update in [PatternUpdate::Speed(1.0), PatternUpdate::Depth(1.0), PatternUpdate::Stroke(1.0)] {
            patterns.update(update).unwrap();
        }
        let state = patterns.state();
        assert_eq!((state.speed, state.depth, state.stroke), (0.25, 0.5, 0.375));

        for (idx, pattern) in pattern_list().iter().enumerate() {
            if pattern.name == "None" {
                continue;
            }
            for update in [PatternUpdate::Speed(1.0), PatternUpdate::Depth(1.0), PatternUpdate::Stroke(1.0)] {
                patterns.update(update).unwrap();
            }
            patterns.send(PatternEvent::Play(idx));
            wait_for(EnginePhase::Playing(idx)).await;
            // From the shallow end at home, the first stroke may span more
            // than the stroke limit: measure after it
            Timer::after_millis(1500).await;
            let start = drive.positions.borrow().len();
            Timer::after_millis(4000).await;
            let (deepest, stroke, speed, acceleration) = extremes(&drive.positions.borrow()[start..]);
            let name = pattern.name;
            assert!(deepest <= max_depth + 1e-6, "{name}: {deepest} mm deep");
            assert!(stroke <= max_stroke + 0.5, "{name}: {stroke} mm stroke");
            assert!(speed <= max_speed * 1.02, "{name}: {speed} mm/s");
            assert!(acceleration <= max_acceleration * 1.05, "{name}: {acceleration} mm/s²");
            patterns.send(PatternEvent::Stop);
            wait_for(EnginePhase::Idle).await;
        }

        // Manual control: the deepest point is the depth limit
        patterns.send(PatternEvent::Manual);
        wait_for(EnginePhase::Manual).await;
        // A stop set the speed back to 0
        patterns.update(PatternUpdate::Speed(1.0)).unwrap();
        let start = drive.positions.borrow().len();
        patterns.move_to(1.0);
        Timer::after_millis(3000).await;
        let (deepest, _, speed, _) = extremes(&drive.positions.borrow()[start..]);
        assert!((deepest - max_depth).abs() < 0.5, "manual: {deepest} mm deep");
        assert!(speed <= max_speed * 1.02, "manual: {speed} mm/s");

        // A lower limit applies to what was set before
        assert!(safety::set(SafetyLimits { depth: 0.25, ..limits }));
        patterns.move_to(1.0);
        Timer::after_millis(3000).await;
        let last = *drive.positions.borrow().last().unwrap();
        assert!((last - 0.25 * MACHINE.max_position_mm).abs() < 0.5, "manual after lowering: {last} mm");
        patterns.send(PatternEvent::Stop);
        wait_for(EnginePhase::Idle).await;
        assert!(safety::set(SafetyLimits::NONE));
        done.set(true);
    });
    for _ in 0..2_000_000 {
        assert!(matches!(
            pin!(controller.update()).as_mut().poll(&mut cx),
            std::task::Poll::Ready(Ok(()))
        ));
        assert!(engine.as_mut().poll(&mut cx).is_pending());
        if test.as_mut().poll(&mut cx).is_ready() {
            assert!(done.get());
            return;
        }
        MockDriver::get().advance(Duration::from_millis(10));
    }
    panic!("safety test stalled at {:?}", observer.state());
}
