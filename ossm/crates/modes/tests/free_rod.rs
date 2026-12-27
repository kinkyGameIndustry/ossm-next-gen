//! A drive that trails its commands like a real one: moving freely is no
//! resistance in any pattern, at any speed, and a wall still is.
use embassy_time::{Duration, Instant, MockDriver, Timer};
use ossm::{
    Board, MotionChannels, MotionLimits, MotionPhase,
    tracking::{self, Phase, Settings},
    tuning::{Gain, Gains},
};
use pattern_engine::{AnyPattern, EnginePhase, PatternEngine, PatternEvent, PatternUpdate, pattern_list};
use std::{
    cell::{Cell, RefCell},
    collections::VecDeque,
    pin::pin,
    task::{Context, Waker},
};

const OWN: Gains = Gains { speed_p: 5000, speed_i: 10, position_p: 5000 };

#[derive(Default)]
struct Drive {
    actual: Cell<f64>,
    heading: Cell<f64>,
    sent: RefCell<VecDeque<(u64, f64)>>,
    at_us: Cell<u64>,
    position_p: Cell<u16>,
    wall: Cell<Option<f64>>,
    /// A load: the rod gets no faster (mm/s), nor speeds up faster (mm/s²)
    load: Cell<Option<(f64, f64)>>,
    speed: Cell<f64>,
    /// Answers to commands hold the position, like the 57AIM's.
    answers: bool,
    answer: Cell<Option<f64>>,
}

impl Drive {
    /// Moves on to now, in steps of 0.5 ms.
    fn run(&self) {
        let now = Instant::now().as_micros();
        let lag = 56.25 / f64::from(self.position_p.get());
        while self.at_us.get() < now {
            let t = self.at_us.get() + 500;
            self.at_us.set(t);
            let mut sent = self.sent.borrow_mut();
            while sent.front().is_some_and(|c| c.0 + 8_000 <= t) {
                self.heading.set(sent.pop_front().unwrap().1);
            }
            let behind = self.heading.get() - self.actual.get();
            let mut to = self.actual.get() + behind * (1.0 - (-0.0005 / lag).exp());
            if let Some((top, acceleration)) = self.load.get() {
                let wanted = (to - self.actual.get()) / 0.0005;
                // Braking is easy: the load only holds back
                let faster = self.speed.get().abs() + acceleration * 0.0005;
                let same = wanted * self.speed.get() >= 0.0;
                let limit = if same { faster } else { acceleration * 0.0005 }.min(top);
                to = self.actual.get() + wanted.clamp(-limit, limit) * 0.0005;
            }
            self.speed.set((to - self.actual.get()) / 0.0005);
            self.actual.set(to.min(self.wall.get().unwrap_or(f64::INFINITY)));
        }
    }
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
        self.sent.borrow_mut().clear();
        self.heading.set(0.0);
        self.actual.set(0.0);
        Ok(())
    }
    async fn tick(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn set_position(&mut self, mm: f64) -> Result<(), ()> {
        self.run();
        self.sent.borrow_mut().push_back((Instant::now().as_micros(), mm));
        self.answer.set(self.answers.then_some(self.actual.get()));
        Ok(())
    }
    fn position_reply(&mut self) -> Option<f64> {
        self.answer.take()
    }
    async fn set_torque(&mut self, _: f64) -> Result<(), ()> {
        Ok(())
    }
    async fn position_mm(&mut self) -> Result<f64, ()> {
        self.run();
        Ok(self.actual.get())
    }
    async fn feedback(&mut self, current: bool) -> Result<Option<(f64, Option<f32>)>, ()> {
        self.run();
        Ok(Some((self.actual.get(), current.then_some(0.3))))
    }
    async fn recovery_limits(&mut self, _: Option<(f64, f64)>) -> Result<(), ()> {
        Ok(())
    }
    async fn drive_gains(&mut self) -> Result<Option<Gains>, ()> {
        Ok(Some(OWN))
    }
    async fn set_drive_gain(&mut self, gain: Gain, value: u16) -> Result<(), ()> {
        if gain == Gain::PositionP {
            self.position_p.set(value);
        }
        Ok(())
    }
}

#[test]
fn only_a_wall_is_resistance() {
    // With the position read every update, then from the drive's answers
    run(false);
    run(true);
}

fn run(answers: bool) {
    let (rx, observer, tx) = Box::leak(Box::new(MotionChannels::new())).split();
    let drive = Drive { position_p: Cell::new(OWN.position_p), at_us: Cell::new(Instant::now().as_micros()), answers, ..Drive::default() };
    let mut controller = rx.into_controller(
        &drive,
        MotionLimits { min_position_mm: 0.0, max_position_mm: 221.0, ..MotionLimits::default() },
        0.01,
    );
    if answers {
        controller.allow_rate_changes();
    }
    ossm::background::enable();
    let mut cx = Context::from_waker(Waker::noop());
    let (runner, _, patterns) = Box::leak(Box::new(PatternEngine::new())).split();
    let mut engine = pin!(runner.run(&tx, AnyPattern::all_builtin(), embassy_time::Delay));
    let mut test = pin!(async {
        tracking::set_enabled(true);
        patterns.update(PatternUpdate::Depth(0.9)).unwrap();
        patterns.update(PatternUpdate::Stroke(0.8)).unwrap();
        let start = |i: usize| {
            let patterns = &patterns;
            async move {
                patterns.send(PatternEvent::Play(i));
                while patterns.phase() != EnginePhase::Playing(i) {
                    Timer::after_millis(10).await;
                }
            }
        };
        let mut answered = 0;
        for (i, pattern) in pattern_list().iter().enumerate() {
            for (force, speed) in [(31, 0.1), (31, 0.28), (31, 1.0), (100, 0.5), (100, 1.0)] {
                assert!(tracking::configure(Settings { output_permille: force * 10, error_mm: 3, ..Settings::DEFAULT }));
                patterns.update(PatternUpdate::Speed(speed)).unwrap();
                start(i).await;
                let mut samples = observer.subscribe_samples().unwrap();
                let mut trailing = 0.0_f64;
                for _ in 0..600 {
                    Timer::after_millis(10).await;
                    let status = ossm::tuning::status();
                    answered += u32::from(status.reply == ossm::tuning::Reply::Measured);
                    assert_eq!(status.rate_hz, 100, "no time for more with Torque");
                    let feedback = std::iter::from_fn(|| samples.try_next_message_pure()).last().unwrap().feedback;
                    let what = (pattern.name, force, speed, feedback);
                    assert_eq!(tracking::status().phase, Phase::Push, "{what:?}");
                    if let Some(f) = feedback {
                        assert!(!f.recovering && f.resistance <= 0.1, "{what:?}");
                        trailing = trailing.max(f.error_mm.abs());
                    }
                }
                // The rod does trail a lot
                assert!(pattern.name == "None" || speed < 1.0 || trailing > 4.0, "{} {trailing}", pattern.name);
                patterns.send(PatternEvent::Stop);
                while patterns.phase() != EnginePhase::Idle {
                    Timer::after_millis(10).await;
                }
            }
        }
        Timer::after_millis(200).await;
        assert_eq!(drive.position_p.get(), OWN.position_p, "own gains while off");
        assert!(!answers || answered > 5000, "{answered}");

        let simple = pattern_list().iter().position(|p| p.name == "Simple Stroke").unwrap();
        // Started at speed 0, the rod moves once the speed is raised
        for wait in [50, 1000, 5000] {
            patterns.update(PatternUpdate::Speed(0.0)).unwrap();
            start(simple).await;
            Timer::after_millis(wait).await;
            // Not after some strokes: the drive's own gains are far stiffer
            assert_eq!(drive.position_p.get(), OWN.position_p / 4, "tuned before the first stroke");
            patterns.update(PatternUpdate::Speed(0.3)).unwrap();
            let from = drive.actual.get();
            Timer::after_millis(1000).await;
            assert!((drive.actual.get() - from).abs() > 20.0, "after {wait} ms: {from} to {}", drive.actual.get());
            patterns.send(PatternEvent::Stop);
            while patterns.phase() != EnginePhase::Idle || observer.state().phase != MotionPhase::Disabled {
                Timer::after_millis(10).await;
            }
        }

        // Against a load the stroke gets slower instead of stuttering
        for load in [(62.0, 50_000.0), (30.0, 50_000.0), (120.0, 50_000.0), (300.0, 700.0), (300.0, 400.0), (62.0, 400.0)] {
            assert!(tracking::configure(Settings { output_permille: 190, error_mm: 3, ..Settings::DEFAULT }));
            patterns.update(PatternUpdate::Speed(0.3)).unwrap();
            start(simple).await;
            Timer::after_millis(1500).await;
            drive.load.set(Some(load));
            let mut samples = observer.subscribe_samples().unwrap();
            let (mut last, mut way) = (drive.actual.get(), 0.0_f64);
            let (mut turns, mut events, mut stutters, mut top) = (0, 0, 0, 0.0_f64);
            // Speeds within a stroke: the highest, and the lowest after it
            let (mut high, mut low) = (0.0_f64, f64::INFINITY);
            for _ in 0..3000 {
                Timer::after_millis(10).await;
                drive.run();
                let now = drive.actual.get();
                let v = (now - last) / 0.01;
                last = now;
                if v * way < 0.0 {
                    turns += 1;
                    (high, low) = (0.0, f64::INFINITY);
                }
                if v.abs() > 1.0 {
                    way = v;
                }
                let v = v.abs();
                top = top.max(v);
                if v > high {
                    (high, low) = (v, f64::INFINITY);
                }
                if v < high - 10.0 {
                    low = low.min(v);
                }
                // Slower and then faster again
                if v > low + 10.0 {
                    stutters += 1;
                    (high, low) = (v, f64::INFINITY);
                }
                events += std::iter::from_fn(|| samples.try_next_message_pure())
                    .filter(|s| s.feedback.is_some_and(|f| f.recovering))
                    .count();
            }
            println!("answers {answers}, load {load:?}: {turns} turns, top {top:.0} mm/s, {stutters} stutters, {events} recovering");
            assert!(events == 0 && stutters == 0 && turns >= 4, "{load:?}");
            // Other settings, Pause and Resume under load: the command never
            // jumps, except back to the rod for Pause
            let mut position = None;
            let mut paused = 0;
            for i in 0..2400 {
                match i {
                    100 => patterns.update(PatternUpdate::Speed(0.15)).unwrap(),
                    400 => patterns.update(PatternUpdate::Speed(0.4)).unwrap(),
                    733 => patterns.update(PatternUpdate::Depth(0.6)).unwrap(),
                    1100 => patterns.update(PatternUpdate::Depth(0.9)).unwrap(),
                    1433 => patterns.send(PatternEvent::Pause),
                    1600 => patterns.send(PatternEvent::Resume),
                    2100 => patterns.update(PatternUpdate::Speed(0.3)).unwrap(),
                    _ => {}
                }
                Timer::after_millis(10).await;
                while let Some(s) = samples.try_next_message_pure() {
                    let step = (s.position_mm - position.unwrap_or(s.position_mm)).abs();
                    assert!(step < 3.5 || s.phase == MotionPhase::Paused, "{load:?} at {i}: {step} mm");
                    position = Some(s.position_mm);
                    paused += u32::from(s.phase == MotionPhase::Paused);
                }
            }
            assert!(paused > 50, "{load:?}: {paused}");
            // Free again: back to the planned speed
            drive.load.set(None);
            let mut top = 0.0_f64;
            let mut last = drive.actual.get();
            for _ in 0..1000 {
                Timer::after_millis(10).await;
                top = top.max((drive.actual.get() - last).abs() / 0.01);
                last = drive.actual.get();
            }
            assert!(top > 165.0, "{top}");
            drive.load.set(Some(load));
            Timer::after_millis(700).await;
            patterns.send(PatternEvent::Stop);
            while patterns.phase() != EnginePhase::Idle || observer.state().phase != MotionPhase::Disabled {
                Timer::after_millis(10).await;
            }
            drive.load.set(None);
        }

        for speed in [0.1, 0.28, 1.0] {
            assert!(tracking::configure(Settings { output_permille: 310, error_mm: 3, detect_ms: 350, ..Settings::DEFAULT }));
            patterns.update(PatternUpdate::Speed(speed)).unwrap();
            start(simple).await;
            Timer::after_millis(500).await;
            drive.wall.set(Some(120.0));
            while drive.actual.get() < 119.99 {
                Timer::after_millis(10).await;
            }
            let hit = Instant::now();
            while tracking::status().phase != Phase::Give {
                Timer::after_millis(10).await;
                assert!(hit.elapsed() < Duration::from_millis(1000), "{speed}");
            }
            println!("answers {answers}, speed {speed}: gives way {} ms after the wall", hit.elapsed().as_millis());
            drive.wall.set(None);
            patterns.send(PatternEvent::Stop);
            while patterns.phase() != EnginePhase::Idle || observer.state().phase != MotionPhase::Disabled {
                Timer::after_millis(10).await;
            }
        }
        assert_eq!(ossm::fault::raised(), None);
    });
    for _ in 0..200_000 {
        assert!(matches!(pin!(controller.update()).as_mut().poll(&mut cx), std::task::Poll::Ready(Ok(()))));
        ossm::background::run_pending();
        assert!(engine.as_mut().poll(&mut cx).is_pending());
        if test.as_mut().poll(&mut cx).is_ready() {
            return;
        }
        MockDriver::get().advance(Duration::from_micros(controller.update_interval_us()));
    }
    panic!("stalled at {:?} {:?}", observer.state(), tracking::status());
}
