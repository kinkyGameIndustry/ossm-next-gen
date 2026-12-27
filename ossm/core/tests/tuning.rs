//! Motor tuning: the update rate, softer turns and the drive's registers.
use embassy_time::{Duration, MockDriver, Timer};
use ossm_core::{
    Board, MotionChannels, MotionCommand, MotionLimits, MotionPhase, StateResponse, tracking,
    tuning::{self, Gain, Gains, Settings},
};
use std::{
    cell::{Cell, RefCell},
    pin::pin,
    task::{Context, Poll, Waker},
};

const OWN: Gains = Gains { speed_p: 3000, speed_i: 100, position_p: 3001 };

struct Drive {
    /// Time (µs) and position of every command
    positions: RefCell<Vec<(u64, f64)>>,
    writes: RefCell<Vec<String>>,
    /// How long a position command takes
    busy_us: Cell<u64>,
    /// And reading the position
    read_us: Cell<u64>,
    /// With position feedback: the rod follows about 2.4 commands late, up to
    /// `wall`, and answers with its position or repeats the command
    encoder: Cell<bool>,
    echoes: Cell<bool>,
    wall: Cell<f64>,
    reads: Cell<u32>,
    reply: Cell<Option<f64>>,
}

impl Drive {
    fn rod(&self) -> f64 {
        let p = self.positions.borrow();
        let at = |late: usize| p.iter().rev().nth(late).or(p.first()).map_or(0.0, |p| p.1);
        (0.6 * at(2) + 0.4 * at(3)).min(self.wall.get())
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
        Ok(())
    }
    async fn tick(&mut self) -> Result<(), ()> {
        Ok(())
    }
    async fn set_position(&mut self, mm: f64) -> Result<(), ()> {
        MockDriver::get().advance(Duration::from_micros(self.busy_us.get()));
        self.positions.borrow_mut().push((now(), mm));
        self.reply.set(Some(if self.echoes.get() { mm } else { self.rod() }));
        Ok(())
    }
    async fn feedback(&mut self, _current: bool) -> Result<Option<(f64, Option<f32>)>, ()> {
        MockDriver::get().advance(Duration::from_micros(self.read_us.get()));
        self.reads.set(self.reads.get() + 1);
        Ok(self.encoder.get().then(|| (self.rod(), None)))
    }
    fn position_reply(&mut self) -> Option<f64> {
        self.reply.take()
    }
    async fn set_torque(&mut self, _value: f64) -> Result<(), ()> {
        Ok(())
    }
    async fn position_mm(&mut self) -> Result<f64, ()> {
        Ok(0.0)
    }
    async fn drive_gains(&mut self) -> Result<Option<Gains>, ()> {
        Ok(Some(OWN))
    }
    async fn set_drive_gain(&mut self, gain: Gain, value: u16) -> Result<(), ()> {
        self.writes.borrow_mut().push(format!("{gain:?} {value}"));
        Ok(())
    }
    async fn set_drive_ramp(&mut self, ramp: u16) -> Result<(), ()> {
        self.writes.borrow_mut().push(format!("ramp {ramp}"));
        Ok(())
    }
    fn ramp_limit_mm_s2(&self, ramp: u16) -> Option<f64> {
        tuning::is_curve(ramp).then(|| f64::from(ramp) / 60.0 * 40.0)
    }
}

fn now() -> u64 {
    embassy_time::Instant::now().as_micros()
}

fn stroke(position: f64) -> MotionCommand {
    MotionCommand {
        position,
        speed: 0.5,
        jerk: 0.5,
        torque: None,
        retarget: false,
        acceleration: None,
        arrival_velocity: 0.0,
        min_duration: None,
    }
}

/// Time (s), top speed (mm/s), acceleration (mm/s²) and shortest interval (µs)
/// of the recorded commands.
fn measure(p: &[(u64, f64)]) -> (f64, f64, f64, u64) {
    let v: Vec<(f64, f64)> = p
        .windows(2)
        .map(|w| ((w[1].1 - w[0].1) / ((w[1].0 - w[0].0) as f64 / 1e6), (w[1].0 - w[0].0) as f64 / 1e6))
        .collect();
    let top = v.iter().map(|v| v.0.abs()).fold(0.0, f64::max);
    let a = v.windows(2).map(|w| ((w[1].0 - w[0].0) / w[1].1).abs()).fold(0.0, f64::max);
    let step = p.windows(2).map(|w| w[1].0 - w[0].0).min().unwrap();
    ((p.last().unwrap().0 - p[0].0) as f64 / 1e6, top, a, step)
}

// One test: the settings and the mock clock are shared by the whole process
#[test]
fn tuning_applies_where_it_is_safe() {
    let machine = MotionLimits {
        min_position_mm: 0.0,
        max_position_mm: 200.0,
        max_velocity_mm_s: 600.0,
        max_acceleration_mm_s2: 30_000.0,
        max_jerk_mm_s3: 2_800_000.0,
    };
    let (rx, observer, tx) = Box::leak(Box::new(MotionChannels::new())).split();
    let drive =
        Drive { positions: RefCell::default(), writes: RefCell::default(), busy_us: Cell::new(0), read_us: Cell::new(0),
            encoder: Cell::new(false), echoes: Cell::new(false), wall: Cell::new(f64::INFINITY), reads: Cell::new(0), reply: Cell::new(None) };
    let mut controller = rx.into_controller(&drive, machine, 0.01);
    controller.allow_rate_changes();
    let set = |s: Settings| assert!(tuning::configure(s));
    let writes = || std::mem::take(&mut *drive.writes.borrow_mut());
    let mut cx = Context::from_waker(Waker::noop());
    let mut test = pin!(async {
        macro_rules! run {
            ($to:expr) => {{
                // Settings reach the drive while standing still
                Timer::after_millis(100).await;
                drive.positions.borrow_mut().clear();
                tx.begin_motion(stroke($to));
                tx.await_motion().await.unwrap();
                let p = drive.positions.borrow().clone();
                assert!((p.last().unwrap().1 - $to * 200.0).abs() < 1e-6);
                measure(&p)
            }};
        }
        macro_rules! stop_time {
            () => {{
                Timer::after_millis(100).await;
                tx.begin_motion(stroke(1.0));
                Timer::after_millis(250).await;
                assert_eq!(tx.state().phase, MotionPhase::Moving);
                let start = now();
                tx.pause().await;
                while tx.state().phase != MotionPhase::Paused {
                    Timer::after_millis(1).await;
                }
                let time = now() - start;
                tx.resume().await;
                tx.await_motion().await.unwrap();
                run!(0.0);
                time
            }};
        }
        set(Settings::NEUTRAL);
        Timer::after_millis(50).await;
        assert_eq!(tuning::status().own, Some(OWN));
        assert_eq!(tx.enable().await, StateResponse::Completed);
        assert_eq!(tx.home().await, StateResponse::Completed);
        while tx.state().phase != MotionPhase::Ready {
            Timer::after_millis(10).await;
        }
        let normal = run!(1.0);
        run!(0.0);
        let normal_stop = stop_time!();
        assert_eq!(normal.3, 10_000);
        assert_eq!(writes(), Vec::<String>::new(), "the neutral settings leave the drive alone");

        // The same stroke in the same time, in smaller steps
        for rate in [200] {
            set(Settings { rate_hz: rate, ..Settings::NEUTRAL });
            let fast = run!(1.0);
            assert_eq!(fast.3, 1_000_000 / u64::from(rate));
            assert!((fast.0 - normal.0).abs() < 0.025, "{rate} Hz: {} s, not {}", fast.0, normal.0);
            assert!((fast.1 - normal.1).abs() < 5.0);
            assert_eq!(tuning::status().rate_hz, rate);
            run!(0.0);
        }

        // Changing the rate in the middle of a stroke does not change its speed
        set(Settings::NEUTRAL);
        Timer::after_millis(100).await;
        drive.positions.borrow_mut().clear();
        tx.begin_motion(stroke(1.0));
        Timer::after_millis(200).await;
        set(Settings { rate_hz: 200, ..Settings::NEUTRAL });
        tx.await_motion().await.unwrap();
        let mixed = measure(&drive.positions.borrow());
        assert_eq!(mixed.3, 5_000);
        assert!((mixed.1 - normal.1).abs() < 5.0, "{mixed:?}");
        assert!(mixed.2 < normal.2 * 1.3, "{mixed:?} {normal:?}");
        run!(0.0);

        // Torque without position feedback stays at the normal rate
        tracking::set_enabled(true);
        assert_eq!(run!(1.0).3, 10_000);
        tracking::set_enabled(false);
        run!(0.0);

        // Torque with position feedback: at the normal rate too, and hardly
        // reading it any more once the answers turn out to hold the position
        let torque = |position: f64| MotionCommand { torque: Some(1.0), ..stroke(position) };
        macro_rules! push {
            ($to:expr) => {{
                Timer::after_millis(50).await;
                let last = *drive.positions.borrow().last().unwrap();
                *drive.positions.borrow_mut() = vec![last; 4];
                drive.reads.set(0);
                tx.begin_motion(torque($to));
                tx.await_motion().await.unwrap();
                let p = drive.positions.borrow()[4..].to_vec();
                (measure(&p), p.len() as u32, drive.reads.get())
            }};
        }
        drive.encoder.set(true);
        tracking::set_enabled(true);
        set(Settings { rate_hz: 200, ..Settings::NEUTRAL });
        push!(1.0);
        push!(0.0);
        assert_eq!(tuning::status().reply, tuning::Reply::Measured);
        assert_eq!(tuning::status().rate_hz, 100);
        // The motor gets its commands evenly, also when an answer is checked
        drive.busy_us.set(2_500);
        drive.read_us.set(3_000);
        let (_, updates, reads) = push!(1.0);
        assert!(reads > 0 && reads < updates / 8, "{reads} reads in {updates} updates");
        let p = drive.positions.borrow()[4..].to_vec();
        for w in p.windows(2).skip(1) {
            assert!((w[1].0 - w[0].0).abs_diff(10_000) <= 1_000, "{w:?}");
        }
        drive.busy_us.set(0);
        drive.read_us.set(0);
        push!(0.0);
        // Resistance: with real reads, and the rest is not followed
        drive.wall.set(100.0);
        tx.begin_motion(torque(1.0));
        let mut handled = false;
        for _ in 0..400 {
            Timer::after_millis(5).await;
            if tracking::status().phase != tracking::Phase::Push {
                handled = true;
                break;
            }
        }
        assert!(handled, "{:?} {:?}", tracking::status(), tuning::status());
        let ahead = drive.positions.borrow().last().unwrap().1 - 100.0;
        assert!(ahead < 30.0, "{ahead} mm ahead of the rod");
        drive.wall.set(f64::INFINITY);
        tx.await_motion().await.unwrap();
        push!(0.0);
        // Restarted with answers that only repeat the command
        assert_eq!(tx.disable().await, StateResponse::Completed);
        drive.echoes.set(true);
        assert_eq!(tx.enable().await, StateResponse::Completed);
        if tx.state().phase != MotionPhase::Ready {
            assert_eq!(tx.home().await, StateResponse::Completed);
        }
        while tx.state().phase != MotionPhase::Ready {
            Timer::after_millis(10).await;
        }
        push!(1.0);
        push!(0.0);
        assert_eq!(tuning::status().reply, tuning::Reply::Other);
        let (alternate, updates, reads) = push!(1.0);
        assert_eq!(alternate.3, 10_000);
        assert!(reads.abs_diff(updates) < 8, "{reads} reads in {updates} updates");
        push!(0.0);
        drive.encoder.set(false);
        tracking::set_enabled(false);
        writes();
        set(Settings { rate_hz: 200, ..Settings::NEUTRAL });

        // Too fast for the bus: back to the normal rate, until another is chosen
        drive.busy_us.set(6_000);
        for target in [1.0, 0.0, 1.0, 0.0] {
            run!(target);
        }
        assert!(tuning::status().too_fast);
        assert_eq!(tuning::status().rate_hz, 100);
        drive.busy_us.set(0);
        set(Settings::NEUTRAL);
        run!(1.0);
        assert!(!tuning::status().too_fast);
        run!(0.0);

        // Softer turns: gentler and longer, but stopping stays as quick
        set(Settings { softness_pct: 100, ..Settings::NEUTRAL });
        let soft = run!(1.0);
        assert!(soft.2 < normal.2 * 0.5, "{soft:?} {normal:?}");
        assert!(soft.0 > normal.0, "{soft:?} {normal:?}");
        run!(0.0);
        let soft_stop = stop_time!();
        assert!(soft_stop <= normal_stop + 20_000, "{soft_stop} {normal_stop}");

        // The drive's registers: never during a stroke, one per update
        set(Settings::NEUTRAL);
        Timer::after_millis(50).await;
        writes();
        tx.begin_motion(stroke(1.0));
        Timer::after_millis(100).await;
        set(Settings { acceleration: 15_000, position_p_pct: 50, speed_i_pct: 200, ..Settings::NEUTRAL });
        Timer::after_millis(50).await;
        assert_eq!(tx.state().phase, MotionPhase::Moving);
        assert_eq!(writes(), Vec::<String>::new());
        tx.await_motion().await.unwrap();
        Timer::after_millis(100).await;
        assert_eq!(writes(), ["ramp 15000", "SpeedI 200", "PositionP 1501"]);
        // The planner keeps to the drive's lower acceleration
        let mut hard = stroke(0.0);
        hard.speed = 1.0;
        hard.jerk = 1.0;
        drive.positions.borrow_mut().clear();
        tx.begin_motion(hard);
        tx.await_motion().await.unwrap();
        let hard = measure(&drive.positions.borrow());
        assert!(hard.2 <= 10_000.0 * 1.05 && hard.2 > 8_000.0, "{hard:?}");

        set(Settings { feedforward_pct: Some(40), position_p_pct: 50, speed_i_pct: 200, ..Settings::NEUTRAL });
        Timer::after_millis(100).await;
        assert_eq!(writes(), ["ramp 60040"]);

        // Switched off, the drive gets its own gains back
        assert_eq!(tx.disable().await, StateResponse::Completed);
        Timer::after_millis(100).await;
        assert_eq!(writes(), ["SpeedI 100", "PositionP 3001"]);
        set(Settings::NEUTRAL);
    });
    let mut next = now();
    for _ in 0..200_000 {
        // Like the firmware: the next update one interval later
        if now() >= next {
            assert!(matches!(pin!(controller.update()).as_mut().poll(&mut cx), Poll::Ready(Ok(()))));
            next = (next + controller.update_interval_us()).max(now());
        }
        if test.as_mut().poll(&mut cx).is_ready() {
            return;
        }
        MockDriver::get().advance(Duration::from_micros(next.saturating_sub(now()).clamp(1, 1_000)));
    }
    panic!("stalled at {:?}", observer.state());
}
