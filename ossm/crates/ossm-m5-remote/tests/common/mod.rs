//! The real supervisor, pattern engine and motion controller on a virtual
//! clock, like the modes crate's tests, with the M5 remote's handler on top.
#![allow(dead_code)]

use std::cell::RefCell;
use std::pin::pin;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::task::{Context, Waker};

use embassy_time::{Duration, Instant, MockDriver, Ticker, Timer};
use modes::machine::{Client, Machine};
use modes::{Modes, OssmMode, RemoteHandle, RemoteId, Scope, SupervisorCell, patterns};
use ossm::{Board, MechanicalConfig, MotionChannels, MotionLimits, MotionPhase};
use ossm_m5_remote::frames::{Address, Command, RemoteFrame, StatusFrame, encode_command, encode_hello};
use ossm_m5_remote::handler::{Answer, Host, LinkState, handle_frame, next_start};
use ossm_m5_remote::protocol::{M5Command, RemoteConfig};
use pattern_engine::{EnginePhase, PatternEngine};
use sim_board::SimBoard;
use sim_motor::SimMotor;

pub const CONFIG: RemoteConfig = RemoteConfig {
    max_velocity_mm_s: 600.0,
    max_travel_mm: 180.0,
};
pub const DEVICE: [u8; 6] = [0x24, 0x58, 0x7c, 0x7c, 0x42, 0xab];
pub const BOOT: u32 = 0x9f3c_21a7;

/// How long the next homings take, and whether they fail. Set them in a scenario.
pub static HOMING_MS: AtomicU64 = AtomicU64::new(0);
pub static HOMING_FAILS: AtomicBool = AtomicBool::new(false);
/// Whether they end when they are told to, as those of real boards
pub static HOMING_STOPS: AtomicBool = AtomicBool::new(true);

/// The simulated board, with a homing that takes time or fails.
struct TestBoard(SimBoard);

#[derive(Debug)]
struct Blocked;

impl Board for TestBoard {
    type Error = Blocked;

    async fn enable(&mut self) -> Result<(), Blocked> {
        self.0.enable().await.map_err(|_| Blocked)
    }
    async fn disable(&mut self) -> Result<(), Blocked> {
        self.0.disable().await.map_err(|_| Blocked)
    }
    async fn home(&mut self) -> Result<(), Blocked> {
        let ms = HOMING_MS.load(Ordering::Relaxed);
        for _ in 0..ms / 50 {
            Timer::after_millis(50).await;
            if HOMING_STOPS.load(Ordering::Relaxed) && ossm::homing::stop_requested() {
                return Ok(());
            }
        }
        if HOMING_FAILS.load(Ordering::Relaxed) {
            return Err(Blocked);
        }
        self.0.home().await.map_err(|_| Blocked)
    }
    async fn measure_travel_mm(&mut self, max: f64, back: f64) -> Result<Option<f64>, Blocked> {
        self.0.measure_travel_mm(max, back).await.map_err(|_| Blocked)
    }
    async fn set_position(&mut self, mm: f64) -> Result<(), Blocked> {
        self.0.set_position(mm).await.map_err(|_| Blocked)
    }
    async fn set_torque(&mut self, fraction: f64) -> Result<(), Blocked> {
        self.0.set_torque(fraction).await.map_err(|_| Blocked)
    }
    async fn position_mm(&mut self) -> Result<f64, Blocked> {
        self.0.position_mm().await.map_err(|_| Blocked)
    }
    async fn tick(&mut self) -> Result<(), Blocked> {
        Ok(())
    }
}

pub fn now_ms() -> u64 {
    Instant::now().as_millis()
}

#[derive(Clone, Copy)]
pub struct Rig {
    pub host: Host<'static>,
    /// The same machine for another client, e.g. an app in control
    pub web: &'static RemoteHandle<OssmMode>,
    /// What `next_start` answered, newest last
    pub started: &'static RefCell<Vec<(Address, Answer)>>,
}

impl Rig {
    pub fn m5(&self) -> &'static RemoteHandle<OssmMode> {
        self.host.remote
    }

    pub fn machine(&self) -> &'static Machine {
        self.host.link.machine()
    }

    pub async fn wait(&self, phase: EnginePhase) {
        for _ in 0..2000 {
            if self.m5().status().engine == phase {
                return;
            }
            Timer::after_millis(10).await;
        }
        panic!("expected {phase:?}, saw {:?}", self.m5().status());
    }

    pub async fn still(&self) {
        while matches!(self.host.motion.state().phase, MotionPhase::Moving | MotionPhase::Stopping) {
            Timer::after_millis(10).await;
        }
    }

    /// The due status for `remote`, if any.
    pub fn due(&self, remote: &Sender) -> Option<StatusFrame> {
        let due = self.host.due_statuses(now_ms());
        due.iter().find(|(address, _)| *address == remote.address).map(|(_, bytes)| StatusFrame::decode(bytes).unwrap())
    }
}

/// A remote that keeps a session, as the frames on air.
pub struct Sender {
    pub address: Address,
    pub session: u32,
    pub counter: u32,
    /// Of its hellos
    pub features: u16,
}

impl Sender {
    pub fn new(last: u8) -> Self {
        Self { address: [0x02, 0, 0, 0, 0, last], session: 0, counter: 0, features: 7 }
    }

    async fn send(&self, rig: &Rig, bytes: &[u8]) -> Answer {
        let frame = RemoteFrame::decode(bytes).expect("a frame");
        handle_frame(&rig.host, &self.address, &frame, now_ms()).await
    }

    pub async fn hello(&mut self, rig: &Rig, nonce: u32) -> StatusFrame {
        let answer = self.send(rig, &encode_hello(self.features, nonce)).await;
        let status = StatusFrame::decode(&answer.status.unwrap()).unwrap();
        if status.session != self.session {
            (self.session, self.counter) = (status.session, 0);
        }
        status
    }

    /// The next command of the session.
    pub async fn command(&mut self, rig: &Rig, command: M5Command, value: f32) -> Answer {
        self.counter += 1;
        self.raw(rig, self.session, self.counter, command as i32, value).await
    }

    pub async fn status(&mut self, rig: &Rig, command: M5Command, value: f32) -> StatusFrame {
        StatusFrame::decode(&self.command(rig, command, value).await.status.expect("a status")).unwrap()
    }

    pub async fn raw(&self, rig: &Rig, session: u32, counter: u32, command: i32, value: f32) -> Answer {
        self.send(rig, &encode_command(&Command { session, counter, command, value, proof: None })).await
    }

    pub fn client(&self) -> Client {
        Client::M5(self.address)
    }
}

pub fn with_machine<F, Fut>(scenario: F)
where
    F: FnOnce(Rig) -> Fut,
    Fut: core::future::Future<Output = ()>,
{
    // One virtual clock for the whole process: one machine at a time
    static ONE_AT_A_TIME: std::sync::Mutex<()> = std::sync::Mutex::new(());
    let _guard = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
    // Session times count from 0 as "never"
    MockDriver::get().advance(Duration::from_millis(1000));
    let (receiver, observer, motion) = Box::leak(Box::new(MotionChannels::new())).split();
    let (runner, _, sender) = Box::leak(Box::new(PatternEngine::new())).split();
    HOMING_MS.store(0, Ordering::Relaxed);
    HOMING_FAILS.store(false, Ordering::Relaxed);
    HOMING_STOPS.store(true, Ordering::Relaxed);
    let board = TestBoard(SimBoard::new(
        SimMotor::new(),
        Box::leak(Box::new(MechanicalConfig::default())),
    ));
    let limits = MotionLimits {
        min_position_mm: 10.0,
        max_position_mm: 190.0,
        ..Default::default()
    };
    let mut controller = receiver.into_controller(board, limits, 0.01);
    let modes = Modes::new()
        .mode(OssmMode::Patterns, patterns)
        .start_in(OssmMode::Patterns);
    let (supervisor, remotes) = Box::leak(Box::new(SupervisorCell::new())).init(modes, sender);
    let scope = Scope::new()
        .sends::<modes::PatternInput>()
        .switches_modes();
    let machine: &'static Machine = Box::leak(Box::new(Machine::new()));
    machine.identify(DEVICE, BOOT);
    let rig = Rig {
        host: Host {
            remote: Box::leak(Box::new(remotes.handle(RemoteId::M5, scope))),
            link: Box::leak(Box::new(LinkState::new(machine))),
            motion: Box::leak(Box::new(observer)),
            config: CONFIG,
        },
        web: Box::leak(Box::new(remotes.handle(RemoteId::Web, scope))),
        started: Box::leak(Box::new(RefCell::new(Vec::new()))),
    };
    let mut motor = pin!(async {
        let mut tick = Ticker::every(Duration::from_millis(10));
        loop {
            let updated = controller.update().await;
            assert!(updated.is_ok() || HOMING_FAILS.load(Ordering::Relaxed));
            tick.next().await;
        }
    });
    let mut starts = pin!(async {
        loop {
            let answer = next_start(&rig.host, now_ms).await;
            rig.started.borrow_mut().push(answer);
        }
    });
    let mut run = pin!(supervisor.run(motion, runner));
    let mut scenario = pin!(scenario(rig));
    let mut cx = Context::from_waker(Waker::noop());
    for _ in 0..40000 {
        assert!(motor.as_mut().poll(&mut cx).is_pending());
        assert!(run.as_mut().poll(&mut cx).is_pending());
        assert!(starts.as_mut().poll(&mut cx).is_pending());
        if scenario.as_mut().poll(&mut cx).is_ready() {
            return;
        }
        MockDriver::get().advance(Duration::from_millis(5));
    }
    panic!("scenario stalled at {:?}", rig.m5().status());
}
