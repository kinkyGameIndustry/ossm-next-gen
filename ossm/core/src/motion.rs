use num_traits::float::Float;
use rsruckig::prelude::*;

use crate::background;
use crate::safety;
use crate::tuning;
use crate::tracking::{self, Cycle, Feedback, Limit, Phase, Reaction, Recovery, Step};
use crate::command::{Cancelled, MotionCommand, StateCommand, StateResponse};
use crate::state::MotionPhase;
use crate::{Board, MotionLimits, MotionChannels};

/// A move with its own acceleration limit (manual control) reaches it in
/// about this time. Patterns instead scale jerk with speed, which at low
/// speed is so soft that a reversal overshoots by millimetres.
const EXPLICIT_ACCELERATION_RAMP_SECS: f64 = 0.05;

/// About how long STOP and pause take, from any speed. It is no jolt:
/// 600 mm/s brakes with 0.8 g.
const STOP_SECS: f64 = 0.15;

/// A manual move planned in the background (see `background.rs`) takes over
/// this long after it was asked for. The planner runs while the motion loop
/// waits for its next tick, about 4 ms of every 10 ms on the ESP32-S3, so a
/// 19 ms plan needs about 50 ms.
const BACKGROUND_SWAP_US: u64 = 80_000;
/// The same for a Torque stroke: reading the position, or the higher update
/// rate, leaves the planner only about 0.8 ms of every 5 ms, so 19 ms of
/// planning takes some 120 ms.
const TORQUE_SWAP_US: u64 = 200_000;
/// A plan that was not ready in time gets twice as long the next time, up to
/// this many times its normal time: asked for again with the same time, it
/// might never be ready.
const MAX_SWAP_FACTOR: u64 = 8;

/// At a higher update rate, this many updates are judged at a time, and with
/// more than this many of them too slow the normal rate returns. A few are
/// expected: planning a stroke takes longer than an update.
const RATE_CHECK_UPDATES: u32 = 200;
const RATE_CHECK_SLOW: u32 = 30;

/// While Torque takes the position from the drive's answers, every so many
/// updates it reads the position to check them.
const REPLY_CHECK_UPDATES: u64 = 20;

/// How fast a Torque stroke that was slowed down for a rod that cannot keep up
/// comes back to its planned speed (1/s), and how long it takes to get the
/// command to the right distance ahead of the rod (s).
const PACE_UP: f64 = 5.0;
const PACE_SETTLE_S: f64 = 0.1;
/// Resistance from which the rod alone sets the pace. Below it, for example
/// while a heavy attachment gets up to speed, the pace drops less.
const PACE_FULL: f64 = 0.3;

/// A rod that is far behind but still moves on at this speed (mm/s), or this
/// part of the planned speed, over the last updates is not blocked.
const PROGRESS_MM_S: f64 = 20.0;
const PROGRESS_PART: f64 = 0.3;
const PROGRESS_UPDATES: usize = 3;

fn progress_speed(target: &MotionTarget) -> f64 {
    PROGRESS_MM_S.min(PROGRESS_PART * target.velocity)
}

/// Below this velocity (mm/s) a finished move counts as standing still.
const SETTLED_VELOCITY: f64 = 0.5;
/// Switched off with the zero point kept, the rod position is read every
/// update (one register read), and every this many updates the drive is also
/// checked for a restart (500 ms at 100 updates per second)
const HAND_CHECK_UPDATES: u64 = 50;
/// Switched off, the rod may rest a little past the zero point (against the
/// end stop homing found): still on the rail
const KEPT_BELOW_ZERO_MM: f64 = 10.0;

// Floor applied to velocity requests to prevent degenerate Ruckig inputs.
const MIN_VELOCITY: f64 = 0.001;
/// How far the far end of the rail is searched for after homing (mm).
const MAX_TRAVEL_SEARCH_MM: f64 = 400.0;
/// A measured rail shorter than this is taken as a misreading (mm).
const MIN_PLAUSIBLE_TRAVEL_MM: f64 = 100.0;

#[derive(Debug, Clone, Copy, PartialEq)]
enum MotionState {
    Disabled,
    Enabled,
    Ready,
    Moving,
    PostHome,
    /// Ruckig is decelerating to a smooth stop for the given reason.
    Stopping(StopReason),
    /// Motor is stationary; the instructed target is preserved for resume.
    Paused,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum StopReason {
    Pause,
    EndTorque,
    Disable,
    Home,
}

/// The last-commanded motion intent, independent of what ruckig is currently
/// planning. Pause/resume manipulates the ruckig input while leaving this
/// untouched.
#[derive(Debug, Clone, Copy)]
struct MotionTarget {
    /// Target position (mm).
    position: f64,
    /// Maximum velocity (mm/s).
    velocity: f64,
    /// Maximum jerk (mm/s/s/s)
    jerk: f64,
    /// The jerk without the softness setting, for stopping (mm/s/s/s).
    stop_jerk: f64,
    /// Maximum acceleration (mm/s/s)
    acceleration: f64,
    /// Velocity at the target (mm/s, signed). 0 stops there.
    arrival_velocity: f64,
    /// Shortest duration of the move (s).
    min_duration: Option<f64>,
    /// Manual and Torque moves keep their real velocity when replanning.
    explicit_acceleration: bool,
    /// Torque limit as a fraction (0.0–1.0). `None` uses the motor default.
    torque: Option<f64>,
    /// The position asked for, before a shortened Torque stroke turned it
    /// earlier (mm).
    requested: f64,
}

impl MotionTarget {
    /// Include the speed gained while ramping acceleration back to zero.
    fn needs_braking(&self, v: f64, a: f64) -> bool {
        let delta = a * a / (2.0 * self.jerk);
        if v * a < 0.0 {
            // Already braking: do not stretch the ramp past zero velocity.
            v.abs() > self.velocity + 1e-6 || a.abs() > self.acceleration || delta > v.abs()
        } else {
            v.abs() + delta > self.velocity + 1e-6
        }
    }
}

/// Drives the motion state machine and enforces safe motion profiles.
///
/// The controller owns a ruckig instance and generates jerk-limited
/// trajectories. Each tick, it samples the trajectory and calls
/// `board.set_position(mm)` with the next point on the curve. The board
/// is a dumb position follower — it never plans its own trajectory.
///
/// # Safety
///
/// Ruckig enforces the acceleration and jerk limits from [`MotionLimits`].
/// No upstream code (patterns, UI, remote) can cause motion that exceeds
/// these limits. The motor's internal trajectory planner is bypassed by
/// configuring it for maximum tracking speed.
pub struct MotionController<'a, B: Board> {
    board: B,
    channels: &'a MotionChannels,
    state: MotionState,
    limits: MotionLimits,
    /// The last-instructed motion target. `Some` when a move has been commanded,
    /// `None` when there is no active motion intent (e.g. disabled, just homed).
    target: Option<MotionTarget>,
    ruckig: Ruckig<1, ThrowErrorHandler>,
    input: InputParameter<1>,
    output: OutputParameter<1>,
    /// Number of `update` calls, for sample timestamps.
    updates: u64,
    update_interval_us: u64,
    /// The interval the platform asked for, used unless the tuning asks for
    /// a higher rate.
    base_interval_us: u64,
    /// The platform follows [`Self::update_interval_us`].
    rate_supported: bool,
    /// Updates at a higher rate in this check, and those that took too long.
    rate_updates: u32,
    rate_slow: u32,
    /// The rate that turned out too fast, until another one is chosen.
    too_fast_hz: Option<u16>,
    /// Trajectory time of this update (µs), for sample timestamps.
    time_us: u64,
    /// Longest update since the last published sample (µs).
    busy_us: u32,
    /// The drive's own gains, and those in it now.
    own_gains: Option<tuning::Gains>,
    gains: Option<tuning::Gains>,
    /// Tries left to read the drive's own gains.
    gain_reads: u8,
    /// The drive's acceleration register for normal tracking.
    ramp: u16,
    /// A tuning write failed: not tried again until the next start.
    tuning_failed: bool,
    /// Whether the drive's answers hold its position, see [`tuning::Reply`].
    reply_check: tuning::ReplyCheck,
    /// Force (0-1) of the stroke in progress, on its way to the setting, and
    /// the time (µs) of its next step. See [`tracking::ease_force`].
    force: f64,
    force_step_at: u64,
    /// The command behind `target`.
    command: Option<MotionCommand>,
    /// Position read or taken from an answer in the previous Torque update.
    last_actual: Option<f64>,
    /// The position last sent to the board (mm).
    commanded_mm: f64,
    /// The last positions sent, see `tracking::Trail`.
    trail: tracking::Trail,
    /// Where the rod is without resistance.
    follower: crate::follow::Follower,
    /// When the last position of a trajectory was sent (µs).
    sent_at: u64,
    /// Plans slower than a control tick since the last report.
    slow_plans: u32,
    /// Slowest plan since the last report (µs).
    slowest_plan_us: u64,
    /// Trajectory time (µs) at which the plan times are reported next.
    plan_report_at: u64,
    /// Torque limit last written to the board. Writing it costs a Modbus
    /// round trip, so it is only written when it changes.
    applied_torque: Option<f64>,
    feedback: Option<Feedback>,
    recovery: Option<Recovery>,
    /// Torque's handling of resistance, see `tracking`.
    cycle: Option<Cycle>,
    /// A shortened Torque stroke after the last attempt.
    limit: Option<Limit>,
    /// Where the current Torque stroke started (mm).
    stroke_origin: f64,
    // Direction of a shortened Torque stroke until the opposite move
    // demonstrates that the mechanism can still travel freely.
    blocked_direction: Option<f64>,
    disable_pending: bool,
    /// A move that was handed over but had not started when Pause came: Resume
    /// starts it.
    held_move: Option<MotionCommand>,
    /// The next transition to `Disabled` keeps the zero point (a regular
    /// disable of a homed motor)
    keep_home: bool,
    /// Disabled, and the drive may still know the zero point: checked when
    /// enabled again
    home_kept: bool,
    /// Where the rod was when enabled with the zero point kept: the next
    /// home starts from here instead of homing
    kept_at: Option<f64>,
    /// The shallowest position the move after homing may command: below 0
    /// only when starting there with the zero point kept
    post_home_floor: f64,
    /// The trajectory in `output` was planned in the background: sample it
    /// directly instead of through `ruckig.update`.
    following: bool,
    /// A manual move being planned in the background.
    pending: Option<Pending>,
    /// Numbers background plans, so a late result of an older one is ignored.
    generation: u32,
    /// Changes whenever the trajectory being followed is replaced, so a plan
    /// made from a prediction of the old one is not used.
    active_id: u32,
    /// Background plans taken over, missed swaps and the slowest plan (µs)
    /// since the last report.
    background_plans: u32,
    /// How fast a Torque stroke is run through: 1 as planned, less while the
    /// rod cannot keep up (see [`Self::adapt_pace`]).
    pace: f64,
    /// Where the rod was at the last updates of a Torque stroke, newest first
    /// (time in µs, mm).
    rod_path: [Option<(u64, f64)>; PROGRESS_UPDATES],
    missed_swaps: u32,
    /// How many times longer than normal the next background plan gets.
    swap_factor: u64,
    slowest_background_us: u64,
    /// Plans Ruckig only managed once relaxed, since the last report.
    relaxed_plans: u32,
}

/// A manual move planned in the background.
struct Pending {
    /// Acceleration and jerk limits it is planned with.
    limits: (f64, f64),
    generation: u32,
    /// The update at which the plan takes over.
    swap_at: u64,
    /// `active_id` when it was asked for.
    active: u32,
}

impl<'a, B: Board> MotionController<'a, B> {
    /// Create a new `MotionController` in the `Disabled` state.
    ///
    /// `update_interval_secs` must match the ticker period the caller uses.
    /// Ruckig uses this as its fixed time step, so timing accuracy matters.
    pub(crate) fn new(
        board: B,
        limits: MotionLimits,
        update_interval_secs: f64,
        channels: &'a MotionChannels,
    ) -> Self {
        let mut input = InputParameter::new(None);
        input.current_position[0] = limits.min_position_mm;
        input.target_position[0] = limits.min_position_mm;
        input.max_velocity[0] = MIN_VELOCITY;
        input.max_acceleration[0] = limits.max_acceleration_mm_s2;
        input.max_jerk[0] = limits.max_jerk_mm_s3;
        input.synchronization = Synchronization::None;
        input.duration_discretization = DurationDiscretization::Discrete;
        let commanded_mm = limits.min_position_mm;

        Self {
            board,
            channels,
            state: MotionState::Disabled,
            limits,
            target: None,
            ruckig: Ruckig::<1, ThrowErrorHandler>::new(None, update_interval_secs),
            input,
            output: OutputParameter::new(None),
            updates: 0,
            update_interval_us: (update_interval_secs * 1_000_000.0) as u64,
            base_interval_us: (update_interval_secs * 1_000_000.0) as u64,
            rate_supported: false,
            rate_updates: 0,
            rate_slow: 0,
            too_fast_hz: None,
            time_us: 0,
            busy_us: 0,
            own_gains: None,
            gains: None,
            gain_reads: 3,
            ramp: tuning::Settings::NEUTRAL.ramp(),
            tuning_failed: false,
            reply_check: tuning::ReplyCheck::default(),
            force: 1.0,
            force_step_at: 0,
            command: None,
            last_actual: None,
            commanded_mm,
            trail: tracking::Trail::new(commanded_mm),
            follower: crate::follow::Follower::new(commanded_mm),
            sent_at: 0,
            slow_plans: 0,
            slowest_plan_us: 0,
            plan_report_at: 0,
            applied_torque: None,
            feedback: None,
            recovery: None,
            cycle: None,
            limit: None,
            stroke_origin: commanded_mm,
            blocked_direction: None,
            disable_pending: false,
            held_move: None,
            keep_home: false,
            home_kept: false,
            kept_at: None,
            post_home_floor: 0.0,
            following: false,
            pending: None,
            generation: 0,
            active_id: 0,
            background_plans: 0,
            pace: 1.0,
            rod_path: [None; PROGRESS_UPDATES],
            missed_swaps: 0,
            swap_factor: 1,
            slowest_background_us: 0,
            relaxed_plans: 0,
        }
    }

    /// Advance the motion control loop by one step.
    ///
    /// Returns `Err` if the board reports a critical fault. The caller should
    /// treat this as an unrecoverable error for this control cycle — the
    /// controller will have already transitioned to `Disabled`.
    pub async fn update(&mut self) -> Result<(), B::Error> {
        let started = embassy_time::Instant::now();
        let result = self.update_inner().await;
        let busy_us = started.elapsed().as_micros();
        self.busy_us = self.busy_us.max(busy_us.min(u32::MAX as u64) as u32);
        self.check_rate(busy_us);
        result
    }

    /// Lets the tuning change the update rate. From then on the caller must
    /// wait [`update_interval_us`](Self::update_interval_us), read after each
    /// update, until the next one.
    pub fn allow_rate_changes(&mut self) {
        self.rate_supported = true;
    }

    /// Time from this update to the next (µs).
    pub fn update_interval_us(&self) -> u64 {
        self.update_interval_us
    }

    /// Runs at a higher rate than the platform asked for.
    pub fn fast(&self) -> bool {
        self.update_interval_us < self.base_interval_us
    }

    /// Back to the normal rate when updates keep taking longer than the
    /// time there is for them.
    fn check_rate(&mut self, busy_us: u64) {
        if !self.fast() || self.state != MotionState::Moving {
            return;
        }
        self.rate_updates += 1;
        self.rate_slow += u32::from(busy_us > self.update_interval_us);
        if self.rate_updates >= RATE_CHECK_UPDATES {
            if self.rate_slow > RATE_CHECK_SLOW {
                let rate = tuning::settings().rate_hz;
                log::warn!("{} of {} updates too slow for {} Hz: back to the normal rate", self.rate_slow, self.rate_updates, rate);
                self.too_fast_hz = Some(rate);
            }
            self.rate_updates = 0;
            self.rate_slow = 0;
        }
    }

    /// Takes over the update rate of the tuning. A trajectory is a function
    /// of time, so this may happen in the middle of one. Standing still needs
    /// no higher rate. Torque stays at the normal one: it takes about 6 ms per
    /// update on an ESP32-S3, so at 200 Hz the commands reached the motor
    /// late and unevenly, which made it stutter.
    fn apply_rate(&mut self, settings: &tuning::Settings) {
        if self.too_fast_hz.is_some_and(|rate| rate != settings.rate_hz) {
            self.too_fast_hz = None;
        }
        // A background plan counts its updates at the rate it was asked at
        if !self.rate_supported || self.pending.is_some() {
            return;
        }
        let free = matches!(
            self.state,
            MotionState::Ready | MotionState::Moving | MotionState::PostHome | MotionState::Stopping(_)
        ) && !self.suspended()
            && self.blocked_direction.is_none();
        let torque = tracking::enabled() || self.target.is_some_and(|t| t.torque.is_some());
        // Manual moves are planned in the background all the time, which needs
        // the time between updates at the normal rate
        let manual = !torque && self.target.is_some_and(|t| t.explicit_acceleration);
        let interval = if free && !manual && !torque && self.too_fast_hz.is_none() {
            self.base_interval_us.min(1_000_000 / u64::from(settings.rate_hz.max(1)))
        } else {
            self.base_interval_us
        };
        if interval != self.update_interval_us {
            self.update_interval_us = interval;
            self.ruckig.delta_time = interval as f64 / 1_000_000.0;
            self.rate_updates = 0;
            self.rate_slow = 0;
        }
    }

    /// Brings the drive's registers in line with the tuning, at most one per
    /// update and only while the rod stands still. Switched off, the drive
    /// gets its own gains back: homing then runs with those, and a restart of
    /// the controller reads them, not the tuned ones.
    async fn apply_drive_tuning(&mut self, settings: &tuning::Settings) {
        let off = self.state == MotionState::Disabled;
        if self.tuning_failed
            || self.disable_pending
            || !(off || matches!(self.state, MotionState::Ready | MotionState::Paused))
            || self.suspended()
            || self.blocked_direction.is_some()
            || !self.channels.state_cmd.is_empty()
        {
            return;
        }
        let result = if self.own_gains.is_none() && self.gain_reads > 0 {
            self.gain_reads -= 1;
            match self.board.drive_gains().await {
                Ok(gains) => {
                    self.own_gains = gains.map(tuning::original_gains);
                    self.gains = gains;
                    self.gain_reads = 0;
                    if let Some(gains) = gains {
                        log::info!("Gains of the drive: {:?}", gains);
                    }
                }
                Err(e) => log::warn!("Could not read the gains of the drive: {:?}", e),
            }
            Ok(())
        } else if !off && self.ramp != settings.ramp() {
            let ramp = settings.ramp();
            let result = self.board.set_drive_ramp(ramp).await;
            if result.is_ok() {
                self.ramp = ramp;
            }
            result
        } else if let (Some(own), Some(now)) = (self.own_gains, self.gains.as_mut()) {
            let wanted = if off { own } else { settings.gains(&own) };
            match wanted.difference(now) {
                Some(gain) => {
                    let value = wanted.get(gain);
                    let result = self.board.set_drive_gain(gain, value).await;
                    if result.is_ok() {
                        now.set(gain, value);
                        log::info!("{:?} of the drive: {}", gain, value);
                    }
                    result
                }
                None => Ok(()),
            }
        } else {
            Ok(())
        };
        if let Err(e) = result {
            log::error!("Could not tune the drive: {:?}", e);
            self.tuning_failed = true;
        }
    }

    /// Sets all tuned gains at once, before the first move: a pattern stands
    /// still for one update per stroke, so [`Self::apply_drive_tuning`] alone
    /// left the first strokes to the drive's own, much stiffer gains (heavy
    /// shocks at speed on a 57AIM).
    async fn tune_after_home(&mut self) {
        let (Some(own), false) = (self.own_gains, self.tuning_failed) else {
            return;
        };
        let wanted = tuning::settings().gains(&own);
        while let Some(now) = self.gains.as_mut()
            && let Some(gain) = wanted.difference(now)
        {
            let value = wanted.get(gain);
            if let Err(e) = self.board.set_drive_gain(gain, value).await {
                log::error!("Could not tune the drive: {:?}", e);
                self.tuning_failed = true;
                return;
            }
            now.set(gain, value);
            log::info!("{:?} of the drive: {}", gain, value);
        }
    }

    fn publish_tuning(&self) {
        let status = tuning::Status {
            rate_supported: self.rate_supported,
            rate_hz: (1_000_000 / self.update_interval_us.max(1)) as u16,
            too_fast: self.too_fast_hz.is_some(),
            own: self.own_gains,
            now: self.gains,
            ramp: self.ramp,
            failed: self.tuning_failed,
            reply: self.reply_check.verdict,
        };
        if tuning::status() != status {
            tuning::publish(status);
        }
    }

    /// The highest acceleration: of the machine, or of the drive's own curve
    /// when that is lower. A faster plan would make the rod lag behind and
    /// overshoot.
    fn max_acceleration(&self) -> f64 {
        let machine = self.limits.max_acceleration_mm_s2;
        self.board.ramp_limit_mm_s2(self.ramp).map_or(machine, |drive| drive.min(machine))
    }

    async fn update_inner(&mut self) -> Result<(), B::Error> {
        if self.disable_pending {
            self.board.disable().await?;
            self.disable_pending = false;
            self.transition(MotionState::Disabled);
        }
        if let Err(e) = self.board.tick().await {
            log::error!("Board tick fault: {:?}", e);
            self.drive_fault(crate::fault::Fault::MotorUnresponsive).await;
            return Err(e);
        }
        let settings = tuning::settings();
        self.apply_drive_tuning(&settings).await;
        self.ease_force().await;

        if let Err(e) = self.advance_motion().await {
            self.drive_fault(crate::fault::Fault::MotorUnresponsive).await;
            return Err(e);
        }

        if let Ok(cmd) = self.channels.state_cmd.try_receive() {
            self.process_state_command(cmd).await?;
        }

        if let Ok(cmd) = self.channels.move_cmd.try_receive() {
            if self.suspended() {
                self.update_recovery(cmd).await;
            } else {
                self.process_move_command(cmd).await;
            }
        }

        if self.suspended() { self.publish_state(); }
        self.publish_tracking();
        self.publish_tuning();
        // At higher rates every second sample: receivers are made for about
        // 100 per second
        if !self.fast() || self.update_interval_us * 2 > self.base_interval_us || self.updates.is_multiple_of(2) {
            self.publish_sample();
            self.busy_us = 0;
        }
        self.report_plans();
        self.updates += 1;
        // Last: the wait until the next update and the step of its sample must
        // be the same
        self.apply_rate(&settings);
        self.time_us += self.update_interval_us;

        Ok(())
    }

    async fn process_state_command(&mut self, cmd: StateCommand) -> Result<(), B::Error> {
        if matches!(cmd, StateCommand::Enable) && crate::fault::raised().is_some() {
            self.respond(StateResponse::Fault);
            return Ok(());
        }
        // A stop must never run the old braking trajectory from before a slip.
        if matches!(cmd, StateCommand::EndTorque | StateCommand::Disable) {
            let _ = self.channels.move_cmd.try_receive();
        }
        if matches!(cmd, StateCommand::EndTorque | StateCommand::Disable | StateCommand::Home) {
            self.held_move = None;
        }
        // Pausing during resistance handling holds where the rod is: Resume
        // continues the pattern.
        if (self.suspended() || self.blocked_direction.is_some())
            && matches!(cmd, StateCommand::Pause)
            && self.state == MotionState::Moving
        {
            let result = self.pause_in_place().await;
            self.respond(if result.is_ok() { StateResponse::Completed } else { StateResponse::Fault });
            return result;
        }
        if (self.suspended() || self.blocked_direction.is_some()) && matches!(cmd,
            StateCommand::EndTorque | StateCommand::Disable | StateCommand::Home
        ) {
            self.channels.move_resp.signal(Err(Cancelled));
            self.disable().await;
            self.respond(if matches!(cmd, StateCommand::Disable) { StateResponse::Completed } else { StateResponse::Fault });
            return Ok(());
        }
        match (&self.state, cmd) {
            (MotionState::Disabled, StateCommand::Enable) => match self.enable_board().await {
                Ok(()) => {
                    self.transition(MotionState::Enabled);
                    self.respond(StateResponse::Completed);
                }
                Err(e) => {
                    log::error!("Board enable failed: {:?}", e);
                    self.respond(StateResponse::Fault);
                    return Err(e);
                }
            },
            // Idempotent: already in the target state, nothing to do.
            // BLE remote RADR thrashes sometimes causing the catch-all
            // to trigger.
            (MotionState::Enabled, StateCommand::Enable)
            | (MotionState::Disabled, StateCommand::Disable) => {
                self.respond(StateResponse::Completed);
            }
            // PostHome creeps, so it needs no braking
            (MotionState::Enabled | MotionState::Ready | MotionState::PostHome, StateCommand::Disable) => {
                self.disable().await;
                self.respond(StateResponse::Completed);
            }
            (MotionState::Paused, StateCommand::Disable) => {
                self.channels.move_resp.signal(Err(Cancelled));
                self.disable().await;
                self.respond(StateResponse::Completed);
            }
            (MotionState::Moving, StateCommand::Disable) => {
                self.channels.move_resp.signal(Err(Cancelled));
                self.stop(StopReason::Disable);
            }
            (MotionState::Stopping(_), StateCommand::Disable) => {
                self.state = MotionState::Stopping(StopReason::Disable);
            }

            (MotionState::Enabled | MotionState::Ready, StateCommand::Home) => {
                match self.home().await {
                    Ok(()) => self.respond(StateResponse::Completed),
                    Err(e) => {
                        self.respond(StateResponse::Fault);
                        return Err(e);
                    }
                }
            }
            (MotionState::Moving, StateCommand::Home) => {
                self.channels.move_resp.signal(Err(Cancelled));
                self.stop(StopReason::Home);
            }
            (MotionState::Paused, StateCommand::Home) => {
                self.channels.move_resp.signal(Err(Cancelled));
                match self.home().await {
                    Ok(()) => self.respond(StateResponse::Completed),
                    Err(e) => {
                        self.respond(StateResponse::Fault);
                        return Err(e);
                    }
                }
            }

            (MotionState::Moving, StateCommand::EndTorque) => {
                self.stop(StopReason::EndTorque);
            }
            (MotionState::Stopping(StopReason::Pause), StateCommand::EndTorque) => {
                self.state = MotionState::Stopping(StopReason::EndTorque);
            }
            (MotionState::Paused, StateCommand::EndTorque) => self.finish_torque(),
            (MotionState::Ready | MotionState::PostHome, StateCommand::EndTorque) => {
                self.respond(StateResponse::Completed);
            }
            (MotionState::Moving, StateCommand::Pause) => {
                self.stop(StopReason::Pause);
                self.respond(StateResponse::Completed);
            }
            // Between two moves: the next one must not start after the pause
            (MotionState::Ready, StateCommand::Pause) => {
                if let Ok(cmd) = self.channels.move_cmd.try_receive() {
                    self.held_move = Some(cmd);
                }
                self.respond(StateResponse::Completed);
            }
            (MotionState::Ready, StateCommand::Resume) => {
                if let Some(cmd) = self.held_move.take() {
                    self.process_move_command(cmd).await;
                }
                self.respond(StateResponse::Completed);
            }

            (MotionState::Paused, StateCommand::Resume) => {
                self.resume().await;
                self.respond(StateResponse::Completed);
            }

            _ => {
                self.respond(StateResponse::InvalidTransition);
            }
        }

        Ok(())
    }

    async fn process_move_command(&mut self, cmd: MotionCommand) {
        self.held_move = None;
        match self.state {
            MotionState::Ready => {
                if self.blocked_direction.is_some() && cmd.torque.is_none() {
                    self.stop_torque().await;
                    return;
                }
                self.stroke_origin = self.commanded_mm;
                self.set_motion_target(cmd);
                self.apply_torque().await;
                if self.applied_torque.is_some() { self.transition(MotionState::Moving); }
            }

            // Manual control: plan the new target in the background, so the
            // motion loop keeps its pace
            MotionState::Moving if cmd.retarget && cmd.acceleration.is_some() && background::available() => {
                let target = self.make_target(cmd);
                self.command = Some(cmd);
                self.target = Some(target);
                self.apply_torque().await;
                if self.applied_torque.is_some()
                    && !self.request_background_plan(true, (target.acceleration, target.jerk))
                {
                    self.sync_ruckig();
                }
            }

            MotionState::Moving if cmd.torque.is_some() && self.target.is_some_and(|t| t.torque.is_some()) => {
                self.change_torque_stroke(cmd).await;
            }

            MotionState::Moving => {
                // Only attempt to update the current motion if
                // M. The command asks for it (manual control: follow right away)
                // A. The remaining time of the existing move is more then 1 second
                // B. The current max velocity is 0, indicating the device isn't actually moving
                // C. The current output time is 0, which often indicates an error state.
                // TODO, test again without the output.time check once things are slightly more stable.
                let remaining_time = self.output.trajectory.get_duration() - self.output.time;
                // P. Manual control is being followed: a pattern takes over
                //    right away, so a pending manual plan cannot replace it
                if cmd.retarget
                    || cmd.torque.is_some()
                    || self.following
                    || self.pending.is_some()
                    || self.input.max_velocity[0] == 0.0
                    || remaining_time > 1.0
                    || self.output.time == 0.0
                {
                    self.set_motion_target(cmd);
                    self.apply_torque().await;
                }
            }

            _ => {}
        }
    }

    /// End the run without latching an ordinary Torque obstruction.
    async fn stop_torque(&mut self) {
        log::warn!(
            "Torque switches the motor off: {:?}, at {:.1} mm, {:?}, turning {}",
            self.state, self.commanded_mm, self.cycle, self.blocked_direction.is_some()
        );
        let _ = self.channels.move_cmd.try_receive();
        self.channels.move_resp.signal(Err(Cancelled));
        if matches!(self.state, MotionState::Stopping(StopReason::Disable | StopReason::Home | StopReason::EndTorque)) {
            self.respond(StateResponse::Fault);
        }
        self.disable().await;
    }

    /// A new target (e.g. a Sensation or depth change) while the trajectory is
    /// suspended for recovery or resistance handling.
    async fn update_recovery(&mut self, cmd: MotionCommand) {
        let target = self.make_target(cmd);
        if target.torque.is_none() || target.velocity < 1.0 {
            self.stop_torque().await;
            return;
        }
        match self.cycle.map(|c| c.phase) {
            // Moving away from the obstacle or holding: only the direction of
            // the blocked stroke matters, and the speed of giving way stays.
            Some(Phase::Give | Phase::Hold) => {
                let cycle = self.cycle.as_ref().expect("cycle");
                if (target.position - cycle.blocked_mm) * cycle.dir < 0.0 {
                    self.stop_torque().await;
                    return;
                }
                if let Some(recovery) = self.recovery.as_mut() {
                    recovery.acceleration = recovery.acceleration.min(target.acceleration);
                }
            }
            _ => {
                let Some(recovery) = self.recovery.as_mut() else { return };
                let remaining = target.position - recovery.command;
                if remaining * (recovery.goal - recovery.command) < 0.0 {
                    self.stop_torque().await;
                    return;
                }
                // A live adjustment can reduce the demand immediately, never increase
                // output or speed to overcome resistance.
                recovery.max_speed = recovery.max_speed.min(target.velocity);
                recovery.acceleration = recovery.acceleration.min(target.acceleration);
                if remaining.abs() < (recovery.goal - recovery.command).abs() {
                    recovery.goal = target.position;
                }
            }
        }
        if let (Some(cycle), Some(force)) = (self.cycle.as_mut(), target.torque) {
            cycle.force = cycle.force.min(force);
        }
        self.target = Some(target);
        self.apply_torque().await;
    }

    async fn drive_fault(&mut self, reason: crate::fault::Fault) {
        crate::fault::raise(reason);
        // Cancel pending commands as well as stopping the physical drive.
        self.disable_pending = self.board.disable().await.is_err();
        self.enter_fault();
    }

    /// Slows a Torque stroke down to what the rod can follow. Against a load it
    /// may still move, only slower than planned. Going on at the planned speed
    /// ended in a resistance event, which takes away the push and starts
    /// slowly: again and again, that is stuttering. Instead, the command goes
    /// as fast as the rod, half the error limit further ahead than without
    /// load. It never goes slower than a rod that counts as blocked, so one
    /// that is held gets behind as before.
    fn adapt_pace(&mut self, actual: f64, resistance: f32, speed: Option<f64>, target: &MotionTarget) {
        if self.state != MotionState::Moving {
            self.pace = 1.0;
            return;
        }
        let up = self.pace + PACE_UP * self.update_interval_us as f64 / 1_000_000.0;
        let planned = self.output.new_velocity[0] / self.pace;
        let ahead = (self.commanded_mm - actual) * planned.signum();
        let wanted = match speed.map(|v| v * planned.signum()) {
            Some(speed) if resistance > 0.0 && ahead > 0.0 && planned.abs() > SETTLED_VELOCITY => {
                let room = self.follower.trailing(speed.max(0.0)) + f64::from(tracking::settings().error_mm) / 2.0;
                let follow = speed + (room - ahead) / PACE_SETTLE_S;
                (follow.max(progress_speed(target)) / planned.abs()).max(1.0 - f64::from(resistance) / PACE_FULL)
            }
            _ => 1.0,
        };
        self.pace = wanted.min(up).min(1.0);
    }

    /// Speed of the rod at `actual` over the last updates (mm/s).
    fn rod_speed(&self, actual: f64, now: u64) -> Option<f64> {
        let (then, from) = self.rod_path[PROGRESS_UPDATES - 1]?;
        Some((actual - from) / (now.saturating_sub(then).max(1) as f64 / 1e6))
    }

    /// A rod with this speed is behind, but still moves on to its target.
    fn progresses(&self, actual: f64, speed: Option<f64>, target: &MotionTarget) -> bool {
        let to_go = target.position - actual;
        self.state == MotionState::Moving
            && (self.commanded_mm - actual) * to_go > 0.0
            && speed.is_some_and(|v| v * to_go.signum() >= progress_speed(target))
    }

    /// Checks an answer of the drive against the positions read before and
    /// after it.
    fn compare_reply(&mut self, reply: f64, before: f64, actual: f64) {
        let mut newest = self.trail.recent(self.update_interval_us);
        let step = newest.next().unwrap_or(0.0) - newest.next().unwrap_or(0.0);
        self.reply_check.compare(reply, before, actual, step, self.trail.recent(self.update_interval_us));
    }

    async fn advance_motion(&mut self) -> Result<(), B::Error> {
        // Taken every update, so it is never an old one
        let reply = self.board.position_reply();
        // Only Torque issues moves with an explicit output fraction. In particular,
        // never poll the drive in Ready, during homing, or for ordinary moves.
        let Some(target) = self.target.filter(|t| t.torque.is_some()) else {
            self.feedback = None;
            self.last_actual = None;
            self.pace = 1.0;
            self.rod_path = [None; PROGRESS_UPDATES];
            if self.state == MotionState::Disabled && self.home_kept {
                self.follow_by_hand().await;
            }
            return self.tick().await;
        };
        // The extra current read costs a full RS485 transaction. Never put it
        // ahead of a position command, recovery, braking or a queued resume.
        let paused = self.state == MotionState::Paused;
        let sample_current = paused && self.updates % 20 == 0
            && self.channels.state_cmd.is_empty() && self.channels.move_cmd.is_empty();
        let handling = self.suspended() || self.blocked_direction.is_some();
        let measured = self.reply_check.verdict == tuning::Reply::Measured;
        self.follower.set_gains(self.gains);
        if reply.is_some() {
            // The answer came with the previous command
            self.follower.advance(self.sent_at);
        }
        // An answer is a position of just now. Resistance is only taken from
        // a read.
        let answer = reply.filter(|actual| {
            measured && !handling && self.state == MotionState::Moving
                && self.follower.follows(self.commanded_mm)
                && !self.follower.resisted(self.excess(*actual), f64::from(tracking::settings().error_mm))
        });
        let sample = match answer {
            Some(actual) => Some((actual, None)),
            None => self.board.feedback(sample_current).await?,
        };
        let Some((actual, amps)) = sample else {
            if self.suspended() || self.blocked_direction.is_some() {
                self.drive_fault(crate::fault::Fault::MotorUnresponsive).await;
                return Ok(());
            }
            return self.tick().await;
        };
        // Read every update, so changes apply right away.
        let cfg = tracking::settings();
        let error = self.commanded_mm - actual;
        // Measured against where a free rod is by now, so trailing the
        // commands at speed is not taken for resistance. A command set
        // outside the planner (a recovery, a hold) starts over.
        let now = embassy_time::Instant::now().as_micros();
        if self.trail.newest() != self.commanded_mm {
            self.trail = tracking::Trail::new(self.commanded_mm);
        }
        if !self.follower.follows(self.commanded_mm) {
            self.follower.restart(actual, self.commanded_mm, now);
        } else if answer.is_none() {
            self.follower.advance(now);
        }
        let error_mm = f64::from(cfg.error_mm);
        let excess = self.excess(actual);
        let resisted = self.follower.resisted(excess, error_mm);
        let resistance = if handling { 1.0 } else { self.follower.resistance(excess, error_mm) };
        if !handling && !resisted && self.state == MotionState::Moving {
            self.follower.learn(actual);
        }
        let before = self.last_actual.replace(actual);
        if answer.is_none() && !handling && let (Some(reply), Some(before)) = (reply, before) {
            self.compare_reply(reply, before, actual);
        }
        let min = self.limits.min_position_mm;
        let max = self.limits.max_position_mm;
        if !actual.is_finite() || actual < min - 2.0 || actual > max + 2.0 {
            self.drive_fault(crate::fault::Fault::Tracking).await;
            return Ok(());
        }
        let recovering = self.suspended();
        self.feedback = Some(Feedback {
            position_mm: actual,
            error_mm: error,
            resistance,
            current_a: if paused {
                amps.or_else(|| self.feedback.and_then(|f| f.current_a))
            } else {
                None
            },
            recovering,
        });

        if self.cycle.is_some_and(|c| c.phase == Phase::Hold) {
            return self.advance_hold(actual.clamp(min, max), now, &cfg, target).await;
        }

        let turning = self.blocked_direction.is_some();
        let sampled_at = if answer.is_some() { self.sent_at } else { now };
        let speed = self.rod_speed(actual, sampled_at);
        let progresses = self.progresses(actual, speed, &target);
        self.rod_path.rotate_right(1);
        self.rod_path[0] = Some((sampled_at, actual));
        if self.recovery.is_none() && (turning || (resisted && !progresses) || excess.abs() > 30.0) {
            if excess.abs() > 30.0 {
                self.drive_fault(crate::fault::Fault::Tracking).await;
                return Ok(());
            }
            let start = actual.clamp(min, max);
            let remaining = target.position - start;
            // Behind while no stroke runs: against something right at the turn,
            // or pushed by hand. Go on from where the rod is.
            match self.state {
                MotionState::Ready if !turning => {
                    self.board.set_position(start).await?;
                    self.commanded_mm = start;
                    self.input.current_position[0] = start;
                    self.input.current_velocity[0] = 0.0;
                    self.input.current_acceleration[0] = 0.0;
                    return Ok(());
                }
                MotionState::Paused | MotionState::Stopping(StopReason::Pause) => return self.pause_in_place().await,
                _ => {}
            }
            if self.state != MotionState::Moving || target.velocity < 1.0
                || self.blocked_direction.is_some_and(|d| d * remaining >= 0.0 || remaining.abs() < 1.0)
            {
                self.stop_torque().await;
                return Ok(());
            }
            // Never chase a stale setpoint in the opposite direction. After
            // yielding a stroke, first verify 3 mm of travel towards the next
            // endpoint at the reduced speed and with the same output ceiling.
            let goal = if turning || error * remaining <= 0.0 {
                start + remaining.clamp(-3.0, 3.0)
            } else {
                self.commanded_mm.clamp(start.min(target.position), start.max(target.position))
            };
            let speed = f64::from(cfg.retry_speed_mm_s).min(target.velocity);
            let acceleration = f64::from(cfg.acceleration_mm_s2).min(target.acceleration);
            self.cancel_background();
            self.board.set_position(start).await?;
            self.board.recovery_limits(Some((speed, acceleration))).await?;
            self.recovery = Some(Recovery::new(goal, start, speed, acceleration, now));
            if !turning {
                // A possible resistance event: it counts once no progress is
                // made for `detect_ms`.
                let dir = if remaining.abs() > 1e-9 { remaining.signum() } else { error.signum() };
                let force = target.torque.unwrap_or(1.0);
                self.cycle = Some(Cycle::new(dir, self.stroke_origin, start, force, now));
            }
            self.commanded_mm = start;
            if let Some(sample) = &mut self.feedback { sample.recovering = true; }
            return Ok(());
        }

        if self.recovery.is_none() {
            self.adapt_pace(actual, resistance, speed, &target);
        }
        let Some(recovery) = &mut self.recovery else {
            self.tick().await?;
            // Now and then the answer is checked against a read. After the
            // command: before it, the read held up the motor
            if let (Some(reply), Some(before)) = (answer, before)
                && self.updates.is_multiple_of(REPLY_CHECK_UPDATES)
                && let Some((actual, _)) = self.board.feedback(false).await?
            {
                self.compare_reply(reply, before, actual);
            }
            return Ok(());
        };
        let position = actual.clamp(min, max);
        let step = recovery.advance(position, now, cfg.detect_ms);
        let command = recovery.command;
        let phase = self.cycle.map(|c| c.phase);
        match step {
            Step::Invalid => self.drive_fault(crate::fault::Fault::Tracking).await,
            // Blocked on the way back too: no direction is free.
            Step::Turn | Step::Timeout if turning => self.stop_torque().await,
            // Held while giving way: stay there and try again, but not for ever.
            Step::Turn | Step::Timeout if phase == Some(Phase::Give) => {
                let stuck = self.cycle.as_mut().map_or(0, |cycle| {
                    cycle.stuck += 1;
                    cycle.stuck
                });
                if stuck >= tracking::MAX_STUCK {
                    self.stop_torque().await;
                } else {
                    self.start_hold(position, now).await?;
                }
            }
            // No progress, or so little that it takes much too long
            Step::Turn | Step::Timeout if self.cycle.is_some() => self.blocked(position, now, &cfg).await?,
            Step::Timeout => self.stop_torque().await,
            Step::Follow => {
                self.board.set_position(command).await?;
                self.commanded_mm = command;
                // Build up the output of a retry, in a few steps.
                if let Some(cycle) = self.cycle.as_mut().filter(|c| c.phase == Phase::Retry) {
                    let scale = tracking::retry_scale(cfg.retry_force, now.saturating_sub(cycle.since_us));
                    if scale != cycle.scale {
                        cycle.scale = scale;
                        self.apply_torque().await;
                    }
                }
            }
            Step::Settled if phase == Some(Phase::Give) => {
                if let Some(cycle) = self.cycle.as_mut() {
                    cycle.stuck = 0;
                }
                self.start_hold(position, now).await?;
            }
            Step::Turn => self.turn_back(position).await?,
            Step::Settled => {
                // Passed (or caught up): back to the pattern, with the full
                // Force. Restore normal tracking only after measured travel has
                // resumed and the residual error is gone.
                self.board.set_position(position).await?;
                self.board.recovery_limits(None).await?;
                self.recovery = None;
                self.cycle = None;
                self.blocked_direction = None;
                self.commanded_mm = position;
                self.input.current_position[0] = position;
                self.input.current_velocity[0] = 0.0;
                self.input.current_acceleration[0] = 0.0;
                if let Some(target) = self.target.as_mut() {
                    target.arrival_velocity = 0.0;
                    target.acceleration = target.acceleration.min(f64::from(cfg.acceleration_mm_s2));
                    target.jerk = target.jerk.min(target.acceleration * 10.0);
                }
                self.apply_torque().await;
                self.sync_ruckig();
            }
        }
        Ok(())
    }

    /// How far the rod is from where it can be without resistance (mm). A
    /// drive that does not tell its gains may also be anywhere along the last
    /// commands: how it follows is not known.
    fn excess(&self, actual: f64) -> f64 {
        let excess = self.follower.excess(actual);
        if self.gains.is_some() {
            return excess;
        }
        let trailing = self.trail.error(actual, self.update_interval_us);
        if trailing.abs() < excess.abs() { trailing } else { excess }
    }

    /// Recovery, or Torque's handling of resistance, has taken over from
    /// the planned trajectory.
    fn suspended(&self) -> bool {
        self.recovery.is_some() || self.cycle.is_some()
    }

    /// Blocked while pushing or retrying: give way, hold, or after the last
    /// attempt do what the settings say.
    async fn blocked(&mut self, position: f64, now: u64, cfg: &tracking::Settings) -> Result<(), B::Error> {
        let (min, max) = (self.limits.min_position_mm, self.limits.max_position_mm);
        let Some(cycle) = self.cycle.as_mut() else { return Ok(()) };
        match cycle.blocked(cfg, position, min, max) {
            Reaction::Give(goal) => {
                cycle.enter(Phase::Give, position, now);
                let acceleration = self.target.map_or(f64::INFINITY, |t| t.acceleration);
                let acceleration = f64::from(cfg.acceleration_mm_s2).min(acceleration);
                let speed = f64::from(cfg.give_speed_mm_s).min(self.speed_cap_mm_s());
                self.board.set_position(position).await?;
                self.commanded_mm = position;
                self.board.recovery_limits(Some((speed, acceleration))).await?;
                self.recovery = Some(Recovery::new(goal, position, speed, acceleration, now));
                // Back to Force after a softer retry
                self.apply_torque().await;
            }
            Reaction::Hold => self.start_hold(position, now).await?,
            Reaction::GiveUp(after) => {
                let cycle = *cycle;
                self.cycle = None;
                match after {
                    tracking::After::Pause => {
                        self.pause_in_place().await?;
                        tracking::request_pause();
                    }
                    tracking::After::Shorter | tracking::After::Reverse => {
                        if after == tracking::After::Shorter {
                            self.limit = Some(Limit::before(cycle.blocked_mm, cycle.origin, cycle.dir, min, max));
                        }
                        self.turn_back(position).await?;
                    }
                }
            }
        }
        Ok(())
    }

    async fn start_hold(&mut self, position: f64, now: u64) -> Result<(), B::Error> {
        self.board.set_position(position).await?;
        self.commanded_mm = position;
        self.recovery = None;
        if let Some(cycle) = self.cycle.as_mut() {
            cycle.enter(Phase::Hold, position, now);
        }
        self.apply_torque().await;
        Ok(())
    }

    /// Holds the position (yielding to a push), then starts the next retry
    /// towards the target of the blocked stroke.
    async fn advance_hold(
        &mut self,
        actual: f64,
        now: u64,
        cfg: &tracking::Settings,
        target: MotionTarget,
    ) -> Result<(), B::Error> {
        let Some(cycle) = self.cycle.as_mut() else { return Ok(()) };
        if (cycle.hold_mm - actual).abs() > 30.0 {
            self.drive_fault(crate::fault::Fault::Tracking).await;
            return Ok(());
        }
        if !cycle.hold(actual, now, cfg.hold_ms) {
            let hold = cycle.hold_mm;
            self.board.set_position(hold).await?;
            self.commanded_mm = hold;
            return Ok(());
        }
        cycle.enter(Phase::Retry, actual, now);
        cycle.scale = tracking::retry_scale(cfg.retry_force, 0);
        let speed = f64::from(cfg.retry_speed_mm_s).min(target.velocity);
        let acceleration = f64::from(cfg.acceleration_mm_s2).min(target.acceleration);
        self.board.set_position(actual).await?;
        self.commanded_mm = actual;
        self.board.recovery_limits(Some((speed, acceleration))).await?;
        self.recovery = Some(Recovery::new(target.position, actual, speed, acceleration, now));
        self.apply_torque().await;
        Ok(())
    }

    /// Ends the blocked half-stroke where the rod is and lets the pattern
    /// choose the opposite endpoint. Its first 3 mm are checked under the
    /// recovery limits.
    async fn turn_back(&mut self, position: f64) -> Result<(), B::Error> {
        // Keep the drive limited across a reversal.
        self.board.set_position(position).await?;
        self.recovery = None;
        self.cycle = None;
        self.commanded_mm = position;
        self.input.current_position[0] = position;
        self.input.current_velocity[0] = 0.0;
        self.input.current_acceleration[0] = 0.0;
        // Discard any queued update for the interrupted half of the stroke.
        self.blocked_direction = self.target.map(|t| t.position - position);
        let _ = self.channels.move_cmd.try_receive();
        self.transition(MotionState::Ready);
        self.channels.move_resp.signal(Ok(()));
        Ok(())
    }

    /// Stops resistance handling and holds where the rod is, paused with the
    /// pattern's target kept: Resume continues it.
    async fn pause_in_place(&mut self) -> Result<(), B::Error> {
        let (min, max) = (self.limits.min_position_mm, self.limits.max_position_mm);
        let position = self.feedback.map_or(self.commanded_mm, |f| f.position_mm).clamp(min, max);
        self.cancel_background();
        self.recovery = None;
        self.cycle = None;
        self.blocked_direction = None;
        self.board.set_position(position).await?;
        self.board.recovery_limits(None).await?;
        self.commanded_mm = position;
        self.input.control_interface = ControlInterface::Position;
        self.input.current_position[0] = position;
        self.input.current_velocity[0] = 0.0;
        self.input.current_acceleration[0] = 0.0;
        self.output.new_velocity[0] = 0.0;
        self.output.new_acceleration[0] = 0.0;
        if let Some(target) = self.target.as_mut() {
            target.arrival_velocity = 0.0;
            target.min_duration = None;
        }
        self.apply_torque().await;
        self.transition(MotionState::Paused);
        Ok(())
    }

    fn publish_tracking(&self) {
        let status = tracking::Status {
            phase: self.cycle.map_or(Phase::Push, |c| c.phase),
            attempt: self.cycle.map_or(0, |c| c.attempt),
            limit_mm: self.limit.map(|l| l.mm as f32),
        };
        if tracking::status() != status {
            tracking::publish(status);
        }
    }

    /// Sample the ruckig trajectory and send the position to the board.
    async fn tick(&mut self) -> Result<(), B::Error> {
        if !matches!(
            self.state,
            MotionState::Moving | MotionState::PostHome | MotionState::Stopping(_)
        ) {
            return Ok(());
        }

        let paced = self.pace < 1.0 && self.state == MotionState::Moving && self.trajectory_runs();
        if paced {
            // Plans made for the planned speed would take over in the wrong
            // place. From here the trajectory is only sampled, slower
            self.pending = None;
            self.generation = self.generation.wrapping_add(1);
            self.following = true;
            if let Some(target) = self.target
                && (self.input.target_position[0] != target.position || self.input.max_velocity[0] != target.velocity)
            {
                self.sync_ruckig();
            }
        } else if self.state == MotionState::Moving {
            self.swap_background_plan();
            // A live reduction may have used the old limits to brake. Once
            // braking ends, use the lower limits for the rest of this stroke.
            let v = self.input.current_velocity[0];
            let a = self.input.current_acceleration[0];
            let torque = self.target.filter(|t| t.torque.is_some());
            if let Some(target) = torque.filter(|_| background::available()) {
                self.follow_target(&target);
            } else if let Some(target) = torque
                && self.input.control_interface == ControlInterface::Position
                && (self.input.max_acceleration[0] > target.acceleration
                    || self.input.max_jerk[0] > target.jerk)
                && v * a >= 0.0 && a.abs() <= target.acceleration
                && !target.needs_braking(v, a)
            {
                self.sync_ruckig();
            }
        }

        let result = if self.following {
            Ok(self.sample_followed())
        } else {
            let started = embassy_time::Instant::now();
            let planned = self.output.time == 0.0;
            let mut result = self.ruckig.update(&self.input, &mut self.output);
            // Ruckig sometimes fails on a valid plan: make it easier step by
            // step, down to braking to a standstill
            let mut level = 0;
            while result.is_err() {
                level += 1;
                let (acceleration, jerk) = (self.max_acceleration(), self.limits.max_jerk_mm_s3);
                if !background::relax(&mut self.input, level, acceleration, jerk) {
                    break;
                }
                result = self.ruckig.update(&self.input, &mut self.output);
            }
            if level > 0 {
                self.relaxed_plans += 1;
            }
            if planned {
                self.note_plan_time(started.elapsed().as_micros());
            }
            result
        };
        let result = match result {
            Ok(result) => result,
            Err(error) => {
                // Not retried every tick (that stalled the motion loop for
                // good): the motor holds its last position
                log::error!("Ruckig could not plan, holding position: {:?}", error);
                return self.give_up_plan().await;
            }
        };

        if !matches!(result, RuckigResult::Working | RuckigResult::Finished) {
            return Ok(());
        }

        let mm;
        if self.state != MotionState::PostHome {
            mm = self.output.new_position[0]
                .clamp(self.limits.min_position_mm, self.limits.max_position_mm);
        } else {
            mm = self.output.new_position[0]
                .clamp(self.post_home_floor, self.limits.max_position_mm); //Unclamped to move from home position to min
        }

        if let Err(e) = self.board.set_position(mm).await {
            log::error!("Board set_position failed: {:?}", e);
            return Err(e);
        }
        self.commanded_mm = mm;
        self.trail.push(mm);
        self.sent_at = embassy_time::Instant::now().as_micros();
        self.follower.sent(mm, self.sent_at);
        self.output.pass_to_input(&mut self.input);
        self.publish_state();

        if result == RuckigResult::Finished {
            match self.state {
                MotionState::Stopping(StopReason::EndTorque) => self.finish_torque(),
                MotionState::Stopping(StopReason::Pause) => {
                    self.transition(MotionState::Paused);
                }
                MotionState::Stopping(StopReason::Disable) => {
                    self.disable().await;
                    self.respond(StateResponse::Completed);
                }
                MotionState::Stopping(StopReason::Home) => match self.home().await {
                    Ok(()) => self.respond(StateResponse::Completed),
                    Err(e) => {
                        self.respond(StateResponse::Fault);
                        return Err(e);
                    }
                },
                // A move that arrives with velocity (manual control) and got
                // no next target in time: come to rest at its target
                MotionState::Moving if self.output.new_velocity[0].abs() > SETTLED_VELOCITY => {
                    if let Some(target) = self.target.as_mut() {
                        target.arrival_velocity = 0.0;
                        target.min_duration = None;
                    }
                    self.sync_ruckig();
                }
                _ => {
                    // A Torque stroke reached a shortened turn point: creep on,
                    // until the full stroke is back.
                    if let (Some(limit), Some(target)) = (self.limit.as_mut(), self.target.filter(|t| t.torque.is_some()))
                        && limit.arrived(target.requested, tracking::settings().creep_mm)
                    {
                        self.limit = None;
                    }
                    self.target = None;
                    self.channels.move_resp.signal(Ok(()));
                    self.transition(MotionState::Ready);
                }
            }
        }

        Ok(())
    }

    /// No plan could be made, not even to brake: ends the move where the
    /// motor was last sent, as if it had finished there.
    async fn give_up_plan(&mut self) -> Result<(), B::Error> {
        self.input.current_velocity[0] = 0.0;
        self.input.current_acceleration[0] = 0.0;
        self.input.control_interface = ControlInterface::Position;
        self.input.target_position[0] = self.commanded_mm;
        self.input.target_velocity[0] = 0.0;
        self.input.minimum_duration = None;
        match self.state {
            MotionState::Stopping(StopReason::EndTorque) => self.finish_torque(),
            MotionState::Stopping(StopReason::Pause) => self.transition(MotionState::Paused),
            MotionState::Stopping(StopReason::Disable) => {
                self.disable().await;
                self.respond(StateResponse::Completed);
            }
            MotionState::Stopping(StopReason::Home) => match self.home().await {
                Ok(()) => self.respond(StateResponse::Completed),
                Err(e) => {
                    self.respond(StateResponse::Fault);
                    return Err(e);
                }
            },
            _ => {
                self.target = None;
                self.channels.move_resp.signal(Ok(()));
                self.transition(MotionState::Ready);
            }
        }
        Ok(())
    }

    fn swap_ticks(&self) -> u64 {
        let torque = self.target.is_some_and(|t| t.torque.is_some());
        let swap_us = if torque { TORQUE_SWAP_US } else { BACKGROUND_SWAP_US };
        swap_us * self.swap_factor / self.update_interval_us.max(1)
    }

    /// Position, velocity and acceleration at the update where a plan asked
    /// for now takes over. `None` when the trajectory ends before then.
    fn state_at_swap(&self) -> Option<(f64, f64, f64)> {
        let at = self.output.time + self.swap_ticks() as f64 * self.update_interval_us as f64 / 1_000_000.0;
        if self.output.time < 0.0 || at > self.output.trajectory.get_duration() {
            return None;
        }
        let mut position = self.output.new_position.clone();
        let mut velocity = self.output.new_velocity.clone();
        let mut acceleration = self.output.new_acceleration.clone();
        self.output.trajectory.at_time(
            at,
            &mut Some(&mut position),
            &mut Some(&mut velocity),
            &mut Some(&mut acceleration),
            &mut None,
            &mut None,
        );
        Some((position[0], velocity[0], acceleration[0]))
    }

    /// Asks the background planner for a trajectory to the current target,
    /// starting from where the trajectory being followed will be
    /// [`BACKGROUND_SWAP_US`] after its last sample. `sampled` tells
    /// whether this update has already taken its sample (after `tick`), which
    /// decides at which update the plan takes over. False when the state cannot
    /// be predicted (the trajectory ends before then), so the caller plans now.
    fn request_background_plan(&mut self, sampled: bool, (acceleration_limit, jerk_limit): (f64, f64)) -> bool {
        let Some(target) = self.target else {
            return false;
        };
        let dt = self.update_interval_us as f64 / 1_000_000.0;
        let swap_ticks = self.swap_ticks();
        let Some((position, velocity, acceleration)) = self.state_at_swap() else {
            return false;
        };

        let mut input = self.input.clone();
        input.control_interface = ControlInterface::Position;
        // Rounded to whole updates, a plan can get a detour in speed. Only
        // moves that are followed up while passing their target need that
        input.duration_discretization = if target.torque.is_some() {
            DurationDiscretization::Continuous
        } else {
            DurationDiscretization::Discrete
        };
        input.current_position[0] = position;
        input.current_velocity[0] = velocity;
        input.current_acceleration[0] = acceleration;
        input.target_position[0] = target.position;
        input.target_velocity[0] = target.arrival_velocity;
        input.max_velocity[0] = target.velocity;
        input.max_acceleration[0] = acceleration_limit;
        input.max_jerk[0] = jerk_limit;
        input.minimum_duration = target.min_duration;

        // A request replaces one still pending
        self.generation = self.generation.wrapping_add(1);
        background::submit(background::Job {
            generation: self.generation,
            input,
            delta_time: dt,
        });
        self.pending = Some(Pending {
            limits: (acceleration_limit, jerk_limit),
            generation: self.generation,
            // The update whose sample is `at`
            swap_at: self.updates + swap_ticks - u64::from(!sampled),
            active: self.active_id,
        });
        true
    }

    /// At its tick, switches over to the trajectory planned in the
    /// background. A plan that is not ready by then is asked for again from a
    /// later point; the current trajectory carries on meanwhile.
    fn swap_background_plan(&mut self) {
        let due = self.pending.as_ref().is_some_and(|p| self.updates >= p.swap_at);
        if !due {
            return;
        }
        let Some(pending) = self.pending.take() else {
            return;
        };
        if pending.active != self.active_id {
            return;
        }
        match background::take(pending.generation) {
            Some(done) => {
                self.swap_factor = 1;
                self.slowest_background_us = self.slowest_background_us.max(done.micros);
                match done.trajectory {
                    Some(trajectory) => {
                        self.background_plans += 1;
                        self.output.trajectory = trajectory;
                        // Sampled at 0 this tick: exactly where the old one is
                        self.output.time = -(self.update_interval_us as f64 / 1_000_000.0);
                        // As planned, possibly relaxed
                        self.input = done.input;
                        self.active_id = self.active_id.wrapping_add(1);
                        self.following = true;
                    }
                    None => {
                        log::warn!("Background plan failed, planning in the motion loop");
                        self.sync_ruckig();
                    }
                }
            }
            None => {
                self.missed_swaps += 1;
                self.swap_factor = (self.swap_factor * 2).min(MAX_SWAP_FACTOR);
                // Its result would come too late now
                self.generation = self.generation.wrapping_add(1);
                // Called before this update's sample
                if !self.request_background_plan(false, pending.limits) {
                    self.sync_ruckig();
                }
            }
        }
    }

    /// The next point of a trajectory planned in the background.
    fn sample_followed(&mut self) -> RuckigResult {
        self.output.time += self.pace * self.update_interval_us as f64 / 1_000_000.0;
        self.output.trajectory.at_time(
            self.output.time,
            &mut Some(&mut self.output.new_position),
            &mut Some(&mut self.output.new_velocity),
            &mut Some(&mut self.output.new_acceleration),
            &mut Some(&mut self.output.new_jerk),
            &mut None,
        );
        if self.pace < 1.0 {
            // As it really moves: a stop or new plan goes on from here
            self.output.new_velocity[0] *= self.pace;
            self.output.new_acceleration[0] *= self.pace * self.pace;
        }
        if self.output.time > self.output.trajectory.get_duration() {
            RuckigResult::Finished
        } else {
            RuckigResult::Working
        }
    }

    /// Drops background planning: the trajectory is replaced or motion ends.
    fn cancel_background(&mut self) {
        if self.following || self.pending.is_some() {
            self.ruckig.reset();
        }
        self.pending = None;
        self.following = false;
        self.generation = self.generation.wrapping_add(1);
        self.active_id = self.active_id.wrapping_add(1);
    }

    /// Keeps track of how long new Ruckig plans take, and reports the slowest
    /// one every 10 s when any took longer than a control tick (which delays
    /// the motion loop).
    fn note_plan_time(&mut self, micros: u64) {
        self.slowest_plan_us = self.slowest_plan_us.max(micros);
        if micros > self.update_interval_us {
            self.slow_plans += 1;
        }
    }

    /// Reports the plan statistics every 10 s.
    fn report_plans(&mut self) {
        if self.time_us >= self.plan_report_at {
            if self.slow_plans > 0 {
                log::warn!(
                    "Ruckig: {} plans slower than a tick in 10 s, slowest {} us",
                    self.slow_plans,
                    self.slowest_plan_us
                );
            }
            if self.background_plans > 0 || self.missed_swaps > 0 {
                log::info!(
                    "Background plans in 10 s: {} taken over, {} missed their tick, slowest {} us",
                    self.background_plans,
                    self.missed_swaps,
                    self.slowest_background_us
                );
            }
            if self.relaxed_plans > 0 {
                log::warn!("Ruckig: {} plans in 10 s only worked relaxed", self.relaxed_plans);
            }
            self.relaxed_plans = 0;
            self.slow_plans = 0;
            self.slowest_plan_us = 0;
            self.background_plans = 0;
            self.missed_swaps = 0;
            self.slowest_background_us = 0;
            self.plan_report_at = self.time_us + 10_000_000;
        }
    }

    /// Run the homing sequence. Transitions to `Ready` on success, stays
    /// `Disabled` on failure.
    async fn home(&mut self) -> Result<(), B::Error> {
        if let Some(start_mm) = self.kept_at.take() {
            crate::homing::kept();
            log::info!("Kept the zero point: starting at {:.1} mm without homing", start_mm);
            self.tune_after_home().await;
            self.start_after_home(start_mm);
            // Stays where it is, unless shallower than the rail allows
            self.input.target_position[0] = start_mm.clamp(self.limits.min_position_mm, self.limits.max_position_mm);
            return Ok(());
        }
        crate::homing::started();
        let started = embassy_time::Instant::now();
        // Homing writes the acceleration register when it is done
        self.ramp = tuning::settings().ramp();
        if let Err(e) = self.board.home().await {
            log::error!("Board home failed: {:?}", e);
            self.transition(MotionState::Disabled);
            crate::homing::failed();
            return Err(e);
        }
        if crate::homing::stop_requested() {
            self.end_homing().await;
            return Ok(());
        }
        let mut start_mm = 0.0;
        match self
            .board
            .measure_travel_mm(MAX_TRAVEL_SEARCH_MM, crate::range::TRAVEL_MARGIN_MM)
            .await
        {
            Ok(Some(far_end)) if (MIN_PLAUSIBLE_TRAVEL_MM..MAX_TRAVEL_SEARCH_MM).contains(&far_end) => {
                let margin = crate::range::TRAVEL_MARGIN_MM;
                self.limits.min_position_mm = margin;
                self.limits.max_position_mm = far_end - margin;
                crate::range::set(margin, far_end - margin);
                log::info!(
                    "Rail measured: {:.1} mm, using {:.1}-{:.1} mm",
                    far_end,
                    margin,
                    far_end - margin
                );
                // The board returned to the margin, not to zero
                start_mm = self.board.position_mm().await.unwrap_or(margin);
            }
            Ok(Some(far_end)) => {
                log::warn!(
                    "Rail measured as {:.1} mm, which is implausible: keeping {:.1}-{:.1} mm",
                    far_end,
                    self.limits.min_position_mm,
                    self.limits.max_position_mm
                );
                start_mm = self.board.position_mm().await.unwrap_or(0.0);
            }
            Ok(None) => {}
            Err(e) => {
                log::error!("Measuring the rail failed: {:?}", e);
                self.transition(MotionState::Disabled);
                crate::homing::failed();
                return Err(e);
            }
        }

        if crate::homing::stop_requested() {
            self.end_homing().await;
            return Ok(());
        }
        let duration_ms = started.elapsed().as_millis().min(u32::MAX as u64) as u32;
        crate::homing::succeeded(duration_ms);
        self.tune_after_home().await;
        self.start_after_home(start_mm);
        Ok(())
    }

    /// Stopped while it homed. The disable that asked for it still follows.
    async fn end_homing(&mut self) {
        log::info!("Homing stopped");
        crate::homing::stopped();
        self.disable().await;
    }

    /// Checks the kept zero point first: enabling changes what tells a
    /// restarted drive.
    async fn enable_board(&mut self) -> Result<(), B::Error> {
        self.check_kept_home().await;
        self.tuning_failed = false;
        self.reply_check = tuning::ReplyCheck::default();
        // Enabling writes the acceleration register
        let ramp = tuning::settings().ramp();
        self.board.enable().await?;
        self.ramp = ramp;
        Ok(())
    }

    /// After a disable that kept the zero point: whether the drive still
    /// knows it, and where the rod is. Homing is needed again when the drive
    /// restarted, cannot tell, or reports a position off the rail.
    async fn check_kept_home(&mut self) {
        self.kept_at = None;
        if !core::mem::take(&mut self.home_kept) {
            return;
        }
        match self.board.kept_position_mm().await {
            Ok(Some(mm)) if (-KEPT_BELOW_ZERO_MM..=self.limits.max_position_mm).contains(&mm) => self.kept_at = Some(mm),
            Ok(Some(mm)) => log::warn!("Rod at {:.1} mm, off the rail: homing again", mm),
            Ok(None) => log::info!("The drive did not keep the zero point: homing again"),
            Err(e) => log::warn!("Could not check the zero point ({:?}): homing again", e),
        }
        if self.kept_at.is_none() {
            crate::homing::lost();
        }
    }

    /// Switched off with the zero point kept: reports where the rod is, so a
    /// live view follows it being moved by hand, as smoothly as when it moves. Stops (homing is needed
    /// again) once the drive no longer knows the zero point.
    async fn follow_by_hand(&mut self) {
        if !self.channels.state_cmd.is_empty() {
            return;
        }
        let read = if self.updates.is_multiple_of(HAND_CHECK_UPDATES) {
            self.board.kept_position_mm().await
        } else {
            match self.board.feedback(false).await {
                Ok(Some((mm, _))) => Ok(Some(mm)),
                // No cheap read: wait for the next check
                Ok(None) => return,
                Err(e) => Err(e),
            }
        };
        match read {
            Ok(Some(mm)) => {
                self.commanded_mm = mm;
                self.publish_state();
            }
            Ok(None) => {
                log::info!("The drive lost the zero point while switched off: the next start homes");
                self.home_kept = false;
                crate::homing::lost();
            }
            Err(e) => {
                log::warn!("Could not read the switched-off drive ({:?}): the next start homes", e);
                self.home_kept = false;
                crate::homing::lost();
            }
        }
    }

    /// Moves slowly from `start_mm` to the shallow end, as after homing.
    fn start_after_home(&mut self, start_mm: f64) {
        self.post_home_floor = start_mm.min(0.0);
        self.input.control_interface = ControlInterface::Position;
        self.input.current_position[0] = start_mm;
        self.input.target_position[0] = self.limits.min_position_mm;
        self.input.current_velocity[0] = 0.0;
        self.input.current_acceleration[0] = 0.0;
        self.input.target_velocity[0] = 0.0;
        self.input.minimum_duration = None;
        self.input.max_velocity[0] = 5.0;
        self.ruckig.reset();
        // Plan anew from the start, not from where an earlier move had got to
        self.output.time = 0.0;

        self.transition(MotionState::PostHome);
    }

    /// Retry an unacknowledged disable before processing any more commands.
    async fn disable(&mut self) {
        if let Err(e) = self.board.disable().await {
            log::error!("Board disable failed: {:?}", e);
            self.disable_pending = true;
            crate::fault::raise(crate::fault::Fault::MotorUnresponsive);
        } else {
            self.keep_home = crate::homing::info().status == crate::homing::HomingStatus::Homed;
        }
        self.input.control_interface = ControlInterface::Position;
        self.target = None;
        self.transition(MotionState::Disabled);
    }

    fn stop(&mut self, reason: StopReason) {
        self.cancel_background();
        // A resumed move comes to rest at its target
        if let Some(target) = self.target.as_mut() {
            target.arrival_velocity = 0.0;
            target.min_duration = None;
        }
        self.input.target_velocity[0] = 0.0;
        // Switch to velocity control and target zero velocity. Ruckig handles
        // the jerk-limited deceleration trajectory — no manual math needed.
        self.input.control_interface = ControlInterface::Velocity;
        self.input.target_velocity[0] = 0.0;
        // Stopping always may brake as hard as the machine allows, also after
        // a gentler manual move
        self.input.max_acceleration[0] = self.max_acceleration();
        // Soft turns must not make stopping slower
        if let Some(target) = &self.target {
            self.input.max_jerk[0] = self.input.max_jerk[0].max(target.stop_jerk);
        }
        // Nor may a slow pattern: its jerk is so small that the rod would first
        // go on speeding up, and rest only seconds later
        let (velocity, acceleration) = (self.input.current_velocity[0].abs(), self.input.current_acceleration[0].abs());
        let firm = 4.0 * velocity / (STOP_SECS * STOP_SECS) + 4.0 * acceleration / STOP_SECS;
        self.input.max_jerk[0] = self.input.max_jerk[0].max(firm.min(self.limits.max_jerk_mm_s3));
        self.input.minimum_duration = None;
        self.output.time = 0.0;
        self.transition(MotionState::Stopping(reason));
    }

    fn finish_torque(&mut self) {
        self.input.control_interface = ControlInterface::Position;
        self.target = None;
        self.limit = None;
        self.cycle = None;
        self.transition(MotionState::Ready);
        self.respond(StateResponse::Completed);
    }

    async fn resume(&mut self) {
        // Switch back to position control and restore the instructed target.
        self.input.control_interface = ControlInterface::Position;
        self.sync_ruckig();
        self.apply_torque().await;
        if self.applied_torque.is_some() { self.transition(MotionState::Moving); }
    }

    /// Cancel any in-flight motion and transition to `Disabled`.
    ///
    /// Called when `board.tick()` reports a critical fault. Signals appropriate
    /// responses on the channels so callers aren't left waiting.
    fn enter_fault(&mut self) {
        match self.state {
            MotionState::Moving | MotionState::Paused => {
                self.channels.move_resp.signal(Err(Cancelled));
            }
            MotionState::Stopping(StopReason::Pause) => {
                self.channels.move_resp.signal(Err(Cancelled));
            }
            MotionState::Stopping(StopReason::Disable | StopReason::Home | StopReason::EndTorque) => {
                self.respond(StateResponse::Fault);
            }
            _ => {}
        }
        self.target = None;
        self.transition(MotionState::Disabled);
    }

    fn respond(&self, resp: StateResponse) {
        self.channels.state_resp.signal(resp);
    }

    /// A target position (mm), never deeper than the safety depth limit.
    fn fraction_to_mm(&self, fraction: f64) -> f64 {
        let mm = self.limits.min_position_mm
            + fraction * (self.limits.max_position_mm - self.limits.min_position_mm);
        mm.clamp(self.limits.min_position_mm, self.depth_cap_mm())
    }

    /// The deepest target allowed by the safety limits (mm).
    fn depth_cap_mm(&self) -> f64 {
        let depth = f64::from(safety::limits().depth).clamp(0.0, 1.0);
        self.limits.min_position_mm + depth * (self.limits.max_position_mm - self.limits.min_position_mm)
    }

    /// The highest velocity allowed by the safety limits (mm/s).
    fn speed_cap_mm_s(&self) -> f64 {
        let speed = f64::from(safety::limits().speed).clamp(0.0, 1.0);
        (speed * self.limits.max_velocity_mm_s).max(MIN_VELOCITY)
    }

    fn fraction_to_velocity(&self, fraction: f64) -> f64 {
        let mm_s = fraction * self.limits.max_velocity_mm_s;
        mm_s.clamp(MIN_VELOCITY, self.speed_cap_mm_s())
    }

    fn ramp_by_exponent(&self, value: f64, exponent: f64) -> f64 {
        let mut ramped = 1.0 - value;
        ramped = ramped.powf(exponent);
        ramped = 1.0 - ramped;
        return ramped.powf(1.0 / exponent);
    }

    /// Calculates minimum and maximum jerk values
    /// Minimum based on meeting the requested speed at least momentatirly along the full rail.
    /// Maximum value based on 12mm of jerk distance.
    /// Ramped by the squareroot of the input to allow fine granularity of low values.
    /// Only 95% of the maximum value is potentially used. This seems to make ruckig more stable.
    /// When velocity is slowing, previous jerk is used if it is greater then the new jerk to ensure time to slow down.
    fn fraction_to_jerk(&self, fraction: f64, speed: f64, keep_braking_jerk: bool) -> f64 {
        let speed_3 = 2.0 * speed.powf(3.0);
        let max_jerk = 0.95 * speed_3 / 12.0.powf(2.0);
        let rail_2 = (self.limits.max_position_mm - self.limits.min_position_mm).powf(2.0);
        let min_jerk = speed_3 / rail_2;
        let mm_s3 = self.ramp_by_exponent(fraction, 0.5) * max_jerk + min_jerk;
        if keep_braking_jerk && self.input.current_velocity[0].abs() > speed && self.input.max_jerk[0] > mm_s3 {
            return self.input.max_jerk[0];
        }
        mm_s3.clamp(1.0, self.limits.max_jerk_mm_s3)
    }

    /// Acceleration limit for a move: a fraction of the machine maximum, never
    /// below 1% of it (a degenerate Ruckig input otherwise).
    /// Also never above the safety acceleration limit.
    fn fraction_to_acceleration(&self, fraction: Option<f64>) -> f64 {
        let machine = self.limits.max_acceleration_mm_s2;
        let max = (f64::from(safety::limits().acceleration).clamp(0.01, 1.0) * machine).min(self.max_acceleration());
        fraction.map_or(max, |f| (f * machine).clamp(0.01 * machine, max))
    }

    /// Velocity to arrive at `position` with (mm/s): at most `speed`, and
    /// never so fast towards an end of the rail that the rod could not stop
    /// before it. Braking from velocity v takes v²/2a plus v·k, where k covers
    /// turning a full acceleration around at the jerk limit (a/j) and one
    /// control tick before the brake plan starts.
    fn arrival_velocity(&self, fractions_per_s: f64, position: f64, speed: f64, acceleration: f64, jerk: f64) -> f64 {
        let range = self.limits.max_position_mm - self.limits.min_position_mm;
        let velocity = (fractions_per_s * range).clamp(-speed, speed);
        let room = if velocity > 0.0 {
            self.depth_cap_mm() - position
        } else {
            position - self.limits.min_position_mm
        };
        let k = acceleration / jerk + self.update_interval_us as f64 / 1e6;
        let ak = acceleration * k;
        let stoppable = (ak * ak + 2.0 * acceleration * room.max(0.0)).sqrt() - ak;
        velocity.clamp(-stoppable, stoppable)
    }

    fn set_motion_target(&mut self, cmd: MotionCommand) {
        self.command = Some(cmd);
        self.target = Some(self.make_target(cmd));
        self.sync_ruckig();
    }

    /// Brings the Force of a stroke in progress to the setting step by step.
    /// Standing still, or while resistance is handled, it applies at once.
    async fn ease_force(&mut self) {
        let wanted = f64::from(tracking::settings().output_permille) / 1000.0;
        if self.force == wanted {
            return;
        }
        let handling = self.suspended() || self.blocked_direction.is_some();
        let command = self.command.filter(|c| c.torque.is_some());
        let (Some(command), MotionState::Moving, false) = (command, self.state, handling) else {
            self.force = wanted;
            // Less Force also applies to the resistance being handled
            if handling && let Some(target) = self.target.as_mut() && target.torque.is_some_and(|t| t > wanted) {
                target.torque = Some(wanted);
                if let Some(cycle) = self.cycle.as_mut() {
                    cycle.force = cycle.force.min(wanted);
                }
                self.apply_torque().await;
            }
            return;
        };
        if self.time_us < self.force_step_at {
            return;
        }
        self.force_step_at = self.time_us + tracking::FORCE_STEP_US;
        self.force = tracking::ease_force(self.force, wanted);
        self.change_torque_stroke(command).await;
    }

    /// New limits or a new target for the Torque stroke in progress. Where
    /// possible planned in the background (see [`Self::follow_target`]):
    /// planning here holds up the positions sent to the motor.
    async fn change_torque_stroke(&mut self, cmd: MotionCommand) {
        if background::available() && self.trajectory_runs() {
            self.command = Some(cmd);
            self.target = Some(self.make_target(cmd));
        } else {
            self.set_motion_target(cmd);
        }
        self.apply_torque().await;
    }

    /// A planned trajectory is being followed.
    fn trajectory_runs(&self) -> bool {
        (self.following || self.output.time > 0.0) && self.input.control_interface == ControlInterface::Position
    }

    /// Plans the Torque stroke again in the background when its target or
    /// limits changed. Called before this update's sample.
    fn follow_target(&mut self, target: &MotionTarget) {
        let input = &self.input;
        let moved = input.target_position[0] != target.position;
        if self.pending.is_some()
            || !self.trajectory_runs()
            || !(moved
                || input.max_velocity[0] != target.velocity
                || input.max_acceleration[0] > target.acceleration
                || input.max_jerk[0] > target.jerk)
        {
            return;
        }
        let (old_a, old_j) = (input.max_acceleration[0], input.max_jerk[0]);
        // Where the new plan takes over
        let Some((p, v, a)) = self.state_at_swap() else {
            if moved {
                self.sync_ruckig();
            }
            return;
        };
        // Lower limits need a longer way to stop. Too fast or too close to the
        // end for them, the stroke keeps the ones it has
        let speed = v.abs() + a * a / (2.0 * target.jerk);
        let ramp = target.acceleration / target.jerk;
        let way = speed * (a.abs() / target.jerk + ramp) + speed * speed / (2.0 * target.acceleration);
        let room = (target.position - p) * v.signum();
        let keep = target.needs_braking(v, a) || a.abs() > target.acceleration || way > room;
        if keep && !moved && input.max_velocity[0] == target.velocity {
            return;
        }
        let limits = if keep {
            (old_a.max(target.acceleration), old_j.max(target.jerk))
        } else {
            (target.acceleration, target.jerk)
        };
        if !self.request_background_plan(false, limits) && moved {
            self.sync_ruckig();
        }
    }

    fn make_target(&self, cmd: MotionCommand) -> MotionTarget {
        // Plan against the same ceiling that is written to the drive. During
        // recovery and its return probe, output can only decrease.
        let torque = cmd.torque.map(|requested| {
            let output = requested.clamp(0.0, self.force);
            if let Some(cycle) = &self.cycle {
                // A retry may use less, see `apply_torque`
                output.min(cycle.force)
            } else if self.recovery.is_some() || self.blocked_direction.is_some() {
                output.min(self.applied_torque.unwrap_or(0.0))
            } else {
                output
            }
        });
        let mut speed = self.fraction_to_velocity(cmd.speed);
        let mut acceleration = self.fraction_to_acceleration(cmd.acceleration);
        if let Some(output) = torque {
            let (v, a) = tracking::motion_caps(output);
            speed = speed.min(self.fraction_to_velocity(v));
            acceleration = acceleration.min((a * self.limits.max_acceleration_mm_s2).max(1.0));
        }
        let requested = self.fraction_to_mm(cmd.position);
        // Only Torque strokes turn early after the last attempt was blocked.
        let position = match (torque, self.limit) {
            (Some(_), Some(limit)) => limit.clamp(requested),
            _ => requested,
        };
        let mut jerk = match cmd.acceleration {
            Some(_) => (acceleration / EXPLICIT_ACCELERATION_RAMP_SECS).clamp(1.0, self.limits.max_jerk_mm_s3),
            None => self.fraction_to_jerk(cmd.jerk, speed, torque.is_none()),
        };
        if torque.is_some() {
            // At least 100 ms to reach the acceleration ceiling. Keep the
            // softer speed-dependent ramp at low speeds.
            jerk = jerk.min(acceleration * 10.0);
        }
        let stop_jerk = jerk;
        // Only for strokes that start from standstill: in the middle of one,
        // a softer plan would take the rod past a target that came closer.
        // Manual moves keep following the hand.
        if self.state == MotionState::Ready && cmd.acceleration.is_none() {
            jerk = (jerk * tuning::settings().jerk_factor()).max(1.0);
        }
        MotionTarget {
            stop_jerk,
            position,
            arrival_velocity: self.arrival_velocity(cmd.arrival_velocity, position, speed, acceleration, jerk),
            min_duration: cmd.min_duration.filter(|d| *d > 0.0),
            velocity: speed,
            jerk,
            explicit_acceleration: cmd.acceleration.is_some() || torque.is_some(),
            acceleration,
            torque,
            requested,
        }
    }

    /// Write the instructed target into ruckig's input parameters and reset
    /// the trajectory timer so ruckig replans.
    /// If slowing, set current velocity to maximum so that recalculation doesn't overshoot position
    /// This may cause some jerk, but is acceptable compared to the alternative over greatly overshooting the target.
    fn sync_ruckig(&mut self) {
        self.cancel_background();
        if let Some(target) = &self.target {
            // Undo a relaxed plan (see `background::relax`)
            self.input.control_interface = ControlInterface::Position;
            self.input.duration_discretization = DurationDiscretization::Discrete;
            self.input.target_position[0] = target.position;
            // Reducing output mid-stroke must not take away the braking
            // capability needed to stop at the current endpoint.
            let v = self.input.current_velocity[0];
            let a = self.input.current_acceleration[0];
            let braking = target.torque.is_some() && target.needs_braking(v, a);
            if !braking {
                self.input.max_jerk[0] = target.jerk;
                self.input.max_acceleration[0] = target.acceleration;
            }
            self.input.max_velocity[0] = target.velocity;
            self.input.target_velocity[0] = target.arrival_velocity;
            self.input.minimum_duration = target.min_duration;
            // Manual and Torque moves keep their real state: Ruckig brakes to the lower
            // speed within their acceleration limit, where this shortcut
            // would change velocity in a single tick
            if !target.explicit_acceleration && self.input.current_velocity[0].abs() > target.velocity {
                self.input.current_velocity[0] = target.velocity
                    * (self.input.current_velocity[0] / self.input.current_velocity[0].abs());
                self.input.current_acceleration[0] = 0.0;
            }
            let check_current = !target.explicit_acceleration;
            let _result = match self.ruckig.validate_input(&self.input, check_current, true) {
                Ok(result) => result,
                Err(error) => {
                    log::error!("{:?}", error);
                }
            };
            self.output.time = 0.0;
            self.ruckig.reset();
        }
    }

    async fn apply_torque(&mut self) {
        // A retry uses the retry force, never more than Force
        let fraction = self.target.and_then(|t| t.torque).map(|force| match self.cycle {
            Some(cycle) if cycle.phase == Phase::Retry => force.min(cycle.force) * cycle.scale,
            _ => force,
        }).unwrap_or(1.0);
        if self.applied_torque == Some(fraction) {
            return;
        }
        if let Err(e) = self.board.set_torque(fraction).await {
            log::error!("Board set_torque failed: {:?}", e);
            self.drive_fault(crate::fault::Fault::MotorUnresponsive).await;
        } else {
            self.applied_torque = Some(fraction);
        }
    }

    fn phase(&self) -> MotionPhase {
        if self.disable_pending {
            return MotionPhase::Stopping;
        }
        match self.state {
            MotionState::Disabled => MotionPhase::Disabled,
            MotionState::Enabled => MotionPhase::Enabled,
            MotionState::Ready => MotionPhase::Ready,
            MotionState::Moving => MotionPhase::Moving,
            MotionState::Stopping(_) => MotionPhase::Stopping,
            MotionState::Paused => MotionPhase::Paused,
            MotionState::PostHome => MotionPhase::Moving,
        }
    }

    fn mm_to_fraction(&self, mm: f64) -> f32 {
        let range = self.limits.max_position_mm - self.limits.min_position_mm;
        if range <= 0.0 {
            return 0.0;
        }
        ((mm - self.limits.min_position_mm) / range) as f32
    }

    fn velocity_to_fraction(&self, mm_s: f64) -> f32 {
        if self.limits.max_velocity_mm_s <= 0.0 {
            return 0.0;
        }
        (mm_s / self.limits.max_velocity_mm_s) as f32
    }

    fn acceleration_to_fraction(&self, mm_s2: f64) -> f32 {
        if self.limits.max_acceleration_mm_s2 <= 0.0 {
            return 0.0;
        }
        (mm_s2 / self.limits.max_acceleration_mm_s2) as f32
    }

    fn publish_state(&self) {
        let position_mm = self.commanded_mm.clamp(self.limits.min_position_mm, self.limits.max_position_mm);
        let (velocity_mm_s, acceleration_mm_s2) = match (&self.recovery, &self.cycle) {
            (Some(r), _) => (r.speed, r.acceleration_now),
            (None, Some(_)) => (0.0, 0.0),
            (None, None) => (self.output.new_velocity[0], self.output.new_acceleration[0]),
        };
        let torque = self.applied_torque.unwrap_or(0.0);

        self.channels
            .motion_state
            .update(crate::state::MotionState {
                phase: self.phase(),
                position: self.mm_to_fraction(position_mm),
                velocity: self.velocity_to_fraction(velocity_mm_s.abs()),
                acceleration: self.acceleration_to_fraction(acceleration_mm_s2.abs()),
                torque: torque as f32,
            });
    }

    fn publish_sample(&self) {
        let moving = matches!(
            self.state,
            MotionState::Moving | MotionState::PostHome | MotionState::Stopping(_)
        );
        let (velocity_mm_s, acceleration_mm_s2) = if let Some(recovery) = &self.recovery {
            (recovery.speed, recovery.acceleration_now)
        } else if self.cycle.is_some() {
            (0.0, 0.0)
        } else if moving {
            (self.output.new_velocity[0], self.output.new_acceleration[0])
        } else {
            (0.0, 0.0)
        };
        let target_mm = match self.state {
            MotionState::Moving | MotionState::PostHome | MotionState::Stopping(_) => {
                self.input.target_position[0]
            }
            _ => self.commanded_mm,
        };

        self.channels
            .motion_state
            .publish_sample(crate::state::MotionSample {
                timestamp_us: self.time_us,
                phase: self.phase(),
                position_mm: self.commanded_mm,
                velocity_mm_s,
                acceleration_mm_s2,
                target_mm: self.recovery.as_ref().map_or(target_mm, |r| r.goal),
                wall_us: embassy_time::Instant::now().as_micros(),
                busy_us: self.busy_us,
                feedback: self.feedback,
            });
    }

    fn transition(&mut self, new_state: MotionState) {
        if new_state != MotionState::Moving {
            self.cancel_background();
        }
        self.state = new_state;
        if new_state != MotionState::Paused && let Some(sample) = &mut self.feedback {
            sample.current_a = None;
        }
        // A motor switched off (or homed) may come back with its default torque
        if matches!(new_state, MotionState::Disabled | MotionState::PostHome) {
            self.follower.lose();
            self.applied_torque = None;
        }
        if matches!(new_state, MotionState::Disabled | MotionState::PostHome | MotionState::Ready) {
            self.target = None;
            self.feedback = None;
        }
        if matches!(new_state, MotionState::Disabled | MotionState::PostHome) {
            self.limit = None;
        }
        if new_state == MotionState::Disabled {
            self.held_move = None;
            self.recovery = None;
            self.cycle = None;
            self.blocked_direction = None;
            self.kept_at = None;
            self.home_kept = core::mem::take(&mut self.keep_home);
            if !self.home_kept {
                crate::homing::lost();
            }
        }
        self.publish_state();
        self.channels.motion_state.publish_phase(self.phase());
    }
}
