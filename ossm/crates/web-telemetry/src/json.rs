//! The JSON messages sent to clients.

use alloc::string::String;
use core::fmt::Write;

use ossm::fault::Fault;
use ossm::homing::{HomingInfo, HomingStatus};
use ossm::{MotionPhase, MotionSample, MotionState};
use pattern_engine::{EnginePhase, PatternState, pattern_list};

use modes::machine::{self, FaultCode, Machine, MachineStatus, features};

use crate::MachineInfo;

/// Version of the message format. Incremented on breaking changes.
pub const PROTOCOL_VERSION: u32 = 2;

/// What this firmware can do for WebSocket clients
const FEATURES: u16 =
    features::MACHINE | features::OPERATOR | features::MANUAL | features::TORQUE | features::PAIRING | features::TAKE_OVER
        | features::NAME;

/// The heap that `hello` takes, so it is not moved to twice as much while
/// it is written
pub const HELLO_CAPACITY: usize = 4096;

/// `paired`: for an app with a key of its own, whether it may take control
/// without asking.
pub fn hello(info: &MachineInfo, control: bool, machine: &Machine, paired: Option<bool>) -> String {
    let mut out = String::with_capacity(HELLO_CAPACITY);
    let _ = write!(
        out,
        r#"{{"type":"hello","protocol":{},"rateHz":{:.0},"minPosition":{:.1},"maxPosition":{:.1},"maxVelocity":{:.1},"maxAcceleration":{:.1},"control":{},"manual":true,"acceleration":true,"patterns":["#,
        PROTOCOL_VERSION,
        1.0 / info.update_interval_secs,
        info.min_position_mm,
        info.max_position_mm,
        info.max_velocity_mm_s,
        info.max_acceleration_mm_s2,
        control,
    );
    for (idx, pattern) in pattern_list().iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        let _ = write!(out, r#"{{"idx":{},"name":"#, idx);
        push_json_string(&mut out, pattern.name);
        out.push_str(r#","description":"#);
        push_json_string(&mut out, pattern.description);
        out.push('}');
    }
    let _ = write!(
        out,
        r#"],"device":{{"id":"{}","name":"{}"}},"session":"{:08x}","features":["#,
        machine.id(),
        machine.name(),
        machine.boot(),
    );
    for (idx, name) in features::names(FEATURES).enumerate() {
        let _ = write!(out, r#"{}"{}""#, if idx > 0 { "," } else { "" }, name);
    }
    out.push(']');
    if let Some(granted) = paired {
        let _ = write!(out, r#","app":{{"granted":{}}}"#, granted);
    }
    // The controlling client can change the control code (`code` message)
    if paired.is_none() && crate::control::code_changeable() {
        out.push_str(r#","codeChange":true"#);
    }
    // What runs, and whether it can be updated over the network (see `update`)
    if let Some(firmware) = crate::update::firmware() {
        out.push_str(r#","firmware":{"version":"#);
        push_json_string(&mut out, firmware.version);
        out.push_str(r#","variant":"#);
        push_json_string(&mut out, firmware.variant);
        match crate::update::updater() {
            Some(updater) => {
                let _ = write!(out, r#","update":true,"capacity":{}"#, updater.capacity);
            }
            None => out.push_str(r#","update":false"#),
        }
        let _ = write!(out, r#","rolledBack":{}}}"#, firmware.rolled_back);
    }
    // After a crash: the message and backtrace of the panic, see `status.lastReset`
    if let Some((message, backtrace)) = crate::diagnostics::last_reset().and_then(|last| last.panic) {
        out.push_str(r#","lastPanic":{"message":"#);
        push_json_string(&mut out, message);
        out.push_str(r#","backtrace":["#);
        for (idx, pc) in backtrace.iter().filter(|pc| **pc != 0).enumerate() {
            if idx > 0 {
                out.push(',');
            }
            let _ = write!(out, r#""0x{:08x}""#, pc);
        }
        out.push_str("]}");
    }
    out.push('}');
    out
}

/// Who answers, for apps that look for the machine (`GET /device`). No secrets:
/// everyone on the network can ask.
pub fn device<const N: usize>(machine: &Machine, version: &str, open: bool, out: &mut heapless::String<N>) {
    out.clear();
    let _ = write!(
        out,
        r#"{{"type":"device","id":"{}","name":"{}","protocol":{},"version":""#,
        machine.id(),
        machine.name(),
        PROTOCOL_VERSION,
    );
    push_escaped(out, version);
    let _ = write!(out, r#"","pairing":"{}"}}"#, if open { "open" } else { "closed" });
}

/// The machine got another name than `hello` said. A name has nothing to escape.
pub fn name<const N: usize>(name: &machine::DeviceName, out: &mut heapless::String<N>) {
    out.clear();
    let _ = write!(out, r#"{{"type":"name","name":"{}","own":{}}}"#, name, name.1.is_some());
}

/// `torque`: the motor's current torque limit (0..1)
pub fn motion<const N: usize>(sample: &MotionSample, torque: f32, out: &mut heapless::String<N>) {
    out.clear();
    let _ = write!(
        out,
        r#"{{"type":"motion","t":{},"phase":"{}","position":{:.2},"velocity":{:.1},"acceleration":{:.0},"target":{:.2},"torque":{:.2},"w":{},"busy":{}}}"#,
        sample.timestamp_us,
        motion_phase(sample.phase),
        sample.position_mm,
        sample.velocity_mm_s,
        sample.acceleration_mm_s2,
        sample.target_mm,
        torque,
        sample.wall_us,
        sample.busy_us,
    );
    if let Some(feedback) = sample.feedback {
        out.pop();
        let _ = write!(out, r#","measured":{:.2},"errorMm":{:.2},"resistance":{:.0},"recovering":{}"#,
            feedback.position_mm, feedback.error_mm, feedback.resistance * 100.0, feedback.recovering);
        if let Some(amps) = feedback.current_a {
            let _ = write!(out, r#","currentA":{:.3}"#, amps);
        }
        let _ = out.push('}');
    }
}

/// Machine status: motor, calibration (homing), faults, connections.
pub struct Status {
    pub motion: MotionState,
    pub homing: HomingInfo,
    pub fault: Option<Fault>,
    pub uptime_ms: u64,
    pub clients: u8,
    /// `free`, `you` or `other`
    pub control: &'static str,
}

/// The parts of [`Status`] that are sent as soon as they change
#[derive(Clone, Copy, PartialEq)]
pub struct StatusKey(MotionPhase, HomingInfo, Option<Fault>, u8, &'static str);

impl Status {
    pub fn key(&self) -> StatusKey {
        StatusKey(self.motion.phase, self.homing, self.fault, self.clients, self.control)
    }
}

pub fn status<const N: usize>(status: &Status, out: &mut heapless::String<N>) {
    out.clear();
    let homing = match status.homing.status {
        HomingStatus::NotHomed => "not_homed",
        HomingStatus::Homing => "homing",
        HomingStatus::Homed => "homed",
        HomingStatus::Failed => "failed",
    };
    // Not a failed homing: `homing` says that
    let fault = FaultCode::from_parts(status.fault, HomingStatus::NotHomed);
    let (quote, fault) = fault.map_or(("", "null"), |fault| ("\"", fault.name()));
    let _ = write!(
        out,
        r#"{{"type":"status","motor":"{}","homing":"{}","homingCount":{},"homingMs":{},"homingKept":{},"fault":{}{}{},"torque":{:.2},"uptime":{},"clients":{},"control":"{}"}}"#,
        motion_phase(status.motion.phase),
        homing,
        status.homing.count,
        status.homing.last_duration_ms,
        status.homing.kept,
        quote,
        fault,
        quote,
        status.motion.torque,
        status.uptime_ms / 1000,
        status.clients,
        status.control,
    );
    // Once homing measured the rail, its usable range replaces the one from `hello`
    if let Some((min, max)) = ossm::range::measured() {
        out.pop();
        let _ = write!(out, r#","minPosition":{:.1},"maxPosition":{:.1}}}"#, min, max);
    }
    if let Some((free, min)) = crate::diagnostics::heap() {
        out.pop();
        let _ = write!(out, r#","heapFree":{},"heapMin":{}}}"#, free, min);
    }
    if let Some((unused, size)) = crate::diagnostics::main_stack() {
        out.pop();
        let _ = write!(out, r#","mainStackUnused":{},"mainStackSize":{}}}"#, unused, size);
    }
    if let Some(packed) = crate::diagnostics::core1() {
        out.pop();
        let _ = write!(
            out,
            r#","core1":{{"stage":{},"motion":{},"ticks":{}}}}}"#,
            packed >> 28,
            (packed >> 24) & 0xF,
            packed & 0x00FF_FFFF
        );
    }
    if let Some((unused, size)) = crate::diagnostics::stack() {
        out.pop();
        let _ = write!(out, r#","stackUnused":{},"stackSize":{}}}"#, unused, size);
    }
    // Why the previous run ended, e.g. after a crash
    if let Some(last) = crate::diagnostics::last_reset() {
        out.pop();
        let _ = write!(out, r#","lastReset":{{"reason":"{}""#, last.reason);
        if let Some(uptime) = last.uptime_secs {
            let _ = write!(out, r#","uptime":{}"#, uptime);
        }
        if let Some(heap_min) = last.heap_min {
            let _ = write!(out, r#","heapMin":{}"#, heap_min);
        }
        let _ = out.push_str("}}");
    }
}

/// What the machine is doing and who operates it, see `docs/device-link.md`.
/// `boot`: of this start of the machine; `seq` counts up within the
/// connection; `you`: the operator is the client this goes to.
pub fn machine<const N: usize>(status: &MachineStatus, boot: u32, seq: u32, you: bool, out: &mut heapless::String<N>) {
    out.clear();
    let _ = write!(
        out,
        r#"{{"type":"machine","session":"{:08x}","seq":{},"state":"{}","moving":{},"homed":{},"fault":"#,
        boot, seq, status.state.name(), status.moving, status.homed,
    );
    let _ = match status.fault {
        Some(fault) => write!(out, r#""{}""#, fault.name()),
        None => write!(out, "null"),
    };
    let _ = write!(
        out,
        r#","operator":"{}","you":{},"pattern":{}}}"#,
        machine::operator_name(status.operator), you, status.pattern,
    );
}

/// An error, with the name of the result as `code`.
pub fn error<const N: usize>(message: &str, code: machine::CommandResult, out: &mut heapless::String<N>) {
    out.clear();
    let _ = write!(out, r#"{{"type":"error","message":"{}","code":"{}"}}"#, message, code.name());
}

/// The safety limits in force, fractions of the machine's maxima
pub fn limits<const N: usize>(limits: &ossm::safety::SafetyLimits, out: &mut heapless::String<N>) {
    out.clear();
    let _ = write!(
        out,
        r#"{{"type":"limits","speed":{:.3},"depth":{:.3},"stroke":{:.3},"acceleration":{:.3}}}"#,
        limits.speed, limits.depth, limits.stroke, limits.acceleration,
    );
}

pub fn state<const N: usize>(phase: EnginePhase, state: &PatternState, out: &mut heapless::String<N>) {
    out.clear();
    let (engine, pattern) = match phase {
        EnginePhase::Idle => ("idle", None),
        EnginePhase::Homing => ("homing", None),
        EnginePhase::Ready => ("ready", None),
        EnginePhase::Playing(idx) => ("playing", Some(idx)),
        EnginePhase::Paused(idx) => ("paused", Some(idx)),
        EnginePhase::Manual => ("manual", None),
    };
    let _ = write!(out, r#"{{"type":"state","engine":"{}","pattern":"#, engine);
    let _ = match pattern {
        Some(idx) => write!(out, "{}", idx),
        None => write!(out, "null"),
    };
    // The pattern last played, or restored after a restart: what to show while idle
    let _ = write!(out, r#","last":{}"#, crate::persist::last_pattern());
    let _ = write!(
        out,
        r#","depth":{:.3},"stroke":{:.3},"speed":{:.3},"sensation":{:.3}}}"#,
        state.depth, state.stroke, state.speed, state.sensation,
    );
    out.pop();
    tracking(&ossm::tracking::settings(), &ossm::tracking::status(), out);
    let _ = out.push('}');
}

/// Preset `slot`: its pattern, settings and Torque settings, or `"empty":true`.
/// The Torque fields are named as in the `tracking` message.
pub fn preset<const N: usize>(slot: usize, preset: &Option<crate::presets::Snapshot>, out: &mut heapless::String<N>) {
    out.clear();
    let Some(p) = preset else {
        let _ = write!(out, r#"{{"type":"preset","slot":{},"empty":true}}"#, slot);
        return;
    };
    let t = &p.tracking;
    let _ = write!(
        out,
        r#"{{"type":"preset","slot":{},"pattern":{},"depth":{:.3},"stroke":{:.3},"speed":{:.3},"sensation":{:.3},"torque":{},"tracking":{{"output":{},"accel":{},"error":{},"give":{},"hold":{},"attempts":{},"gspeed":{},"rspeed":{},"rforce":"{}","after":"{}","creep":{},"detect":{}}}}}"#,
        slot, p.pattern, p.depth, p.stroke, p.speed, p.sensation, p.torque,
        ossm::tracking::output_to_force(t.output_permille), t.acceleration_mm_s2, t.error_mm, t.give_mm, t.hold_ms, t.attempts,
        t.give_speed_mm_s, t.retry_speed_mm_s, t.retry_force.name(), t.after.name(), t.creep_mm, t.detect_ms,
    );
}

/// Motor tuning: the settings, and what the machine made of them.
/// `rates` is empty when the update rate is fixed, and `own` (the drive's own
/// gains) and `now` are `null` when there are none to tune.
pub fn tuning<const N: usize>(
    s: &ossm::tuning::Settings,
    status: &ossm::tuning::Status,
    saved: Option<ossm::tuning::Settings>,
    out: &mut heapless::String<N>,
) {
    out.clear();
    let ff = s.feedforward_pct.map_or(-1, i16::from);
    let _ = write!(
        out,
        r#"{{"type":"tuning","rate":{},"soft":{},"accel":{},"ff":{},"speedP":{},"speedI":{},"positionP":{},"rates":["#,
        s.rate_hz, s.softness_pct, s.acceleration, ff, s.speed_p_pct, s.speed_i_pct, s.position_p_pct,
    );
    if status.rate_supported {
        for (idx, rate) in ossm::tuning::RATES_HZ.iter().enumerate() {
            let _ = write!(out, "{}{}", if idx > 0 { "," } else { "" }, rate);
        }
    }
    let _ = write!(
        out,
        r#"],"rateNow":{},"tooFast":{},"ramp":{},"failed":{},"reply":"{}","stored":"{}""#,
        status.rate_hz, status.too_fast, status.ramp, status.failed, status.reply.name(),
        match saved {
            None => "none",
            Some(saved) if saved == *s => "same",
            Some(_) => "other",
        },
    );
    for (name, gains) in [("own", status.own), ("now", status.now)] {
        let _ = match gains {
            Some(g) => write!(out, r#","{}":[{},{},{}]"#, name, g.speed_p, g.speed_i, g.position_p),
            None => write!(out, r#","{}":null"#, name),
        };
    }
    let _ = out.push('}');
}

/// Torque settings and where it is in handling resistance. `speed` and
/// `stall` repeat `rspeed` and `detect` for older clients.
fn tracking<const N: usize>(cfg: &ossm::tracking::Settings, status: &ossm::tracking::Status, out: &mut heapless::String<N>) {
    let _ = write!(out,
        r#","tracking":{{"on":{},"output":{},"speed":{},"accel":{},"error":{},"stall":{},"give":{},"hold":{},"attempts":{},"gspeed":{},"rspeed":{},"rforce":"{}","after":"{}","creep":{},"detect":{},"phase":"{}","attempt":{},"limit":"#,
        ossm::tracking::enabled(), ossm::tracking::output_to_force(cfg.output_permille), cfg.retry_speed_mm_s, cfg.acceleration_mm_s2, cfg.error_mm, cfg.detect_ms,
        cfg.give_mm, cfg.hold_ms, cfg.attempts, cfg.give_speed_mm_s, cfg.retry_speed_mm_s,
        cfg.retry_force.name(), cfg.after.name(), cfg.creep_mm, cfg.detect_ms,
        status.phase.name(), status.attempt);
    let _ = match status.limit_mm {
        Some(mm) => write!(out, "{:.1}}}", mm),
        None => write!(out, "null}}"),
    };
}

#[cfg(test)]
mod tuning_tests {
    use ossm::tuning::{Gains, Settings, Status};

    #[test]
    fn tuning_fits_in_a_message() {
        let settings = Settings { feedforward_pct: Some(98), softness_pct: 100, speed_i_pct: 400, ..Settings::NEUTRAL };
        let gains = Some(Gains { speed_p: 10_000, speed_i: 2_000, position_p: 30_000 });
        let status = Status { rate_supported: true, rate_hz: 200, ramp: 60_098, own: gains, now: gains, ..Status::default() };
        let mut out: heapless::String<448> = heapless::String::new();
        super::tuning(&settings, &status, Some(Settings::DEFAULT), &mut out);
        assert_eq!(
            out.as_str(),
            concat!(
                r#"{"type":"tuning","rate":100,"soft":100,"accel":50000,"ff":98,"speedP":100,"speedI":400,"positionP":100,"#,
                r#""rates":[100,200],"rateNow":200,"tooFast":false,"ramp":60098,"failed":false,"reply":"unknown","stored":"other","#,
                r#""own":[10000,2000,30000],"now":[10000,2000,30000]}"#
            )
        );
        super::tuning(&Settings::DEFAULT, &Status::default(), None, &mut out);
        assert!(out.ends_with(r#""own":null,"now":null}"#) && out.contains(r#""ff":-1"#) && out.contains(r#""rates":[]"#));
    }
}

#[cfg(test)]
mod preset_tests {
    use crate::presets::Snapshot;
    use ossm::tracking::{After, RetryForce, Settings};
    use pattern_engine::PatternState;

    #[test]
    fn presets_fit_in_a_message() {
        let mut out: heapless::String<448> = heapless::String::new();
        super::preset(5, &None, &mut out);
        assert_eq!(out.as_str(), r#"{"type":"preset","slot":5,"empty":true}"#);
        let tracking = Settings { retry_force: RetryForce::Softer, after: After::Reverse, hold_ms: 5000, detect_ms: 1000, ..Settings::DEFAULT };
        let state = PatternState { depth: 1.0, stroke: 1.0, speed: 1.0, sensation: -1.0 };
        super::preset(5, &Some(Snapshot::new(14, &state, true, tracking)), &mut out);
        assert!(out.ends_with(r#""creep":0,"detect":1000}}"#), "{out}");
        assert!(out.starts_with(r#"{"type":"preset","slot":5,"pattern":14,"depth":1.000,"stroke":1.000,"speed":1.000,"sensation":-1.000,"torque":true,"tracking":{"output":100,"#), "{out}");
        assert!(out.len() < 400, "{}", out.len());
    }
}

#[cfg(test)]
mod tracking_tests {
    use ossm::tracking::{After, Phase, RetryForce, Settings, Status};

    #[test]
    fn state_reports_settings_and_phase_within_the_message_size() {
        let cfg = Settings { retry_force: RetryForce::Softer, after: After::Reverse, ..Settings::DEFAULT };
        let status = Status { phase: Phase::Retry, attempt: 2, limit_mm: Some(123.4) };
        let mut out: heapless::String<448> = heapless::String::new();
        out.push_str(r#"{"type":"state","engine":"playing","pattern":15,"depth":1.000,"stroke":1.000,"speed":1.000,"sensation":-1.000"#).unwrap();
        super::tracking(&cfg, &status, &mut out);
        out.push('}').unwrap();
        assert_eq!(&out[out.find(",\"tracking\"").unwrap()..],
            r#","tracking":{"on":false,"output":100,"speed":25,"accel":100,"error":6,"stall":300,"give":12,"hold":1000,"attempts":3,"gspeed":60,"rspeed":25,"rforce":"softer","after":"reverse","creep":0,"detect":300,"phase":"retry","attempt":2,"limit":123.4}}"#);
        // Room left for the largest values
        assert!(out.len() < 400, "{}", out.len());
        out.clear();
        super::tracking(&cfg, &Status::default(), &mut out);
        assert!(out.ends_with(r#""phase":"push","attempt":0,"limit":null}"#), "{out}");
    }
}

fn motion_phase(phase: MotionPhase) -> &'static str {
    match phase {
        MotionPhase::Disabled => "disabled",
        MotionPhase::Enabled => "enabled",
        MotionPhase::Ready => "ready",
        MotionPhase::Moving => "moving",
        MotionPhase::Stopping => "stopping",
        MotionPhase::Paused => "paused",
    }
}

fn push_json_string(out: &mut String, value: &str) {
    out.push('"');
    for c in value.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

/// Appends `text` as the inside of a JSON string.
pub fn push_escaped<const N: usize>(out: &mut heapless::String<N>, text: &str) {
    for c in text.chars() {
        // Cut off silently when full, like the other messages
        let _ = match c {
            '"' => out.push_str("\\\"").is_ok(),
            '\\' => out.push_str("\\\\").is_ok(),
            '\n' => out.push_str("\\n").is_ok(),
            c if (c as u32) < 0x20 => write!(out, "\\u{:04x}", c as u32).is_ok(),
            c => out.push(c).is_ok(),
        };
    }
}

#[cfg(test)]
mod escape_tests {
    #[test]
    fn escapes_quotes_backslashes_and_control_characters() {
        let mut out: heapless::String<64> = heapless::String::new();
        super::push_escaped(&mut out, "a\"b\\c\nd\te");
        assert_eq!(out.as_str(), r#"a\"b\\c\nd\u0009e"#);
    }
}

/// Against the shared examples of the contract, `docs/device-link/messages.json`.
#[cfg(test)]
mod device_link_tests {
    use std::string::String;
    use std::vec::Vec;

    use modes::machine::{App, Client, CommandResult, FaultCode, Machine, MachineState, MachineStatus};
    use ossm::fault::Fault;
    use ossm::homing::HomingStatus;

    /// The examples without the white space between values: as they are sent.
    fn examples() -> String {
        let mut in_string = false;
        include_str!("../../../../docs/device-link/messages.json")
            .chars()
            .filter(|c| {
                in_string ^= *c == '"';
                in_string || !c.is_whitespace()
            })
            .collect()
    }

    /// Every flat example that starts like this.
    fn flat<'a>(examples: &'a str, start: &str) -> Vec<&'a str> {
        examples.match_indices(start).map(|(at, _)| &examples[at..=at + examples[at..].find('}').unwrap()]).collect()
    }

    /// Every value the machine can put in the message.
    fn statuses() -> Vec<MachineStatus> {
        let web = |app| Some(Client::Web { id: 0, app });
        let operators = [None, Some(Client::M5([0; 6])), Some(Client::Ble), web(App::Viewer), web(App::Ost), web(App::Other)];
        let faults = [Fault::MotorUnresponsive, Fault::MotorPowerCycle, Fault::BoardSetup, Fault::Tracking]
            .map(|fault| FaultCode::from_parts(Some(fault), HomingStatus::NotHomed));
        let homing_failed = FaultCode::from_parts(None, HomingStatus::Failed);
        let states = [MachineState::Ready, MachineState::Homing, MachineState::Active, MachineState::Paused, MachineState::Fault];
        let mut all = Vec::new();
        for state in states {
            for fault in faults.into_iter().chain([homing_failed, None]) {
                for operator in operators {
                    for bits in 0..4 {
                        for pattern in [0, 7, 255] {
                            all.push(MachineStatus { state, moving: bits & 1 != 0, homed: bits & 2 != 0, fault, operator, pattern });
                        }
                    }
                }
            }
        }
        all
    }

    #[test]
    fn the_shared_example_messages() {
        let examples = examples();
        let mut found = 0;
        for example in flat(&examples, r#"{"type":"machine""#) {
            // An operator of a later version is not one of ours
            if example.contains(r#""operator":"watch""#) {
                continue;
            }
            let seq = if example.contains(r#""seq":41"#) { 41 } else { 1 };
            let ours = statuses().iter().any(|status| {
                [false, true].into_iter().any(|you| {
                    let mut out: heapless::String<448> = heapless::String::new();
                    super::machine(status, 0x9f3c_21a7, seq, you, &mut out);
                    out == example
                })
            });
            assert!(ours, "{example}");
            found += 1;
        }
        assert!(found >= 7, "{found}");
    }

    #[test]
    fn the_example_of_the_contract_byte_for_byte() {
        let status = MachineStatus {
            state: MachineState::Active,
            moving: true,
            homed: true,
            fault: None,
            operator: Some(Client::Web { id: 2, app: App::Ost }),
            pattern: 7,
        };
        let mut out: heapless::String<448> = heapless::String::new();
        super::machine(&status, 0x9f3c_21a7, 41, true, &mut out);
        assert_eq!(
            out.as_str(),
            r#"{"type":"machine","session":"9f3c21a7","seq":41,"state":"active","moving":true,"homed":true,"fault":null,"operator":"ost","you":true,"pattern":7}"#
        );
        // Leading zeros stay
        super::machine(&status, 0x2a, 1, true, &mut out);
        assert!(out.contains(r#""session":"0000002a""#));
    }

    #[test]
    fn the_largest_messages_fit() {
        for status in statuses() {
            let mut out: heapless::String<448> = heapless::String::new();
            super::machine(&status, u32::MAX, u32::MAX, false, &mut out);
            assert!(out.ends_with('}') && out.len() < 224, "{out}");
        }
        for code in [
            CommandResult::Rejected, CommandResult::Invalid, CommandResult::Unsupported, CommandResult::Fault,
            CommandResult::NotInControl, CommandResult::StaleSession, CommandResult::NotPaired,
        ] {
            for message in ["not in control", "unknown message", "unknown pattern", "command rejected"] {
                let mut out: heapless::String<96> = heapless::String::new();
                super::error(message, code, &mut out);
                assert!(out.ends_with("\"}"), "{out}");
            }
        }
    }

    #[test]
    fn hello_tells_which_machine_this_is() {
        let info = crate::MachineInfo {
            min_position_mm: 10.0,
            max_position_mm: 190.0,
            max_velocity_mm_s: 600.0,
            max_acceleration_mm_s2: 20000.0,
            update_interval_secs: 0.01,
        };
        let machine = Machine::new();
        machine.identify([0x24, 0x58, 0x7c, 0x7c, 0x42, 0xab], 0x9f3c_21a7);
        let hello = super::hello(&info, true, &machine, None);
        let examples = examples();
        // Up to the patterns, and what follows them
        let start = examples.find(r#"{"type":"hello""#).unwrap();
        let end = start + examples[start..].find('[').unwrap();
        assert!(hello.starts_with(&examples[start..end]), "{hello}");
        let device = &examples[examples.find(r#","device":"#).unwrap()..];
        // Features are only added
        let device = &device[..device.find(']').unwrap()];
        assert!(device.starts_with(r#","device":{"id":"24587c7c42ab","name":"OSSM 42AB"},"session":"9f3c21a7","features":["machine","#));
        assert!(hello.contains(device), "{hello}");
        // An app with its own key, and one that may control
        for (paired, text) in [(false, r#","app":{"granted":false}"#), (true, r#","app":{"granted":true}"#)] {
            let hello = super::hello(&info, true, &machine, Some(paired));
            assert!(hello.contains(text) && !hello.contains("codeChange"), "{hello}");
        }
        let mut out: heapless::String<224> = heapless::String::new();
        super::device(&machine, "2.5.0-test.17", false, &mut out);
        assert_eq!(out.as_str(), r#"{"type":"device","id":"24587c7c42ab","name":"OSSM 42AB","protocol":2,"version":"2.5.0-test.17","pairing":"closed"}"#);
        // With room for the firmware, the last panic and the tag
        assert!(hello.len() + 600 < super::HELLO_CAPACITY, "{}", hello.len());
    }

    #[test]
    fn the_shared_example_errors() {
        let examples = examples();
        let errors = flat(&examples, r#"{"type":"error""#);
        assert!(errors.len() >= 4);
        for expected in errors {
            let ours = [
                ("not in control", CommandResult::NotInControl),
                ("unknown message", CommandResult::Unsupported),
                ("unknown pattern", CommandResult::Invalid),
                ("command rejected", CommandResult::Rejected),
            ];
            assert!(
                ours.into_iter().any(|(message, code)| {
                    let mut out: heapless::String<96> = heapless::String::new();
                    super::error(message, code, &mut out);
                    out == expected
                }),
                "{expected}"
            );
        }
    }
}
