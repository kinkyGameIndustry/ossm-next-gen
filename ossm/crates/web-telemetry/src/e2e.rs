//! The whole server over a virtual network cable, with clients that do what
//! an app does. `the_server_on_a_real_port` puts it on a TCP port of this
//! computer, for OSSM Streaming Tools and other real clients.

use std::boxed::Box;
use std::cell::RefCell;
use std::collections::VecDeque;
use std::future::Future;
use std::io::{Read as _, Write as _};
use std::pin::{Pin, pin};
use std::rc::Rc;
use std::string::{String, ToString};
use std::sync::Mutex as StdMutex;
use std::sync::atomic::Ordering;
use std::task::{Context, Poll, Waker};
use std::vec::Vec;
use std::{format, println, vec};

use embassy_net::tcp::TcpSocket;
use embassy_net::{Config, Ipv4Address, Ipv4Cidr, Runner, Stack, StackResources, StaticConfigV4};
use embassy_net_driver::{Capabilities, Driver, HardwareAddress, LinkState, RxToken, TxToken};
use embassy_time::{Duration, Instant, MockDriver, Ticker, Timer, with_timeout};
use modes::access::{PairedApp, Outcome};
use modes::machine;
use modes::{Modes, OssmMode, RemoteId, Scope, SupervisorCell, patterns};
use ossm::{MechanicalConfig, MotionChannels, MotionLimits};
use p256::elliptic_curve::sec1::ToEncodedPoint;
use p256::{EncodedPoint, PublicKey, SecretKey, ecdh::diffie_hellman, elliptic_curve::sec1::FromEncodedPoint};
use pattern_engine::PatternEngine;
use sha2::{Digest, Sha256};

use crate::control::string_field;
use crate::secure::{self, AccessKey, Cipher, decode_base64, push_base64};
use crate::{MachineInfo, Security, Storage, persist, server};

const KEY: AccessKey = [7; 32];
const DEVICE: [u8; 6] = [0x24, 0x58, 0x7c, 0x7c, 0x42, 0xab];
const SERVER: Ipv4Address = Ipv4Address::new(192, 168, 1, 42);
const APP: &str = "1122334455667788";

// ---- The cable ----

type Queue = Rc<RefCell<VecDeque<Vec<u8>>>>;

struct Port {
    mac: u8,
    from: Queue,
    to: Queue,
}

struct Frame(Vec<u8>);

impl RxToken for Frame {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(mut self, f: F) -> R {
        f(&mut self.0)
    }
}

struct Send<'a>(&'a Queue);

impl TxToken for Send<'_> {
    fn consume<R, F: FnOnce(&mut [u8]) -> R>(self, len: usize, f: F) -> R {
        let mut frame = vec![0; len];
        let result = f(&mut frame);
        self.0.borrow_mut().push_back(frame);
        result
    }
}

impl Driver for Port {
    type RxToken<'a> = Frame;
    type TxToken<'a> = Send<'a>;

    fn receive(&mut self, _: &mut Context) -> Option<(Frame, Send<'_>)> {
        let frame = self.from.borrow_mut().pop_front()?;
        Some((Frame(frame), Send(&self.to)))
    }
    fn transmit(&mut self, _: &mut Context) -> Option<Send<'_>> {
        Some(Send(&self.to))
    }
    fn link_state(&mut self, _: &mut Context) -> LinkState {
        LinkState::Up
    }
    fn capabilities(&self) -> Capabilities {
        let mut capabilities = Capabilities::default();
        capabilities.max_transmission_unit = 1514;
        capabilities
    }
    fn hardware_address(&self) -> HardwareAddress {
        HardwareAddress::Ethernet([2, 0, 0, 0, 0, self.mac])
    }
}

fn stack(port: Port, last: u8) -> (Stack<'static>, Runner<'static, Port>) {
    let config = Config::ipv4_static(StaticConfigV4 {
        address: Ipv4Cidr::new(Ipv4Address::new(192, 168, 1, last), 24),
        gateway: None,
        dns_servers: Default::default(),
    });
    embassy_net::new(port, config, Box::leak(Box::new(StackResources::<16>::new())), u64::from(last))
}

fn random(out: &mut [u8]) {
    std::fs::File::open("/dev/urandom").unwrap().read_exact(out).unwrap();
}

/// What was stored last
static STORED: StdMutex<Vec<PairedApp>> = StdMutex::new(Vec::new());

fn save_apps(apps: &[PairedApp]) -> Result<(), &'static str> {
    *STORED.lock().unwrap() = apps.to_vec();
    Ok(())
}

/// Runs the machine and its server, until `scenario` ends. `pace`: called
/// every round, says how far the clock goes.
fn with_server<F, Fut>(apps: &[PairedApp], mut pace: impl FnMut() -> Duration, scenario: F)
where
    F: FnOnce(Stack<'static>) -> Fut,
    Fut: Future<Output = ()>,
{
    let _guard = crate::control::ONE_CONTROLLER.lock().unwrap_or_else(|e| e.into_inner());
    let shared = machine::shared();
    shared.identify(DEVICE, 0x9f3c_21a7);
    crate::control::init(Some(*b"123456"), Some(|_| Ok(())));
    shared.access.restore(apps);
    shared.access.start();
    shared.access.set_remotes(1);
    persist::init(Storage { save_apps: Some(save_apps), ..Storage::NONE });

    let (receiver, observer, motion) = Box::leak(Box::new(MotionChannels::new())).split();
    let (runner, _, sender) = Box::leak(Box::new(PatternEngine::new())).split();
    let board = sim_board::SimBoard::new(sim_motor::SimMotor::new(), Box::leak(Box::new(MechanicalConfig::default())));
    let limits = MotionLimits::default();
    let info = MachineInfo::new(&limits, 0.01);
    let mut controller = receiver.into_controller(board, limits, 0.01);
    let modes = Modes::new().mode(OssmMode::Patterns, patterns).start_in(OssmMode::Patterns);
    let (supervisor, remotes) = Box::leak(Box::new(SupervisorCell::new())).init(modes, sender);
    let scope = Scope::new().sends::<modes::PatternInput>().switches_modes();
    let remote: &'static crate::WebRemote = Box::leak(Box::new(remotes.handle(RemoteId::Web, scope)));

    let (one, two) = (Queue::default(), Queue::default());
    let (server, mut server_net) = stack(Port { mac: 1, from: one.clone(), to: two.clone() }, 42);
    let (client, mut client_net) = stack(Port { mac: 2, from: two, to: one }, 2);
    let security = Security { key: KEY, control_code: Some(*b"123456"), random, change_code: Some(|_| Ok(())) };
    let mut all: Vec<Pin<Box<dyn Future<Output = ()>>>> = vec![
        Box::pin(async move { server_net.run().await }),
        Box::pin(async move { client_net.run().await }),
        Box::pin(async move { supervisor.run(motion, runner).await; }),
        Box::pin(persist::run(observer.clone(), remote)),
        Box::pin(async move {
            let mut tick = Ticker::every(Duration::from_millis(10));
            loop {
                controller.update().await.unwrap();
                tick.next().await;
            }
        }),
    ];
    for id in 0..crate::CONNECTIONS {
        all.push(Box::pin(server::serve(id, server, observer.clone(), remote, info, security)));
    }
    let mut scenario = pin!(scenario(client));
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        for task in &mut all {
            assert!(task.as_mut().poll(&mut cx).is_pending());
        }
        if scenario.as_mut().poll(&mut cx).is_ready() {
            break;
        }
        MockDriver::get().advance(pace());
    }
    // The connections did not end: nothing of them for the next test
    server::CLIENTS.store(0, Ordering::Relaxed);
    if let Some(id) = crate::control::controller() {
        crate::control::release(id);
    }
    while let Some(client) = shared.operator() {
        shared.release(client);
    }
}

/// As fast as it goes, but not for ever.
fn virtual_time() -> impl FnMut() -> Duration {
    let mut left = 600_000;
    move || {
        left -= 1;
        assert!(left > 0, "the scenario hangs");
        Duration::from_millis(1)
    }
}

// ---- A client ----

struct Web {
    socket: TcpSocket<'static>,
    ciphers: Option<(Cipher, Cipher)>,
}

impl Web {
    async fn tcp(stack: Stack<'static>) -> TcpSocket<'static> {
        let mut socket = TcpSocket::new(stack, vec![0; 8192].leak(), vec![0; 4096].leak());
        socket.connect((SERVER, 80)).await.unwrap();
        socket
    }

    async fn get(stack: Stack<'static>, path: &str) -> String {
        let mut socket = Self::tcp(stack).await;
        socket.write(format!("GET {path} HTTP/1.1\r\nHost: ossm.local\r\n\r\n").as_bytes()).await.unwrap();
        let mut answer = Vec::new();
        let mut part = [0; 512];
        while let Ok(count @ 1..) = socket.read(&mut part).await {
            answer.extend_from_slice(&part[..count]);
        }
        String::from_utf8(answer).unwrap()
    }

    /// Up to and with the server's part of the handshake: its salt.
    async fn open(stack: Stack<'static>) -> (Self, [u8; 16]) {
        let mut web = Self { socket: Self::tcp(stack).await, ciphers: None };
        let request = "GET /ws HTTP/1.1\r\nUpgrade: websocket\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n";
        web.socket.write(request.as_bytes()).await.unwrap();
        let mut head = Vec::new();
        while !head.ends_with(b"\r\n\r\n") {
            let mut byte = [0];
            assert_eq!(web.socket.read(&mut byte).await.unwrap(), 1);
            head.push(byte[0]);
        }
        assert!(head.starts_with(b"HTTP/1.1 101"), "{}", String::from_utf8_lossy(&head));
        let first = web.text().await;
        assert_eq!(string_field(&first, "type"), Some("handshake"));
        let salt = decode_base64(string_field(&first, "salt")).unwrap();
        (web, salt)
    }

    /// Connected, with the shared key or that of an app. `Err`: what the
    /// server says instead.
    async fn connect(stack: Stack<'static>, key: &AccessKey, client: Option<&str>) -> Result<(Self, String), String> {
        let (mut web, server_salt) = Self::open(stack).await;
        let mut salt = [0; 16];
        random(&mut salt);
        let client = client.map_or(String::new(), |app| format!(r#","client":"{app}""#));
        let text = format!(
            r#"{{"type":"handshake","salt":"{}","proof":"{}"{client}}}"#,
            base64(&salt),
            base64(&secure::client_proof(key, &server_salt, &salt)),
        );
        web.send_frame(1, text.as_bytes()).await;
        web.ciphers = Some(secure::client_ciphers(key, &server_salt, &salt));
        match web.frame().await {
            (2, hello) => Ok((web, String::from_utf8(hello).unwrap())),
            (_, refusal) => {
                web.ciphers = None;
                assert_eq!(web.frame().await, (8, 4001u16.to_be_bytes().to_vec()));
                Err(String::from_utf8(refusal).unwrap())
            }
        }
    }

    async fn send_frame(&mut self, opcode: u8, payload: &[u8]) {
        let mut frame = vec![0x80 | opcode];
        match payload.len() {
            len @ ..126 => frame.push(0x80 | len as u8),
            len => {
                frame.push(0x80 | 126);
                frame.extend_from_slice(&(len as u16).to_be_bytes());
            }
        }
        let mask = [9, 8, 7, 6];
        frame.extend_from_slice(&mask);
        frame.extend(payload.iter().enumerate().map(|(i, byte)| byte ^ mask[i % 4]));
        let mut rest = frame.as_slice();
        while !rest.is_empty() {
            let count = self.socket.write(rest).await.unwrap();
            rest = &rest[count..];
        }
    }

    async fn exact(&mut self, count: usize) -> Option<Vec<u8>> {
        let mut out = vec![0; count];
        let mut at = 0;
        while at < count {
            at += self.socket.read(&mut out[at..]).await.ok().filter(|count| *count > 0)?;
        }
        Some(out)
    }

    /// The next frame, decrypted. Opcode 0 when the connection is gone.
    async fn frame(&mut self) -> (u8, Vec<u8>) {
        let Some(head) = self.exact(2).await else { return (0, Vec::new()) };
        let mut len = usize::from(head[1]);
        if len == 126 {
            let ext = self.exact(2).await.unwrap();
            len = usize::from(u16::from_be_bytes([ext[0], ext[1]]));
        }
        let mut payload = self.exact(len).await.unwrap_or_default();
        let opcode = head[0] & 0x0F;
        match &mut self.ciphers {
            Some((_, receive)) if opcode == 2 => {
                let text = receive.open(&mut payload).expect("it decrypts").to_vec();
                (2, text)
            }
            _ => (opcode, payload),
        }
    }

    async fn text(&mut self) -> String {
        let (opcode, payload) = self.frame().await;
        assert!(matches!(opcode, 1 | 2), "opcode {opcode}");
        String::from_utf8(payload).unwrap()
    }

    async fn say(&mut self, text: &str) {
        match &mut self.ciphers {
            Some((send, _)) => {
                let mut buf = text.as_bytes().to_vec();
                buf.resize(text.len() + secure::TAG_LENGTH, 0);
                send.seal(&mut buf, text.len()).unwrap();
                self.send_frame(2, &buf).await;
            }
            None => self.send_frame(1, text.as_bytes()).await,
        }
    }

    /// The next message of this type; `None` when the connection ends.
    async fn next(&mut self, of: &str) -> Option<String> {
        loop {
            match self.frame().await {
                (1 | 2, payload) => {
                    let text = String::from_utf8(payload).unwrap();
                    if string_field(&text, "type") == Some(of) {
                        return Some(text);
                    }
                }
                _ => return None,
            }
        }
    }

    async fn ask(&mut self, text: &str) -> String {
        self.say(text).await;
        self.next("auth").await.unwrap()
    }
}

fn base64(bytes: &[u8]) -> String {
    let mut out: heapless::String<96> = heapless::String::new();
    push_base64(&mut out, bytes);
    out.as_str().to_string()
}

/// An app's side of the pairing, written from the contract.
struct Pairing {
    web: Web,
    secret: SecretKey,
    key: Vec<u8>,
    app: &'static str,
    name: &'static str,
}

impl Pairing {
    async fn start(stack: Stack<'static>, app: &'static str, name: &'static str) -> (Self, String) {
        let (mut web, _) = Web::open(stack).await;
        let mut bytes = [0; 32];
        random(&mut bytes);
        let secret = SecretKey::from_slice(&bytes).unwrap();
        let key = secret.public_key().to_encoded_point(false).as_bytes()[1..].to_vec();
        web.say(&format!(r#"{{"type":"pair","app":"{app}","name":"{name}","key":"{}"}}"#, base64(&key))).await;
        let answer = web.text().await;
        (Self { web, secret, key, app, name }, answer)
    }

    /// From `started` to the code: `(code, the key when it is allowed)`.
    async fn agree(&mut self, started: &str) -> (u32, AccessKey) {
        assert_eq!(string_field(started, "state"), Some("started"), "{started}");
        assert_eq!((string_field(started, "id"), string_field(started, "name")), (Some("24587c7c42ab"), Some("OSSM 42AB")));
        let theirs: [u8; 64] = decode_base64(string_field(started, "key")).unwrap();
        let commit: [u8; 32] = decode_base64(string_field(started, "commit")).unwrap();
        let mut nonce = [0; 16];
        random(&mut nonce);
        self.web.say(&format!(r#"{{"type":"pair","nonce":"{}"}}"#, base64(&nonce))).await;
        let waiting = self.web.text().await;
        assert_eq!(string_field(&waiting, "state"), Some("waiting"), "{waiting}");
        assert!(waiting.ends_with(r#""seconds":60}"#));
        let other: [u8; 16] = decode_base64(string_field(&waiting, "nonce")).unwrap();

        let app: [u8; 8] = crate::update::parse_hex(self.app).unwrap();
        let mut all = b"ossm-pair-v1".to_vec();
        for part in [&self.key[..], &theirs, &DEVICE, &app, &[self.name.len() as u8], self.name.as_bytes()] {
            all.extend_from_slice(part);
        }
        let transcript = Sha256::digest(&all);
        let mac = |key: &[u8], label: &[u8], more: &[u8]| -> [u8; 32] {
            use hmac::Mac;
            let mut mac = <hmac::Hmac<Sha256> as Mac>::new_from_slice(key).unwrap();
            mac.update(label);
            mac.update(&transcript);
            mac.update(more);
            mac.finalize().into_bytes().into()
        };
        assert_eq!(mac(&other, b"ossm-pair-v1 commit", b""), commit);
        let code = mac(&nonce, b"ossm-pair-v1 compare", &other);
        let code = u32::from_be_bytes(code[..4].try_into().unwrap()) % 1_000_000;
        let point = EncodedPoint::from_untagged_bytes((&theirs).into());
        let point = PublicKey::from_encoded_point(&point).unwrap();
        let shared = diffie_hellman(self.secret.to_nonzero_scalar(), point.as_affine());
        let mut key = [0; 32];
        hkdf::Hkdf::<Sha256>::new(Some(&[nonce, other].concat()), shared.raw_secret_bytes())
            .expand(&[b"ossm-pair-v1 keys".as_slice(), &transcript].concat(), &mut key)
            .unwrap();
        (code, key)
    }

    /// The last word, after which the connection closes.
    async fn end(&mut self) -> String {
        let text = self.web.text().await;
        assert_eq!(self.web.frame().await, (8, 1000u16.to_be_bytes().to_vec()));
        string_field(&text, "state").unwrap().to_string()
    }
}

fn state(message: &str) -> &str {
    string_field(message, "state").unwrap()
}

#[test]
fn an_app_gets_a_key_of_its_own() {
    with_server(&[], virtual_time(), async |stack| {
        let access = &machine::shared().access;
        let device = Web::get(stack, "/device").await;
        assert!(device.starts_with("HTTP/1.1 200") && device.contains("no-store"), "{device}");
        assert!(device.ends_with(r#""id":"24587c7c42ab","name":"OSSM 42AB","protocol":2,"version":"","pairing":"closed"}"#), "{device}");

        // The user did not open the window
        let (mut pairing, answer) = Pairing::start(stack, APP, "OST on laptop").await;
        assert_eq!(state(&answer), "closed");
        assert_eq!(pairing.web.frame().await.0, 8);

        access.open(Instant::now());
        assert!(Web::get(stack, "/device").await.contains(r#""pairing":"open""#));
        let (mut pairing, answer) = Pairing::start(stack, APP, "OST on laptop").await;
        assert_eq!(access.shown(Instant::now()).number, 0, "nothing to allow before the code");
        let (code, key) = pairing.agree(&answer).await;
        let shown = access.shown(Instant::now());
        assert_eq!((shown.code, shown.name.unwrap().as_str()), (code, "OST on laptop"));
        // Not before the yes; and another app has to wait
        assert!(Web::connect(stack, &key, Some(APP)).await.is_err());
        assert_eq!(state(&Pairing::start(stack, "aabbccddeeff0011", "Other").await.1), "busy");
        assert!(access.answer(shown.number, true, Instant::now()));
        assert_eq!(pairing.end().await, "allowed");
        assert_eq!(STORED.lock().unwrap().iter().map(|app| app.key).collect::<Vec<_>>(), [key]);

        // It connects with its key, and that is its own
        let (_web, hello) = Web::connect(stack, &key, Some(APP)).await.ok().unwrap();
        assert!(hello.contains(r#""app":{"granted":false}"#) && !hello.contains("codeChange"), "{hello}");
        assert_eq!(access.listed(0, Instant::now()).0.map(|app| app.online), Some(true));
        let refused = r#"{"type":"handshake","ok":false}"#;
        assert_eq!(Web::connect(stack, &key, None).await.err().unwrap(), refused);
        assert_eq!(Web::connect(stack, &KEY, Some(APP)).await.err().unwrap(), refused);
        // The shared key goes on as before
        let (_shared, hello) = Web::connect(stack, &KEY, None).await.ok().unwrap();
        assert!(hello.contains("codeChange") && !hello.contains(r#""app":"#), "{hello}");
    });
}

#[test]
fn every_attempt_that_ends_otherwise_closes_the_window() {
    with_server(&[], virtual_time(), async |stack| {
        let access = &machine::shared().access;
        let now = Instant::now;
        // Refused
        access.open(now());
        let (mut pairing, answer) = Pairing::start(stack, APP, "OST").await;
        let (_, key) = pairing.agree(&answer).await;
        access.answer(access.shown(now()).number, false, now());
        assert_eq!(pairing.end().await, "refused");
        assert!(!access.is_open(now()));
        assert_eq!(
            Web::connect(stack, &key, Some(APP)).await.err().unwrap(),
            r#"{"type":"handshake","ok":false,"reason":"forgotten"}"#
        );
        // Nobody answered
        access.open(now());
        let (mut pairing, answer) = Pairing::start(stack, APP, "OST").await;
        pairing.agree(&answer).await;
        let before = now();
        assert_eq!(pairing.end().await, "expired");
        assert!((59..62).contains(&(now() - before).as_secs()));
        assert!(!access.is_open(now()));
        // The app went away: the question goes too
        access.open(now());
        let (mut pairing, answer) = Pairing::start(stack, APP, "OST").await;
        pairing.agree(&answer).await;
        assert_ne!(access.shown(now()).number, 0);
        pairing.web.send_frame(8, &1000u16.to_be_bytes()).await;
        Timer::after_millis(500).await;
        let shown = access.shown(now());
        assert_eq!((shown.number, shown.last, access.is_open(now())), (0, Some(Outcome::Cancelled), false));
        // Nonsense: before the attempt (the window stays), and in it
        access.open(now());
        let (mut web, _) = Web::open(stack).await;
        web.say(r#"{"type":"pair","app":"1122334455667788","name":"OST","key":"AAAA"}"#).await;
        assert_eq!(state(&web.text().await), "invalid");
        assert!(access.is_open(now()));
        let (mut pairing, _) = Pairing::start(stack, APP, "OST").await;
        pairing.web.say(r#"{"type":"pair","nonce":"AAAA"}"#).await;
        assert_eq!(pairing.end().await, "invalid");
        assert!(!access.is_open(now()));
        assert!(access.listed(0, now()).0.is_none());
    });
}

#[test]
fn control_with_the_users_consent() {
    let known = PairedApp {
        id: crate::update::parse_hex(APP).unwrap(),
        name: modes::access::AppName::new("OST").unwrap(),
        key: [5; 32],
    };
    with_server(&[known], virtual_time(), async |stack| {
        let access = &machine::shared().access;
        let now = Instant::now;
        let refusal = |reason: &str| format!(r#"{{"type":"auth","ok":false,"reason":"{reason}"}}"#);
        let ok = r#"{"type":"auth","ok":true}"#;
        let ask = r#"{"type":"auth","client":"ost","ask":true}"#;
        let (mut web, _) = Web::connect(stack, &known.key, Some(APP)).await.ok().unwrap();
        assert_eq!(web.ask(r#"{"type":"auth","client":"ost"}"#).await, refusal("consent"));
        web.say(r#"{"type":"play","pattern":1}"#).await;
        assert!(web.next("error").await.unwrap().contains("not_in_control"));

        assert_eq!(web.ask(ask).await, r#"{"type":"auth","ok":false,"reason":"asked","seconds":60}"#);
        // Asking twice is one question
        assert!(web.ask(ask).await.contains(r#""reason":"asked""#));
        // It can stop meanwhile, and it says nothing for a while
        web.say(r#"{"type":"stop"}"#).await;
        let answered = async {
            Timer::after_secs(5).await;
            assert!(access.answer(access.shown(now()).number, true, now()));
        };
        let (answer, ()) = embassy_futures::join::join(web.next("auth"), answered).await;
        assert_eq!(answer.unwrap(), ok);
        assert_eq!(crate::control::controller().is_some(), true);
        // A name: for everyone who is connected, and stored
        web.say(r#"{"type":"name","name":"Bedroom"}"#).await;
        assert_eq!(web.next("name").await.unwrap(), r#"{"type":"name","ok":true}"#);
        assert_eq!(web.next("name").await.unwrap(), r#"{"type":"name","name":"Bedroom","own":true}"#);
        assert!(Web::get(stack, "/device").await.contains(r#""name":"Bedroom""#));
        web.say(r#"{"type":"name","name":"123456789012345678901"}"#).await;
        assert_eq!(web.next("name").await.unwrap(), r#"{"type":"name","ok":false,"reason":"invalid"}"#);
        web.say(r#"{"type":"name","name":""}"#).await;
        assert_eq!(web.next("name").await.unwrap(), r#"{"type":"name","ok":true}"#);
        assert_eq!(web.next("name").await.unwrap(), r#"{"type":"name","name":"OSSM 42AB","own":false}"#);
        // The code is not for an app
        web.say(r#"{"type":"code","code":"000000"}"#).await;
        assert!(web.next("error").await.unwrap().contains("not_in_control"));
        // Another client has to wait: it is not asked for nothing
        let (mut shared, _) = Web::connect(stack, &KEY, None).await.ok().unwrap();
        assert_eq!(shared.ask(r#"{"type":"auth","code":"123456"}"#).await, refusal("busy"));

        // Quiet for too long: control is gone, the consent is not
        assert!(web.next("control").await.unwrap().contains("lost"));
        assert_eq!(web.ask(r#"{"type":"auth","client":"ost"}"#).await, ok);
        // Given up: then it is
        web.say(r#"{"type":"release"}"#).await;
        assert!(web.next("control").await.unwrap().contains("released"));
        assert_eq!(web.ask(r#"{"type":"auth","client":"ost"}"#).await, refusal("consent"));

        // Refused, taken back, expired, and nobody to ask
        web.ask(ask).await;
        access.answer(access.shown(now()).number, false, now());
        assert_eq!(web.next("auth").await.unwrap(), refusal("refused"));
        web.ask(ask).await;
        web.say(r#"{"type":"release"}"#).await;
        assert!(web.next("control").await.unwrap().contains("released"));
        assert_eq!(access.shown(now()).number, 0);
        web.ask(ask).await;
        assert_eq!(web.next("auth").await.unwrap(), refusal("expired"));
        access.set_remotes(0);
        assert_eq!(web.ask(ask).await, refusal("no_remote"));
        access.set_remotes(1);
        // Consent of the user takes over from the M5 remote, which pauses it
        let m5 = machine::Client::M5([1; 6]);
        shared.say(r#"{"type":"ping"}"#).await;
        machine::shared().claim(m5);
        let knows = r#"{"type":"auth","client":"ost","take":false,"ask":true}"#;
        assert!(web.ask(knows).await.contains(r#""reason":"asked""#));
        assert_eq!(machine::shared().operator(), Some(m5));
        access.answer(access.shown(now()).number, true, now());
        assert_eq!(web.next("auth").await.unwrap(), ok);
        assert_eq!(machine::operator_name(machine::shared().operator()), "ost");
        // The remote takes it back: that also ends the consent
        machine::shared().hand_over().unwrap().to(m5);
        assert_eq!(web.next("control").await.unwrap(), r#"{"type":"control","state":"taken","by":"m5"}"#);
        assert_eq!(web.ask(r#"{"type":"auth","client":"ost","take":false}"#).await, refusal("consent"));
        machine::shared().release(m5);
        // The control code still works; the other client is in the way
        assert_eq!(shared.ask(r#"{"type":"auth","code":"123456"}"#).await, ok);
        assert_eq!(web.ask(ask).await, refusal("busy"));
        drop(shared);
        Timer::after_secs(3).await;
        assert_eq!(web.ask(r#"{"type":"auth","code":"123456","client":"ost"}"#).await, ok);

        // Forgotten: out at once, and what it moved stops
        web.say(r#"{"type":"set","speed":0.5,"depth":0.5,"stroke":0.4}"#).await;
        web.say(r#"{"type":"play","pattern":0}"#).await;
        while !web.next("machine").await.unwrap().contains(r#""state":"active""#) {
            web.say(r#"{"type":"ping"}"#).await;
        }
        assert!(access.forget(modes::access::app_number(&known.id)));
        let gone = with_timeout(Duration::from_millis(1500), web.next("nothing")).await;
        assert_eq!(gone, Ok(None), "the connection ends");
        assert_eq!(crate::control::controller(), None);
        Timer::after_secs(1).await;
        let (mut shared, _) = Web::connect(stack, &KEY, None).await.ok().unwrap();
        assert!(shared.next("machine").await.unwrap().contains(r#""state":"paused""#));
        assert!(Web::connect(stack, &known.key, Some(APP)).await.is_err());
    });
}

/// `OSSM_PORT=8123 cargo test -p web-telemetry the_server_on_a_real_port -- --ignored --nocapture`
/// The remote is the standard input: `open`, `close`, `allow`, `refuse`,
/// `forget`, `shown`, `quit`.
#[test]
#[ignore = "for real clients, runs until told to quit"]
fn the_server_on_a_real_port() {
    let port = std::env::var("OSSM_PORT").map_or(8123, |port| port.parse().unwrap());
    let listener = std::net::TcpListener::bind(("127.0.0.1", port)).unwrap();
    listener.set_nonblocking(true).unwrap();
    let (send, lines) = std::sync::mpsc::channel();
    std::thread::spawn(move || std::io::stdin().lines().map_while(Result::ok).try_for_each(|line| send.send(line)));
    println!("ready key={}", secure::encode_key(&KEY));

    let mut last = std::time::Instant::now();
    let real_time = move || {
        std::thread::sleep(std::time::Duration::from_micros(500));
        let passed = last.elapsed();
        last += passed;
        Duration::from_micros(passed.as_micros() as u64)
    };
    with_server(&[], real_time, async |stack| {
        let access = &machine::shared().access;
        let mut bridges: Vec<Pin<Box<dyn Future<Output = ()>>>> = Vec::new();
        core::future::poll_fn(|cx| {
            while let Ok((outside, _)) = listener.accept() {
                bridges.push(Box::pin(bridge(stack, outside)));
            }
            bridges.retain_mut(|bridge| bridge.as_mut().poll(cx).is_pending());
            let now = Instant::now();
            while let Ok(line) = lines.try_recv() {
                let shown = access.shown(now);
                match line.trim() {
                    "open" => access.open(now),
                    "close" => access.close(),
                    "allow" => println!("answered {}", access.answer(shown.number, true, now)),
                    "refuse" => println!("answered {}", access.answer(shown.number, false, now)),
                    "forget" => println!("forgot {}", access.listed(0, now).0.is_some_and(|app| access.forget(app.number))),
                    "shown" => println!("shown {:?} {:06}", shown.ask, shown.code),
                    "quit" => return Poll::Ready(()),
                    other => println!("? {other}"),
                }
            }
            Poll::Pending
        })
        .await;
    });
}

/// One connection from this computer to the server.
async fn bridge(stack: Stack<'static>, mut outside: std::net::TcpStream) {
    outside.set_nonblocking(true).unwrap();
    let mut inside = Web::tcp(stack).await;
    let mut part = [0; 2048];
    loop {
        let mut idle = true;
        match outside.read(&mut part) {
            Ok(0) => return inside.close(),
            Ok(count) => {
                idle = false;
                let mut rest = &part[..count];
                while !rest.is_empty() {
                    let Ok(count) = inside.write(rest).await else { return };
                    rest = &rest[count..];
                }
            }
            Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => {}
            Err(_) => return,
        }
        if inside.can_recv() {
            idle = false;
            let Ok(count @ 1..) = inside.read(&mut part).await else { return };
            let mut rest = &part[..count];
            while !rest.is_empty() {
                match outside.write(rest) {
                    Ok(count) => rest = &rest[count..],
                    Err(err) if err.kind() == std::io::ErrorKind::WouldBlock => Timer::after_millis(1).await,
                    Err(_) => return,
                }
            }
        } else if !inside.may_recv() {
            return;
        }
        if idle {
            Timer::after_millis(1).await;
        }
    }
}
