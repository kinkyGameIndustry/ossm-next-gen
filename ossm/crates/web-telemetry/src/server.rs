//! Minimal HTTP/1.1 + WebSocket (RFC 6455) server.

use alloc::boxed::Box;
use core::cell::{Cell, RefCell};
use core::fmt::Write as _;
use core::pin::pin;
use core::sync::atomic::{AtomicU8, Ordering};

use base64::Engine as _;
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_net::{
    Stack,
    tcp::{self, TcpReader, TcpSocket, TcpWriter},
};
use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex, channel::Channel, pubsub::WaitResult, signal::Signal,
};
use embassy_time::{Duration, Instant, Ticker, Timer};
use heapless::{String, Vec};
use log::{debug, info, warn};
use modes::access::{self, AppId, Asked, Outcome, PairedApp};
use modes::machine::{self, App, Client, CommandResult, MachineStatus, until_still};
use modes::{ModeKey, OssmMode, PatternAction, Rejected};
use ossm::{MotionObserver, MotionPhase, MotionSampleSubscriber};
use pattern_engine::{
    EnginePhase, PatternEvent, PatternState, PatternUpdate, pattern_list,
};
use sha1::{Digest, Sha1};
use sha2::Sha256;

use crate::WebRemote;
use crate::control::{self, Command};
use crate::pairing::{self, Responder};
use crate::secure::{self, AccessKey, Cipher, PROOF_LENGTH, SALT_LENGTH, TAG_LENGTH, decode_base64, push_base64};
use crate::update;
use crate::{CONNECTIONS, HTTP_PORT, MAX_CLIENTS, MachineInfo, Security, json};

struct Asset {
    path: &'static str,
    content_type: &'static str,
    /// Changes when the file changes, so browsers can keep their copy
    etag: &'static str,
    body: &'static [u8],
    /// `body` compressed with gzip, for browsers (they all accept it)
    gzip: &'static [u8],
}

// Files served over HTTP, made by `build.rs` from `assets/`.
// `trajectory_recorder.*` is the pattern-engine compiled to WebAssembly
// (`bindings/trajectory-recorder`), used by the viewer to draw the expected
// trajectory. Rebuild with `just build-web-telemetry`.
include!(concat!(env!("OUT_DIR"), "/assets.rs"));

const WS_GUID: &str = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

/// How often the pattern state is checked for changes
const STATE_CHECK_INTERVAL_MS: u64 = 100;
/// The state is re-sent at least this often, even when unchanged
const STATE_RESEND_INTERVAL_MS: u64 = 1000;

const RX_BUFFER_SIZE: usize = 1024;
// ~300 ms of samples at 100 samples/s, to absorb WiFi power-save hiccups.
// Kept small since every client task holds its buffers in RAM.
const TX_BUFFER_SIZE: usize = 4096;

const OPCODE_CONTINUATION: u8 = 0x0;
const OPCODE_TEXT: u8 = 0x1;
const OPCODE_BINARY: u8 = 0x2;
const OPCODE_CLOSE: u8 = 0x8;
const OPCODE_PING: u8 = 0x9;
const OPCODE_PONG: u8 = 0xA;

/// Max payload of a control frame (RFC 6455 5.5)
const MAX_CONTROL_PAYLOAD: usize = 125;

/// Longest message from a client that is read (encrypted, with its tag)
const MAX_TEXT_PAYLOAD: usize = 256 + TAG_LENGTH;
/// Longest message to a client, except `hello`
const MAX_MESSAGE: usize = 448;
/// Log text per `bootlog` message (escaping can double it)
const BOOT_LOG_PART: usize = 180;
/// A client must finish the handshake within this time
const HANDSHAKE_TIMEOUT: Duration = Duration::from_secs(10);
/// A connection must send its request within this time. Browsers open
/// connections ahead of time; one that stays idle must not hold a slot long.
const REQUEST_TIMEOUT: Duration = Duration::from_secs(3);

/// Connected WebSocket clients, reported in `status`
pub(crate) static CLIENTS: AtomicU8 = AtomicU8::new(0);

type PongSignal = Signal<NoopRawMutex, Vec<u8, MAX_CONTROL_PAYLOAD>>;
type Reply = String<96>;
type Message = String<MAX_MESSAGE>;
/// Replies to client messages, sent by the writer
type Replies = Channel<NoopRawMutex, Reply, 4>;

/// One WebSocket connection, shared by its reader and writer
struct Session {
    id: usize,
    failures: Cell<u8>,
    /// Whether this connection controls the machine
    controlling: Cell<bool>,
    /// What the client said it is when it took control
    who: Cell<Who>,
    last_message: Cell<Instant>,
    /// The app with a key of its own, and that key. `None`: the shared key
    paired: Option<(AppId, AccessKey)>,
    /// The question for control that waits on the remote, and what the client
    /// said it is
    asked: RefCell<Option<(Asked<'static>, Who)>>,
}

/// What a client says it is when it wants control.
#[derive(Clone, Copy)]
struct Who {
    app: App,
    /// The M5 remote of which this connection is a part
    remote: Option<[u8; 6]>,
    /// Whether it wants to take over from another one. `None`: an older
    /// client, that does not know about that
    take: Option<bool>,
}

impl Who {
    const UNKNOWN: Self = Self { app: App::Other, remote: None, take: None };

    fn is_older_app(&self) -> bool {
        self.app == App::Other && self.take.is_none()
    }

    fn client(&self, id: usize) -> Client {
        match self.remote {
            Some(mac) => Client::M5(mac),
            None => Client::Web { id: id as u8, app: self.app },
        }
    }
}

impl Session {
    fn new(id: usize, paired: Option<(AppId, AccessKey)>) -> Self {
        Self {
            id,
            failures: Cell::new(0),
            controlling: Cell::new(false),
            who: Cell::new(Who::UNKNOWN),
            last_message: Cell::new(Instant::now()),
            paired,
            asked: RefCell::new(None),
        }
    }

    /// Takes control, which the client may: from another one only when it says
    /// so, and then the machine pauses first. `Err`: why not.
    async fn take_control(&self, who: Who, remote: &WebRemote, motion: &MotionObserver) -> Result<(), &'static str> {
        let machine = machine::shared();
        let me = who.client(self.id);
        let revoking = !self.controlling.get() && control::controller() == Some(self.id);
        let other_app = control::controller().is_some_and(|id| id != self.id);
        let other = machine.operator().is_some_and(|operator| operator != me && operator != self.client());
        if revoking {
            return Err("busy");
        }
        if who.take == Some(true) && who.remote.is_none() && (other || other_app) {
            let hand_over = machine.hand_over().ok_or("busy")?;
            let _ = remote.send(PatternEvent::Pause).await;
            if !until_still(|| machine_status(motion, remote)).await {
                warn!("Client {} did not take over: the machine still moves", self.id);
                return Err("moving");
            }
            control::take_over(self.id);
            hand_over.to(me);
            info!("Client {} took over", self.id);
        } else {
            // An older client gets control beside another operator, but only
            // moves the machine once that one let it stand still
            if (who.take.is_some() && other) || !control::take(self.id) {
                return Err("busy");
            }
            if self.client() != me {
                machine.release(self.client());
            }
            machine.take_control(me);
        }
        self.who.set(who);
        self.controlling.set(true);
        info!("Client {} controls the machine", self.id);
        Ok(())
    }

    fn client(&self) -> Client {
        self.who.get().client(self.id)
    }

    /// Whether this client has control. Another one can take it at any moment.
    fn in_control(&self) -> bool {
        self.controlling.get()
            && control::controller() == Some(self.id)
            && machine::shared().in_control() == Some(self.client())
    }

    /// Whether the machine must pause without this client: nobody else
    /// operates it.
    fn operates(&self) -> bool {
        machine::shared().operator().is_none_or(|operator| operator == self.client())
    }

    /// Whether this client may move the machine, or change how it moves.
    fn may_operate(&self, motion: &MotionObserver, remote: &WebRemote) -> bool {
        self.in_control()
            && machine::shared().may_operate(self.client(), &machine_status(motion, remote), self.who.get().take.is_some())
    }

    /// This client no longer controls the machine, nor operates it.
    fn release_control(&self) {
        self.controlling.set(false);
        control::release(self.id);
        machine::shared().release_control(self.client());
        self.who.set(Who::UNKNOWN);
    }

    /// A command that starts the machine or changes how it moves was
    /// accepted. Not when control was lost while it was carried out.
    fn claim(&self) {
        // The M5 remote itself says when it operates
        if self.in_control() && self.who.get().remote.is_none() {
            machine::shared().claim(self.client());
        }
    }
}

#[derive(Debug)]
#[allow(dead_code, reason = "The fields are only read through Debug when logging")]
enum ServerError {
    Tcp(tcp::Error),
    /// The connection was closed by the peer
    Closed,
    /// The client does not know the access key, or sent a message that does
    /// not decrypt
    Unauthorized,
    /// The key of its own that the client has is not known (any more)
    Forgotten,
    /// The peer violated the HTTP or WebSocket protocol
    Protocol(&'static str),
}

impl From<tcp::Error> for ServerError {
    fn from(err: tcp::Error) -> Self {
        Self::Tcp(err)
    }
}

/// Logs where apps can connect to
#[embassy_executor::task]
pub async fn status_task(stack: Stack<'static>) {
    loop {
        stack.wait_config_up().await;
        if let Some(config) = stack.config_v4() {
            let ip = config.address.address();
            info!("Telemetry viewer: http://{}:{}/", ip, HTTP_PORT);
            info!("Telemetry stream: ws://{}:{}/ws", ip, HTTP_PORT);
        }
        stack.wait_config_down().await;
        warn!("Network down");
    }
}

/// One instance handles one connection at a time.
#[embassy_executor::task(pool_size = CONNECTIONS)]
pub async fn connection_task(
    id: usize,
    stack: Stack<'static>,
    motion: MotionObserver,
    remote: &'static WebRemote,
    info: MachineInfo,
    security: Security,
) {
    serve(id, stack, motion, remote, info, security).await
}

pub(crate) async fn serve(
    id: usize,
    stack: Stack<'static>,
    motion: MotionObserver,
    remote: &'static WebRemote,
    info: MachineInfo,
    security: Security,
) {
    let mut rx_buffer = [0u8; RX_BUFFER_SIZE];
    let mut tx_buffer = [0u8; TX_BUFFER_SIZE];

    stack.wait_config_up().await;

    loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
        // Drop clients that stop acknowledging data
        socket.set_timeout(Some(Duration::from_secs(10)));
        socket.set_keep_alive(Some(Duration::from_secs(3)));

        if let Err(err) = socket.accept(HTTP_PORT).await {
            warn!("[web {}] accept error: {:?}", id, err);
            Timer::after(Duration::from_millis(500)).await;
            continue;
        }

        let endpoint = socket.remote_endpoint();
        debug!("[web {}] connection from {:?}", id, endpoint);

        match handle_connection(&mut socket, &motion, remote, &info, id, &security).await {
            Ok(()) | Err(ServerError::Closed) => {}
            Err(err) => info!("[web {}] connection {:?} ended: {:?}", id, endpoint, err),
        }

        socket.close();
        // Give the close a moment to be sent before the socket is reset
        let _ = embassy_time::with_timeout(Duration::from_millis(500), socket.flush()).await;
        socket.abort();
    }
}

async fn handle_connection(
    socket: &mut TcpSocket<'_>,
    motion: &MotionObserver,
    remote: &WebRemote,
    info: &MachineInfo,
    id: usize,
    security: &Security,
) -> Result<(), ServerError> {
    let mut buf = [0u8; RX_BUFFER_SIZE];
    let mut len = 0;

    // Read until the end of the request headers
    let header_end = embassy_time::with_timeout(REQUEST_TIMEOUT, async {
        loop {
            if len == buf.len() {
                write_all_socket(socket, b"HTTP/1.1 431 Request Header Fields Too Large\r\nConnection: close\r\nContent-Length: 0\r\n\r\n").await?;
                break Err(ServerError::Protocol("headers too large"));
            }
            let n = socket.read(&mut buf[len..]).await?;
            if n == 0 {
                break Err(ServerError::Closed);
            }
            len += n;
            if let Some(pos) = find(&buf[..len], b"\r\n\r\n") {
                break Ok(pos);
            }
        }
    })
    .await
    .map_err(|_| ServerError::Closed)??;

    let request = core::str::from_utf8(&buf[..header_end])
        .map_err(|_| ServerError::Protocol("request is not utf-8"))?;
    let mut lines = request.split("\r\n");
    let mut request_line = lines.next().unwrap_or("").split(' ');
    let method = request_line.next().unwrap_or("");
    let path = request_line.next().unwrap_or("");

    let mut upgrade = false;
    let mut ws_key = None;
    let mut gzip = false;
    let mut cached_etag = None;
    let mut content_length = None;
    let mut expect_continue = false;
    for line in lines {
        if let Some((name, value)) = line.split_once(':') {
            let (name, value) = (name.trim(), value.trim());
            if name.eq_ignore_ascii_case("upgrade") && value.eq_ignore_ascii_case("websocket") {
                upgrade = true;
            } else if name.eq_ignore_ascii_case("sec-websocket-key") {
                ws_key = Some(value);
            } else if name.eq_ignore_ascii_case("accept-encoding") {
                gzip = value.split(',').any(|coding| coding.trim().starts_with("gzip"));
            } else if name.eq_ignore_ascii_case("if-none-match") {
                cached_etag = Some(value);
            } else if name.eq_ignore_ascii_case("content-length") {
                content_length = value.parse::<u32>().ok();
            } else if name.eq_ignore_ascii_case("expect") {
                expect_continue = value.eq_ignore_ascii_case("100-continue");
            }
        }
    }

    if method == "POST" && path.split('?').next() == Some("/update") {
        // Copied: the request text lives in `buf`, which takes the image
        let token: Option<String<32>> = path
            .split_once('?')
            .and_then(|(_, query)| query.split('&').find_map(|pair| pair.strip_prefix("token=")))
            .and_then(|token| String::try_from(token).ok());
        let body_start = header_end + 4;
        return receive_update(
            socket,
            &mut buf,
            body_start..len,
            token.as_deref(),
            content_length,
            expect_continue,
            motion,
        )
        .await;
    }

    if method != "GET" {
        write_all_socket(socket, b"HTTP/1.1 405 Method Not Allowed\r\nAllow: GET\r\nConnection: close\r\nContent-Length: 0\r\n\r\n").await?;
        return Ok(());
    }

    if upgrade {
        let Some(key) = ws_key else {
            write_all_socket(
                socket,
                b"HTTP/1.1 400 Bad Request\r\nConnection: close\r\nContent-Length: 0\r\n\r\n",
            )
            .await?;
            return Err(ServerError::Protocol("missing Sec-WebSocket-Key"));
        };
        let accept = websocket_accept_key(key);

        // Reserve a sample subscription before accepting the upgrade. The
        // other connections stay free for loading the viewer.
        let samples = match CLIENTS.load(Ordering::Relaxed) < MAX_CLIENTS as u8 {
            true => motion.subscribe_samples().ok(),
            false => None,
        };
        let Some(samples) = samples else {
            write_all_socket(socket, b"HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\nContent-Length: 0\r\n\r\n").await?;
            return Err(ServerError::Protocol("no free telemetry subscriber"));
        };

        let mut response: String<160> = String::new();
        let _ = write!(
            response,
            "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {}\r\n\r\n",
            accept.as_str()
        );
        write_all_socket(socket, response.as_bytes()).await?;

        info!("Telemetry client connected ({:?})", socket.remote_endpoint());
        let result = run_websocket(socket, samples, motion, remote, info, security, id).await;
        info!("Telemetry client disconnected ({:?})", socket.remote_endpoint());
        return result;
    }

    let path = path.split('?').next().unwrap_or("");
    if path == "/device" {
        let mut body: String<224> = String::new();
        let version = update::firmware().map_or("", |firmware| firmware.version);
        json::device(machine::shared(), version, machine::shared().access.is_open(Instant::now()), &mut body);
        let mut header: String<160> = String::new();
        let _ = write!(
            header,
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
            body.len()
        );
        write_all_socket(socket, header.as_bytes()).await?;
        return write_all_socket(socket, body.as_bytes()).await;
    }
    match ASSETS.iter().find(|asset| asset.path == path) {
        Some(asset) if cached_etag == Some(asset.etag) => {
            // The browser has this version: no need to send it again
            let mut header: String<160> = String::new();
            let _ = write!(
                header,
                "HTTP/1.1 304 Not Modified\r\nETag: {}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n",
                asset.etag
            );
            write_all_socket(socket, header.as_bytes()).await?;
        }
        Some(asset) => {
            let (body, encoding) = match gzip {
                true => (asset.gzip, "Content-Encoding: gzip\r\n"),
                false => (asset.body, ""),
            };
            let mut header: String<320> = String::new();
            let _ = write!(
                header,
                "HTTP/1.1 200 OK\r\nContent-Type: {}\r\nContent-Length: {}\r\n{}ETag: {}\r\nVary: Accept-Encoding\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n",
                asset.content_type,
                body.len(),
                encoding,
                asset.etag,
            );
            write_all_socket(socket, header.as_bytes()).await?;
            write_all_socket(socket, body).await?;
        }
        None => {
            write_all_socket(
                socket,
                b"HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n",
            )
            .await?;
        }
    }

    Ok(())
}

/// Size of the parts a firmware image is written in (see [`update::Updater::write`])
const UPDATE_PART: usize = RX_BUFFER_SIZE;
/// The client must keep sending the image: a pause this long ends the update
const UPDATE_READ_TIMEOUT: Duration = Duration::from_secs(15);

/// `POST /update?token=...`: receives a firmware image announced over the
/// WebSocket, see [`update`]. On success restarts into it.
async fn receive_update(
    socket: &mut TcpSocket<'_>,
    buf: &mut [u8; RX_BUFFER_SIZE],
    body: core::ops::Range<usize>,
    token: Option<&str>,
    content_length: Option<u32>,
    expect_continue: bool,
    motion: &MotionObserver,
) -> Result<(), ServerError> {
    let Some(updater) = update::updater() else {
        return update_response(socket, "404 Not Found", "unavailable").await;
    };
    let Some((size, sha256)) = token.and_then(update::redeem) else {
        warn!("Firmware update refused: unknown or expired token");
        return update_response(socket, "403 Forbidden", "token").await;
    };
    if content_length != Some(size) || body.len() > size as usize {
        return update_response(socket, "400 Bad Request", "size").await;
    }
    // From here on the client is known (it has the token): a refusal is
    // answered, then the rest of the image is read and dropped, so the client
    // gets the reason instead of a reset connection
    let unread = size as usize - body.len();
    let motor_off = || motion.state().phase == MotionPhase::Disabled;
    if !motor_off() {
        return refuse_upload(socket, buf, "409 Conflict", "motor_on", unread).await;
    }
    if let Err(reason) = (updater.begin)(size) {
        warn!("Firmware update could not start: {}", reason);
        return refuse_upload(socket, buf, "500 Internal Server Error", reason, unread).await;
    }
    if expect_continue {
        write_all_socket(socket, b"HTTP/1.1 100 Continue\r\n\r\n").await?;
    }
    info!("Receiving a firmware image of {} bytes", size);

    // The part of the body that came with the headers goes first
    let mut filled = body.len();
    buf.copy_within(body, 0);
    let mut hasher = Sha256::new();
    let mut offset = 0u32;
    while offset < size {
        let want = UPDATE_PART.min((size - offset) as usize);
        while filled < want {
            let n = embassy_time::with_timeout(UPDATE_READ_TIMEOUT, socket.read(&mut buf[filled..want]))
                .await
                .map_err(|_| ServerError::Protocol("firmware upload stalled"))??;
            if n == 0 {
                warn!("Firmware upload ended after {} of {} bytes", offset as usize + filled, size);
                return Err(ServerError::Closed);
            }
            filled += n;
        }
        let unread = (size - offset) as usize - want;
        if !motor_off() {
            warn!("Firmware update stopped: the motor was switched on");
            return refuse_upload(socket, buf, "409 Conflict", "motor_on", unread).await;
        }
        hasher.update(&buf[..want]);
        if let Err(reason) = (updater.write)(offset, &buf[..want]) {
            warn!("Firmware update failed at {} bytes: {}", offset, reason);
            return refuse_upload(socket, buf, "422 Unprocessable Content", reason, unread).await;
        }
        offset += want as u32;
        filled = 0;
    }

    if hasher.finalize().as_slice() != sha256 {
        warn!("Firmware update refused: the image does not match its SHA-256");
        return update_response(socket, "400 Bad Request", "checksum").await;
    }
    if let Err(reason) = (updater.activate)() {
        warn!("Firmware update could not be activated: {}", reason);
        return update_response(socket, "500 Internal Server Error", reason).await;
    }
    info!("Firmware update written, restarting into it");
    write_all_socket(
        socket,
        b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 11\r\nConnection: close\r\n\r\n{\"ok\":true}",
    )
    .await?;
    let _ = embassy_time::with_timeout(Duration::from_secs(2), socket.flush()).await;
    socket.close();
    Timer::after(Duration::from_millis(500)).await;
    (updater.restart)()
}

/// Answers an update that is being received with `{"ok":false,"reason":...}`,
/// then reads and drops the `unread` rest of the image (while it keeps coming).
async fn refuse_upload(
    socket: &mut TcpSocket<'_>,
    buf: &mut [u8; RX_BUFFER_SIZE],
    status: &str,
    reason: &str,
    mut unread: usize,
) -> Result<(), ServerError> {
    update_response(socket, status, reason).await?;
    while unread > 0 {
        let take = unread.min(buf.len());
        match embassy_time::with_timeout(Duration::from_secs(5), socket.read(&mut buf[..take])).await {
            Ok(Ok(n)) if n > 0 => unread -= n,
            _ => break,
        }
    }
    Ok(())
}

/// Answers an update request with `{"ok":false,"reason":...}`
async fn update_response(socket: &mut TcpSocket<'_>, status: &str, reason: &str) -> Result<(), ServerError> {
    let mut body: String<96> = String::new();
    let _ = write!(body, r#"{{"ok":false,"reason":"{}"}}"#, reason);
    let mut header: String<160> = String::new();
    let _ = write!(
        header,
        "HTTP/1.1 {}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        status,
        body.len()
    );
    write_all_socket(socket, header.as_bytes()).await?;
    write_all_socket(socket, body.as_bytes()).await?;
    Ok(())
}

/// `base64(sha1(key + GUID))` as described in RFC 6455 4.2.2
fn websocket_accept_key(key: &str) -> String<28> {
    let mut hasher = Sha1::new();
    hasher.update(key.as_bytes());
    hasher.update(WS_GUID.as_bytes());
    let digest = hasher.finalize();

    let mut encoded = [0u8; 28];
    let len = base64::engine::general_purpose::STANDARD
        .encode_slice(digest, &mut encoded)
        .expect("SHA-1 digest always fits in 28 base64 characters");

    let mut out = String::new();
    // Base64 output is always ASCII
    let _ = out.push_str(core::str::from_utf8(&encoded[..len]).unwrap_or(""));
    out
}

async fn run_websocket(
    socket: &mut TcpSocket<'_>,
    mut samples: MotionSampleSubscriber,
    motion: &MotionObserver,
    remote: &WebRemote,
    info: &MachineInfo,
    security: &Security,
    id: usize,
) -> Result<(), ServerError> {
    let pong = PongSignal::new();
    let replies = Replies::new();

    let (mut reader, mut writer) = socket.split();

    let handshake = embassy_time::with_timeout(
        HANDSHAKE_TIMEOUT,
        handshake(&mut reader, &mut writer, security),
    )
    .await;
    let (mut send, mut receive, paired) = match handshake {
        Ok(Ok(Opened::Session(send, receive, paired))) => (send, receive, paired),
        Ok(Ok(Opened::Pair(start))) => {
            // On the heap: every connection has room for its own future, and
            // this is rare
            return Box::pin(pair(&mut reader, &mut writer, start, motion, remote, security.random)).await;
        }
        Ok(Err(err @ (ServerError::Unauthorized | ServerError::Forgotten))) => {
            warn!("Client {} does not know a key: {:?}", id, err);
            // Slows down guessing
            Timer::after(Duration::from_secs(1)).await;
            let answer: &[u8] = match err {
                ServerError::Forgotten => br#"{"type":"handshake","ok":false,"reason":"forgotten"}"#,
                _ => br#"{"type":"handshake","ok":false}"#,
            };
            send_frame(&mut writer, OPCODE_TEXT, answer).await?;
            send_frame(&mut writer, OPCODE_CLOSE, &CLOSE_UNAUTHORIZED.to_be_bytes()).await?;
            return Err(err);
        }
        Ok(Err(err)) => return Err(err),
        Err(_) => return Err(ServerError::Protocol("handshake timed out")),
    };

    let session = &Session::new(id, paired);
    let access = &machine::shared().access;
    let granted = paired.map(|(app, _)| access.granted(&app));

    // The first encrypted message: decrypting it proves the client talks to
    // the machine
    let mut hello = json::hello(info, control::code().is_some(), machine::shared(), granted).into_bytes();
    let len = hello.len();
    hello.resize(len + TAG_LENGTH, 0);
    send_sealed(&mut writer, &mut send, &mut hello, len).await?;
    drop(hello);

    // Counted as connected until this ends, also when it is dropped
    let _online = match paired {
        Some((app, key)) => {
            if !access.connected(&app, &key, Instant::now()) {
                return Err(ServerError::Forgotten);
            }
            Some(Online { app, key })
        }
        None => None,
    };

    CLIENTS.fetch_add(1, Ordering::Relaxed);
    // The heartbeat check runs beside reading, not in the writer: a write
    // stuck on a slow network must not delay pausing a quiet controller
    let reading = async {
        match select(
            read_loop(&mut reader, &mut receive, &pong, session, remote, motion, security.random, &replies),
            heartbeat_loop(session, remote, motion, &replies),
        )
        .await
        {
            Either::First(result) => result,
            Either::Second(()) => Err(ServerError::Forgotten),
        }
    };
    let result = select(
        reading,
        write_loop(&mut writer, &mut send, &mut samples, motion, remote, &pong, session, &replies),
    )
    .await;
    CLIENTS.fetch_sub(1, Ordering::Relaxed);

    // A controlling client that disconnects pauses the machine: it stops
    // moving but stays homed, so the next controller can resume
    if control::controller() == Some(session.id) {
        warn!("Controlling client disconnected");
        if session.operates() {
            remote.lost().await;
        }
    }
    session.release_control();
    session.asked.take();

    match result {
        // The client sent a close frame: reply with a close frame (RFC 6455 5.5.1)
        Either::First(Ok(())) => {
            send_frame(&mut writer, OPCODE_CLOSE, &1000u16.to_be_bytes()).await?;
            Ok(())
        }
        Either::First(Err(ServerError::Forgotten)) => {
            send_frame(&mut writer, OPCODE_CLOSE, &CLOSE_UNAUTHORIZED.to_be_bytes()).await?;
            Err(ServerError::Forgotten)
        }
        Either::First(Err(ServerError::Unauthorized)) => {
            warn!("Message from client {} did not decrypt", session.id);
            send_frame(&mut writer, OPCODE_CLOSE, &CLOSE_UNAUTHORIZED.to_be_bytes()).await?;
            Err(ServerError::Unauthorized)
        }
        Either::First(Err(err)) | Either::Second(Err(err)) => Err(err),
        Either::Second(Ok(())) => Ok(()),
    }
}

/// Close code for clients without the access key (application range, RFC 6455 7.4.2)
const CLOSE_UNAUTHORIZED: u16 = 4001;

/// A paired app that is connected.
struct Online {
    app: AppId,
    key: AccessKey,
}

impl Drop for Online {
    fn drop(&mut self) {
        machine::shared().access.disconnected(&self.app, &self.key, Instant::now());
    }
}

/// What a client wants with its connection.
enum Opened {
    /// The `(send, receive)` ciphers, and the app when the key was its own
    Session(Cipher, Cipher, Option<(AppId, AccessKey)>),
    /// A key of its own. `None`: the message makes no sense
    Pair(Option<Box<pairing::Start>>),
}

/// Reads the next message that is not a ping. `Closed` when the client closes.
async fn read_message(
    reader: &mut TcpReader<'_>,
    payload: &mut Vec<u8, MAX_TEXT_PAYLOAD>,
) -> Result<Frame, ServerError> {
    loop {
        let frame = read_frame(reader, payload).await?;
        match frame.opcode {
            OPCODE_PING | OPCODE_PONG => {}
            OPCODE_CLOSE => return Err(ServerError::Closed),
            _ => return Ok(frame),
        }
    }
}

/// Tells an app that wants to pair how it went, and closes.
async fn end_pairing(writer: &mut TcpWriter<'_>, state: &str) -> Result<(), ServerError> {
    info!("Pairing an app: {}", state);
    let mut message: Message = String::new();
    let _ = write!(message, r#"{{"type":"pair","state":"{}"}}"#, state);
    send_frame(writer, OPCODE_TEXT, message.as_bytes()).await?;
    send_frame(writer, OPCODE_CLOSE, &1000u16.to_be_bytes()).await
}

/// How often is looked whether the user answered
const ANSWER_CHECK: Duration = Duration::from_millis(100);
/// The app is to hear that it is allowed after it is stored, but not to wait
/// for a flash that does not work
const STORE_TIMEOUT: Duration = Duration::from_secs(5);

/// Gives an app a key of its own, when the user allows it on the remote. See
/// [`pairing`].
async fn pair(
    reader: &mut TcpReader<'_>,
    writer: &mut TcpWriter<'_>,
    start: Option<Box<pairing::Start>>,
    motion: &MotionObserver,
    remote: &WebRemote,
    random: fn(&mut [u8]),
) -> Result<(), ServerError> {
    let Some(start) = start else { return end_pairing(writer, "invalid").await };
    let machine = machine::shared();
    let access = &machine.access;
    // Calculating holds up everything else on this core for a moment
    if !crate::persist::still(motion, remote) {
        return end_pairing(writer, "moving").await;
    }
    // From here on the attempt ends, and with it the window, when this returns
    let attempt = match access.begin(&start.app, Instant::now()) {
        Ok(attempt) => attempt,
        Err(refusal) => return end_pairing(writer, refusal.name()).await,
    };
    let responder = Responder::new(&start, &machine.id().0, random);
    let mut message: Message = String::new();
    let _ = write!(
        message,
        r#"{{"type":"pair","state":"started","id":"{}","name":"{}","key":""#,
        machine.id(),
        machine.name(),
    );
    push_base64(&mut message, &responder.key);
    let _ = message.push_str(r#"","commit":""#);
    push_base64(&mut message, &responder.commit());
    let _ = message.push_str(r#""}"#);
    send_frame(writer, OPCODE_TEXT, message.as_bytes()).await?;

    let mut payload: Vec<u8, MAX_TEXT_PAYLOAD> = Vec::new();
    let answer = embassy_time::with_timeout(HANDSHAKE_TIMEOUT, read_message(reader, &mut payload)).await;
    let Ok(answer) = answer else { return end_pairing(writer, "invalid").await };
    let answer = answer?;
    let nonce = (answer.opcode == OPCODE_TEXT && answer.complete)
        .then(|| core::str::from_utf8(&payload).ok().and_then(pairing::parse_nonce))
        .flatten();
    let Some(nonce) = nonce else { return end_pairing(writer, "invalid").await };
    if !crate::persist::still(motion, remote) {
        return end_pairing(writer, "moving").await;
    }
    let app = PairedApp { id: start.app, name: start.name, key: responder.access_key(&nonce) };
    let mut number = [0; 4];
    random(&mut number);
    // The code is on the remote from here on
    let asked = attempt.ask(app, responder.code(&nonce), access::request_number(number), Instant::now());
    message.clear();
    let _ = message.push_str(r#"{"type":"pair","state":"waiting","nonce":""#);
    push_base64(&mut message, responder.nonce());
    let _ = write!(message, r#"","seconds":{}}}"#, access::ANSWER_TIME.as_secs());
    send_frame(writer, OPCODE_TEXT, message.as_bytes()).await?;
    info!("{} wants to pair", start.name.as_str());

    let outcome = {
        // One future for the whole wait: a frame can come in parts
        let mut gone = pin!(read_message(reader, &mut payload));
        loop {
            if let Some(outcome) = asked.outcome(Instant::now()) {
                break outcome;
            }
            if let Either::First(message) = select(&mut gone, Timer::after(ANSWER_CHECK)).await {
                // It closed, or says something while it has to wait
                message?;
                return Err(ServerError::Protocol("message while pairing"));
            }
        }
    };
    let state = match outcome {
        Outcome::Allowed => {
            let _ = embassy_time::with_timeout(STORE_TIMEOUT, async {
                while access.to_store().is_some() {
                    Timer::after(ANSWER_CHECK).await;
                }
            })
            .await;
            "allowed"
        }
        Outcome::Refused | Outcome::Cancelled => "refused",
        Outcome::Expired => "expired",
    };
    end_pairing(writer, state).await
}

/// Authenticates the client and agrees on the session keys, see [`secure`].
async fn handshake(
    reader: &mut TcpReader<'_>,
    writer: &mut TcpWriter<'_>,
    security: &Security,
) -> Result<Opened, ServerError> {
    let mut server_salt = [0u8; SALT_LENGTH];
    (security.random)(&mut server_salt);

    let mut message: Message = String::new();
    let _ = write!(
        message,
        r#"{{"type":"handshake","protocol":{},"cipher":"chacha20-poly1305","salt":""#,
        json::PROTOCOL_VERSION
    );
    push_base64(&mut message, &server_salt);
    let _ = message.push_str(r#""}"#);
    send_frame(writer, OPCODE_TEXT, message.as_bytes()).await?;

    let mut payload: Vec<u8, MAX_TEXT_PAYLOAD> = Vec::new();
    let frame = read_message(reader, &mut payload).await?;
    if frame.opcode != OPCODE_TEXT || !frame.complete {
        return Err(ServerError::Unauthorized);
    }

    let text = core::str::from_utf8(&payload).map_err(|_| ServerError::Unauthorized)?;
    match control::string_field(text, "type") {
        Some("handshake") => {}
        Some("pair") => return Ok(Opened::Pair(pairing::Start::parse(text).map(Box::new))),
        _ => return Err(ServerError::Unauthorized),
    }
    // An app with a key of its own says which it is
    let paired = match control::string_field(text, "client") {
        Some(client) => {
            let app = update::parse_hex(client).ok_or(ServerError::Forgotten)?;
            let key = machine::shared().access.key_of(&app).ok_or(ServerError::Forgotten)?;
            Some((app, key))
        }
        None => None,
    };
    let key = paired.as_ref().map_or(&security.key, |(_, key)| key);
    let client_salt: [u8; SALT_LENGTH] = decode_base64(control::string_field(text, "salt"))
        .ok_or(ServerError::Unauthorized)?;
    let proof: [u8; PROOF_LENGTH] = decode_base64(control::string_field(text, "proof"))
        .ok_or(ServerError::Unauthorized)?;
    if !secure::verify_proof(key, &server_salt, &client_salt, &proof) {
        return Err(ServerError::Unauthorized);
    }
    let (send, receive) = secure::server_ciphers(key, &server_salt, &client_salt);
    Ok(Opened::Session(send, receive, paired))
}

struct Frame {
    opcode: u8,
    /// FIN set and the payload fit in the buffer
    complete: bool,
}

/// Reads one frame and unmasks its payload into `payload`. Payloads longer
/// than [`MAX_TEXT_PAYLOAD`] are skipped (`complete` is false).
async fn read_frame(
    reader: &mut TcpReader<'_>,
    payload: &mut Vec<u8, MAX_TEXT_PAYLOAD>,
) -> Result<Frame, ServerError> {
    payload.clear();
    let mut header = [0u8; 2];
    read_exact(reader, &mut header).await?;

    let fin = header[0] & 0x80 != 0;
    let opcode = header[0] & 0x0F;
    let masked = header[1] & 0x80 != 0;
    let mut payload_len = (header[1] & 0x7F) as u64;

    if payload_len == 126 {
        let mut ext = [0u8; 2];
        read_exact(reader, &mut ext).await?;
        payload_len = u16::from_be_bytes(ext) as u64;
    } else if payload_len == 127 {
        let mut ext = [0u8; 8];
        read_exact(reader, &mut ext).await?;
        payload_len = u64::from_be_bytes(ext);
    }

    if !masked {
        return Err(ServerError::Protocol("client frames must be masked"));
    }
    let is_control = opcode & 0x08 != 0;
    if is_control && payload_len > MAX_CONTROL_PAYLOAD as u64 {
        return Err(ServerError::Protocol("control frame too large"));
    }

    let mut mask = [0u8; 4];
    read_exact(reader, &mut mask).await?;

    // Read (and unmask) the payload in chunks. Longer messages are skipped.
    let keep = payload_len <= MAX_TEXT_PAYLOAD as u64;
    let mut remaining = payload_len;
    let mut index = 0usize;
    let mut chunk = [0u8; 64];
    while remaining > 0 {
        let n = remaining.min(chunk.len() as u64) as usize;
        read_exact(reader, &mut chunk[..n]).await?;
        if keep {
            for byte in &chunk[..n] {
                let _ = payload.push(byte ^ mask[index % 4]);
                index += 1;
            }
        }
        remaining -= n as u64;
    }

    Ok(Frame {
        opcode,
        complete: fin && keep,
    })
}

/// Reads client frames. Returns Ok when the client sends a close frame.
#[allow(clippy::too_many_arguments)]
async fn read_loop(
    reader: &mut TcpReader<'_>,
    receive: &mut Cipher,
    pong: &PongSignal,
    session: &Session,
    remote: &WebRemote,
    motion: &MotionObserver,
    random: fn(&mut [u8]),
    replies: &Replies,
) -> Result<(), ServerError> {
    let mut payload: Vec<u8, MAX_TEXT_PAYLOAD> = Vec::new();
    loop {
        let frame = read_frame(reader, &mut payload).await?;
        match frame.opcode {
            OPCODE_CLOSE => return Ok(()),
            OPCODE_PING => pong.signal(Vec::from_slice(&payload).unwrap_or_default()),
            OPCODE_PONG => session.last_message.set(Instant::now()),
            OPCODE_BINARY if frame.complete => {
                // Every message must decrypt, in order
                let text = receive.open(&mut payload).ok_or(ServerError::Unauthorized)?;
                handle_message(text, session, remote, motion, random, replies).await?;
            }
            OPCODE_BINARY => return Err(ServerError::Protocol("message too large")),
            OPCODE_TEXT | OPCODE_CONTINUATION => {
                // Only the handshake is plain text
                return Err(ServerError::Unauthorized);
            }
            _ => return Err(ServerError::Protocol("unknown opcode")),
        }
    }
}

/// Like [`reply`], but waits a little for room in the reply queue. Not
/// longer: meanwhile no command is read, STOP included. A client that gets
/// no answer asks again.
async fn reply_surely(replies: &Replies, text: &str) {
    let mut message = Reply::new();
    let _ = message.push_str(text);
    let _ = embassy_time::with_timeout(Duration::from_millis(200), replies.send(message)).await;
}

/// Pauses the machine when the controlling client goes quiet (it stays homed,
/// so the client can resume after a hiccup). Passes on what the user said to
/// its question. Returns when the client's own key is forgotten.
async fn heartbeat_loop(
    session: &Session,
    remote: &WebRemote,
    motion: &MotionObserver,
    replies: &Replies,
) {
    let mut ticker = Ticker::every(Duration::from_millis(HEARTBEAT_CHECK_INTERVAL_MS));
    loop {
        ticker.next().await;
        if session.controlling.get() && !session.in_control() && !replies.is_full() {
            info!("Client {} lost control to another one", session.id);
            session.release_control();
            // A next time needs a new yes
            if let Some((app, _)) = &session.paired {
                machine::shared().access.withdraw(app);
            }
            let mut text: Reply = String::new();
            let by = machine::operator_name(machine::shared().operator());
            let _ = write!(text, r#"{{"type":"control","state":"taken","by":"{}"}}"#, by);
            reply(replies, &text);
        }
        if session.controlling.get()
            && Instant::now() - session.last_message.get() > control::HEARTBEAT_TIMEOUT
        {
            warn!("Controlling client {} went quiet, pausing", session.id);
            // Reject late commands while the mode acknowledges the pause.
            // Keep the slot reserved until then, even if the socket closes.
            session.controlling.set(false);
            if session.operates() {
                remote.lost().await;
            }
            session.release_control();
            reply(replies, r#"{"type":"control","state":"lost"}"#);
        }
        if let Some((app, key)) = &session.paired
            && !machine::shared().access.valid(app, key)
        {
            info!("Client {} was forgotten", session.id);
            return;
        }
        let outcome = session.asked.borrow().as_ref().and_then(|(asked, who)| Some((asked.outcome(Instant::now())?, *who)));
        // Without room for the answer: the next time round
        if let Some((outcome, who)) = outcome.filter(|_| !replies.is_full()) {
            session.asked.take();
            let answer = match outcome {
                Outcome::Allowed => {
                    // Who said yes knows who operates now
                    let who = Who { take: who.take.map(|_| true), ..who };
                    let answer = match session.take_control(who, remote, motion).await {
                        Ok(()) => r#"{"type":"auth","ok":true}"#,
                        Err("moving") => r#"{"type":"auth","ok":false,"reason":"moving"}"#,
                        Err(_) => r#"{"type":"auth","ok":false,"reason":"busy"}"#,
                    };
                    // It has the full time to send its next message
                    session.last_message.set(Instant::now());
                    answer
                }
                Outcome::Expired => r#"{"type":"auth","ok":false,"reason":"expired"}"#,
                Outcome::Refused | Outcome::Cancelled => r#"{"type":"auth","ok":false,"reason":"refused"}"#,
            };
            reply(replies, answer);
        }
    }
}

/// How often the heartbeat of the controlling client is checked
const HEARTBEAT_CHECK_INTERVAL_MS: u64 = 250;

fn reply(replies: &Replies, text: &str) {
    let mut message = Reply::new();
    let _ = message.push_str(text);
    let _ = replies.try_send(message);
}

fn reply_error(replies: &Replies, text: &str, code: CommandResult) {
    let mut message = Reply::new();
    json::error(text, code, &mut message);
    let _ = replies.try_send(message);
}

/// Handles a text message, see `control`. Errors close the connection.
async fn handle_message(
    payload: &[u8],
    session: &Session,
    remote: &WebRemote,
    motion: &MotionObserver,
    random: fn(&mut [u8]),
    replies: &Replies,
) -> Result<(), ServerError> {
    session.last_message.set(Instant::now());

    let Some(command) = core::str::from_utf8(payload).ok().and_then(control::parse) else {
        let code = core::str::from_utf8(payload).map_or(CommandResult::Unsupported, control::refusal);
        reply_error(replies, "unknown message", code);
        return Ok(());
    };

    match command {
        Command::Ping => {}
        // The user's consent instead of the code
        Command::Auth { code: None, app, ask, take, remote: _ } => {
            let Some((id, _)) = &session.paired else {
                reply_error(replies, "unknown message", CommandResult::Invalid);
                return Ok(());
            };
            let who = Who { app, remote: None, take };
            let answer = consent(session, id, who, ask, random, remote, motion).await;
            reply_surely(replies, &answer).await;
        }
        Command::Auth { code: Some(code), app, take, remote: part_of, .. } => {
            let Some(expected) = control::code() else {
                reply(replies, r#"{"type":"auth","ok":false,"reason":"disabled"}"#);
                return Ok(());
            };
            if control::code_matches(&expected, code) {
                match session.take_control(Who { app, remote: part_of, take }, remote, motion).await {
                    // Waits for room: a dropped "ok" left the client thinking
                    // it had no control while the machine listed it in control
                    Ok(()) => reply_surely(replies, r#"{"type":"auth","ok":true}"#).await,
                    Err(reason) => {
                        let mut text: Reply = String::new();
                        let _ = write!(text, r#"{{"type":"auth","ok":false,"reason":"{}"}}"#, reason);
                        reply(replies, &text);
                    }
                }
            } else {
                let failures = session.failures.get() + 1;
                session.failures.set(failures);
                warn!("Wrong control code from client {}", session.id);
                // Slows down guessing
                Timer::after(Duration::from_secs(1)).await;
                reply(replies, r#"{"type":"auth","ok":false,"reason":"code"}"#);
                if failures >= control::MAX_CODE_FAILURES {
                    return Err(ServerError::Protocol("too many wrong control codes"));
                }
            }
        }
        // Anyone with the access key can stop the machine, also without
        // control: a second phone, or the viewer before it is unlocked
        Command::Stop => {
            if !session.in_control() {
                info!("Client {} stopped the machine without control", session.id);
            }
            if let Err(reason) = forward_command(remote, Command::Stop).await {
                warn!("Stop rejected: {:?}", reason);
                reply_error(replies, "command rejected", reason.into());
            }
        }
        // It takes its question back
        Command::Release if session.asked.take().is_some() => {
            reply_surely(replies, r#"{"type":"control","state":"released"}"#).await;
        }
        // Moves keep coming at up to 20/s from a client that just lost control:
        // answering each filled the reply queue
        Command::Move(_) if !session.may_operate(motion, remote) => {}
        _ if !session.in_control() => {
            reply_error(replies, "not in control", CommandResult::NotInControl);
        }
        // What moves without anyone in control has nobody to stop it when it
        // goes wrong. An older M5 remote does this around every change, and an
        // M5 remote goes on operating.
        Command::Release => {
            let who = session.who.get();
            if session.operates() && who.remote.is_none() && who.app != App::Other {
                remote.lost().await;
            }
            session.release_control();
            if let Some((app, _)) = &session.paired {
                machine::shared().access.withdraw(app);
            }
            info!("Client {} released control", session.id);
            reply_surely(replies, r#"{"type":"control","state":"released"}"#).await;
        }
        // Someone else operates: pausing is fine, changing is not. An older M5
        // remote is one of those for its own Torque settings.
        Command::Play(_) | Command::Resume | Command::Set { .. } | Command::Limits(_) | Command::Tuning { .. }
        | Command::Torque(_) | Command::Tracking(_)
            if !session.may_operate(motion, remote)
                && !(session.who.get().is_older_app() && matches!(command, Command::Torque(_) | Command::Tracking(_))) =>
        {
            reply_error(replies, "not in control", CommandResult::NotInControl);
        }
        Command::SavePreset { pattern, .. } if pattern >= pattern_list().len() => {
            reply_surely(replies, r#"{"type":"preset","ok":false,"reason":"invalid"}"#).await;
        }
        Command::SavePreset { slot, pattern } => {
            let snapshot = crate::presets::Snapshot::new(pattern as u8, &remote.status().pattern, ossm::tracking::enabled(), ossm::tracking::settings());
            crate::presets::set(slot, Some(snapshot));
            info!("Client {} saved preset {}", session.id, slot + 1);
            preset_reply(replies, crate::persist::preset(slot, crate::persist::still(motion, remote))).await;
        }
        Command::ClearPreset { slot } => {
            crate::presets::set(slot, None);
            preset_reply(replies, crate::persist::preset(slot, crate::persist::still(motion, remote))).await;
        }
        Command::Limits(update) => match crate::limits::change(update, motion, remote) {
            Ok(()) => {
                // The machine already keeps to a lower limit; also lower the
                // settings, so `state` shows what it really does
                let state = remote.status().pattern;
                let limited = state.limited();
                for (now, then, update) in [
                    (state.speed, limited.speed, PatternUpdate::Speed(limited.speed)),
                    (state.depth, limited.depth, PatternUpdate::Depth(limited.depth)),
                    (state.stroke, limited.stroke, PatternUpdate::Stroke(limited.stroke)),
                ] {
                    if then < now {
                        let _ = remote.send(update).await;
                    }
                }
                session.claim();
                reply_surely(replies, r#"{"type":"limits","ok":true}"#).await
            }
            Err(reason) => {
                let mut text: Reply = String::new();
                let _ = write!(text, r#"{{"type":"limits","ok":false,"reason":"{}"}}"#, reason);
                reply_surely(replies, &text).await;
            }
        },
        // A running pattern starts over with it (see the pattern runner)
        Command::Torque(on) => {
            if ossm::tracking::set_enabled(on) {
                info!("Torque {}", if on { "on" } else { "off" });
            }
            if session.may_operate(motion, remote) {
                session.claim();
            }
            reply_surely(replies, r#"{"type":"torque","ok":true}"#).await;
        }
        // Applies live: the motion controller reads the settings every update
        Command::Tracking(update) => {
            let response = if ossm::tracking::configure(update.apply(ossm::tracking::settings())) {
                if session.may_operate(motion, remote) {
                    session.claim();
                }
                r#"{"type":"tracking","ok":true}"#
            } else {
                r#"{"type":"tracking","ok":false}"#
            };
            reply_surely(replies, response).await;
        }
        // The motion controller applies each setting where it is safe
        Command::Tuning { update, save } => {
            let response = if ossm::tuning::configure(update.apply(ossm::tuning::settings())) {
                info!("Tuning: {:?}", ossm::tuning::settings());
                session.claim();
                if !save {
                    r#"{"type":"tuning","ok":true}"#
                } else if crate::persist::tuning(&ossm::tuning::save(), crate::persist::still(motion, remote)).is_ok() {
                    r#"{"type":"tuning","ok":true,"saved":true}"#
                } else {
                    r#"{"type":"tuning","ok":false,"reason":"store_failed"}"#
                }
            } else {
                r#"{"type":"tuning","ok":false}"#
            };
            reply_surely(replies, response).await;
        }
        // It moves nothing: also while another one operates
        Command::Name(name) => {
            let response = if machine::shared().rename(name) {
                info!("Now called {}", machine::shared().name());
                r#"{"type":"name","ok":true}"#
            } else {
                r#"{"type":"name","ok":false,"reason":"invalid"}"#
            };
            reply_surely(replies, response).await;
        }
        // It would lock out the others: only for who has the shared key
        Command::SetCode(_) if session.paired.is_some() => {
            reply_error(replies, "not in control", CommandResult::NotInControl);
        }
        Command::SetCode(code) => {
            // Storing the code pauses the motion core briefly
            let moving = matches!(motion.state().phase, MotionPhase::Moving | MotionPhase::Stopping);
            let result = if moving { Err("moving") } else { control::change_code(code) };
            match result {
                Ok(()) => reply_surely(replies, r#"{"type":"code","ok":true}"#).await,
                Err(reason) => {
                    let mut text: Reply = String::new();
                    let _ = write!(text, r#"{{"type":"code","ok":false,"reason":"{}"}}"#, reason);
                    reply_surely(replies, &text).await;
                }
            }
        }
        Command::Update { size, sha256 } => {
            let motor_off = motion.state().phase == MotionPhase::Disabled;
            match update::announce(size, sha256, motor_off, random) {
                Ok(token) => {
                    info!("Firmware update of {} bytes announced by client {}", size, session.id);
                    let mut text: Reply = String::new();
                    let _ = write!(text, r#"{{"type":"update","ok":true,"token":"{}"}}"#, token);
                    reply_surely(replies, &text).await;
                }
                Err(refusal) => {
                    let mut text: Reply = String::new();
                    let _ = write!(text, r#"{{"type":"update","ok":false,"reason":"{}"}}"#, refusal.reason());
                    reply_surely(replies, &text).await;
                }
            }
        }
        Command::Play(pattern) if pattern >= pattern_list().len() => {
            reply_error(replies, "unknown pattern", CommandResult::Invalid);
        }
        command => {
            let pauses = command == Command::Pause;
            let played = if let Command::Play(pattern) = command { Some(pattern) } else { None };
            match forward_command(remote, command).await {
                Ok(()) => {
                    if let Some(pattern) = played {
                        machine::shared().choose_pattern(pattern);
                    }
                    if !pauses {
                        session.claim();
                    }
                }
                Err(reason) => {
                    warn!("Web command rejected: {:?}", reason);
                    reply_error(replies, "command rejected", reason.into());
                }
            }
        }
    }
    Ok(())
}

/// A paired app wants control: it has the user's consent, or the question goes
/// to the remote. [`heartbeat_loop`] passes on the answer; this is the answer
/// for now.
async fn consent(
    session: &Session,
    id: &AppId,
    who: Who,
    ask: bool,
    random: fn(&mut [u8]),
    remote: &WebRemote,
    motion: &MotionObserver,
) -> Reply {
    let access = &machine::shared().access;
    let now = Instant::now();
    let reason = if control::code().is_none() {
        "disabled"
    } else if session.in_control() || access.granted(id) {
        session.take_control(who, remote, motion).await.err().unwrap_or("")
    } else if !ask {
        "consent"
    } else if session.asked.borrow().is_some() {
        "asked"
    } else if who.take.is_none() && control::controller().is_some() {
        // Asking for what the user can not give would only cost them a press
        "busy"
    } else {
        let mut number = [0; 4];
        random(&mut number);
        match access.ask_control(id, access::request_number(number), now) {
            Ok(asked) => {
                info!("Client {} asks for control", session.id);
                session.asked.replace(Some((asked, who)));
                "asked"
            }
            Err(refusal) => refusal.name(),
        }
    };
    let mut text: Reply = String::new();
    let _ = match reason {
        "" => text.push_str(r#"{"type":"auth","ok":true}"#).map_err(|_| core::fmt::Error),
        "asked" => {
            let seconds = access.shown(now).seconds;
            write!(text, r#"{{"type":"auth","ok":false,"reason":"asked","seconds":{}}}"#, seconds)
        }
        reason => write!(text, r#"{{"type":"auth","ok":false,"reason":"{}"}}"#, reason),
    };
    text
}

async fn preset_reply(replies: &Replies, result: Result<(), &'static str>) {
    match result {
        Ok(()) => reply_surely(replies, r#"{"type":"preset","ok":true}"#).await,
        Err(reason) => {
            let mut text: Reply = String::new();
            let _ = write!(text, r#"{{"type":"preset","ok":false,"reason":"{}"}}"#, reason);
            reply_surely(replies, &text).await;
        }
    }
}

/// BLE can leave the machine in the built-in Idle mode. Only a new
/// target, pattern or setting should enter pattern mode again. Leave
/// recovery OTA and diagnostics available even if no mode is running.
async fn forward_command(remote: &WebRemote, command: Command<'_>) -> Result<(), Rejected> {
    if matches!(command, Command::Play(_) | Command::Move(_) | Command::Set { .. })
        && remote.status().mode == ModeKey::Idle
    {
        if ossm::fault::raised().is_some() {
            return Err(Rejected::NotAccepted);
        }
        remote.switch(OssmMode::Patterns).await?;
    }
    match command {
        Command::Play(pattern) => remote.send(PatternEvent::Play(pattern)).await,
        Command::Pause => remote.send(PatternEvent::Pause).await,
        Command::Resume => remote.send(PatternEvent::Resume).await,
        Command::Stop if remote.status().mode == ModeKey::Idle => Ok(()),
        Command::Stop => remote.send(PatternEvent::Stop).await,
        Command::Move(position) => remote.send(PatternAction::Move(position)).await,
        Command::Set { speed, depth, stroke, sensation, acceleration } => {
            if let Some(value) = acceleration {
                remote.send(PatternAction::ManualAcceleration(value)).await?;
            }
            for update in [
                speed.map(PatternUpdate::Speed),
                depth.map(PatternUpdate::Depth),
                stroke.map(PatternUpdate::Stroke),
                sensation.map(PatternUpdate::Sensation),
            ].into_iter().flatten() {
                remote.send(update).await?;
            }
            Ok(())
        }
        _ => Err(Rejected::NotAccepted),
    }
}

fn machine_status(motion: &MotionObserver, remote: &WebRemote) -> MachineStatus {
    machine::shared().status(remote.status().engine, motion.state().phase)
}

/// The last `machine` message a client got.
#[derive(Default)]
struct Shown {
    last: Option<MachineStatus>,
    seq: u32,
    /// Checks since then
    ticks: u64,
}

impl Shown {
    /// Call every [`STATE_CHECK_INTERVAL_MS`]: whether it is time for the next.
    fn due(&mut self, status: &MachineStatus) -> bool {
        self.ticks += 1;
        self.last.as_ref() != Some(status) || self.ticks >= STATE_RESEND_INTERVAL_MS / STATE_CHECK_INTERVAL_MS
    }

    /// Writes the next message.
    fn machine<const N: usize>(&mut self, status: &MachineStatus, session: &Session, out: &mut String<N>) {
        self.last = Some(*status);
        self.seq = self.seq.wrapping_add(1);
        self.ticks = 0;
        let you = status.operator == Some(session.client());
        json::machine(status, machine::shared().boot(), self.seq, you, out);
    }
}

/// Tells the client what the machine is doing, then streams motion samples,
/// pattern state and machine status
#[allow(clippy::too_many_arguments)]
async fn write_loop(
    writer: &mut TcpWriter<'_>,
    send: &mut Cipher,
    samples: &mut MotionSampleSubscriber,
    motion: &MotionObserver,
    remote: &WebRemote,
    pong: &PongSignal,
    session: &Session,
    replies: &Replies,
) -> Result<(), ServerError> {
    let mut state_ticker = Ticker::every(Duration::from_millis(STATE_CHECK_INTERVAL_MS));
    let resend_every = STATE_RESEND_INTERVAL_MS / STATE_CHECK_INTERVAL_MS;
    let mut ticks_since_state = u64::MAX;
    let mut ticks_since_status = u64::MAX;
    let mut last_state: Option<(EnginePhase, PatternState, bool, ossm::tracking::Settings, ossm::tracking::Status)> = None;
    let mut last_status: Option<json::StatusKey> = None;
    let mut last_limits: Option<ossm::safety::SafetyLimits> = None;
    let mut last_tuning: Option<(ossm::tuning::Settings, ossm::tuning::Status, Option<ossm::tuning::Saved>)> = None;
    let mut last_presets: Option<u32> = None;
    let mut last_name = machine::shared().name();
    let mut shown = Shown::default();
    let mut message: Message = String::new();
    let mut buf = [0u8; MAX_MESSAGE + TAG_LENGTH];

    // What the machine is doing, before anything else, and its settings
    shown.machine(&machine_status(motion, remote), session, &mut message);
    send_text(writer, send, &mut buf, &message).await?;
    let status = remote.status();
    json::state(status.engine, &status.pattern, &mut message);
    send_text(writer, send, &mut buf, &message).await?;

    // What the previous run logged last (e.g. one that hung and was restarted
    // by the watchdog), in parts that fit a message
    let mut rest = crate::diagnostics::previous_log();
    let mut part = 0u32;
    while !rest.is_empty() {
        let mut take = rest.len().min(BOOT_LOG_PART);
        while !rest.is_char_boundary(take) {
            take -= 1;
        }
        message.clear();
        let _ = write!(message, r#"{{"type":"bootlog","part":{},"text":""#, part);
        json::push_escaped(&mut message, &rest[..take]);
        let _ = message.push_str(r#""}"#);
        send_text(writer, send, &mut buf, &message).await?;
        rest = &rest[take..];
        part += 1;
    }

    loop {
        // `select4` takes the first ready branch, so the order is the priority.
        // Motion samples come last: at 100 per second they are ready whenever
        // sending is a little slow (e.g. WiFi sharing the radio with
        // Bluetooth), and first they starved replies ("ok", "control lost")
        // and the state and status messages completely.
        match select4(
            replies.receive(),
            state_ticker.next(),
            pong.wait(),
            samples.next_message(),
        )
        .await
        {
            Either4::Fourth(WaitResult::Message(sample)) => {
                json::motion(&sample, motion.state().torque, &mut message);
                send_text(writer, send, &mut buf, &message).await?;
            }
            Either4::Fourth(WaitResult::Lagged(missed)) => {
                debug!("Telemetry client lagging, skipped {} samples", missed);
            }
            Either4::Second(()) => {
                let machine = machine_status(motion, remote);
                if shown.due(&machine) {
                    shown.machine(&machine, session, &mut message);
                    send_text(writer, send, &mut buf, &message).await?;
                }
                let status = remote.status();
                // A new Torque phase or setting is sent right away too
                let current = (status.engine, status.pattern, ossm::tracking::enabled(), ossm::tracking::settings(), ossm::tracking::status());
                ticks_since_state = ticks_since_state.saturating_add(1);
                if last_state != Some(current) || ticks_since_state >= resend_every {
                    json::state(current.0, &current.1, &mut message);
                    send_text(writer, send, &mut buf, &message).await?;
                    last_state = Some(current);
                    ticks_since_state = 0;
                }

                let status = json::Status {
                    motion: motion.state(),
                    homing: ossm::homing::info(),
                    fault: ossm::fault::raised(),
                    uptime_ms: Instant::now().as_millis(),
                    clients: CLIENTS.load(Ordering::Relaxed),
                    control: match control::controller() {
                        None => "free",
                        Some(id) if id == session.id => "you",
                        Some(_) => "other",
                    },
                };
                // Sent once on connect, then when they change
                let limits = ossm::safety::limits();
                if last_limits != Some(limits) {
                    json::limits(&limits, &mut message);
                    send_text(writer, send, &mut buf, &message).await?;
                    last_limits = Some(limits);
                }
                let tuning = (ossm::tuning::settings(), ossm::tuning::status(), ossm::tuning::saved());
                if last_tuning != Some(tuning) {
                    json::tuning(&tuning.0, &tuning.1, tuning.2.map(|s| s.settings), &mut message);
                    send_text(writer, send, &mut buf, &message).await?;
                    last_tuning = Some(tuning);
                }
                let name = machine::shared().name();
                if last_name != name {
                    json::name(&name, &mut message);
                    send_text(writer, send, &mut buf, &message).await?;
                    last_name = name;
                }
                let presets = crate::presets::version();
                if last_presets != Some(presets) {
                    last_presets = Some(presets);
                    for (slot, preset) in crate::presets::all().iter().enumerate() {
                        json::preset(slot, preset, &mut message);
                        send_text(writer, send, &mut buf, &message).await?;
                    }
                }

                ticks_since_status = ticks_since_status.saturating_add(1);
                if last_status != Some(status.key()) || ticks_since_status >= resend_every {
                    json::status(&status, &mut message);
                    send_text(writer, send, &mut buf, &message).await?;
                    last_status = Some(status.key());
                    ticks_since_status = 0;
                }
            }
            Either4::Third(payload) => {
                send_frame(writer, OPCODE_PONG, &payload).await?;
            }
            Either4::First(text) => {
                send_text(writer, send, &mut buf, &text).await?;
            }
        }
    }
}

/// Sends `text` encrypted, using `buf` as scratch space
async fn send_text(
    writer: &mut TcpWriter<'_>,
    send: &mut Cipher,
    buf: &mut [u8; MAX_MESSAGE + TAG_LENGTH],
    text: &str,
) -> Result<(), ServerError> {
    let len = text.len().min(MAX_MESSAGE);
    buf[..len].copy_from_slice(&text.as_bytes()[..len]);
    send_sealed(writer, send, buf, len).await
}

/// Encrypts `buf[..len]` in place and sends it as one binary frame. `buf`
/// needs [`TAG_LENGTH`] spare bytes.
async fn send_sealed(
    writer: &mut TcpWriter<'_>,
    send: &mut Cipher,
    buf: &mut [u8],
    len: usize,
) -> Result<(), ServerError> {
    let sealed = send
        .seal(buf, len)
        .ok_or(ServerError::Protocol("could not encrypt"))?;
    send_frame(writer, OPCODE_BINARY, &buf[..sealed]).await
}

/// Sends a single unmasked, unfragmented frame
async fn send_frame(
    writer: &mut TcpWriter<'_>,
    opcode: u8,
    payload: &[u8],
) -> Result<(), ServerError> {
    let mut header = [0u8; 4];
    header[0] = 0x80 | opcode; // FIN + opcode
    let header_len = if payload.len() < 126 {
        header[1] = payload.len() as u8;
        2
    } else if payload.len() <= u16::MAX as usize {
        header[1] = 126;
        header[2..4].copy_from_slice(&(payload.len() as u16).to_be_bytes());
        4
    } else {
        return Err(ServerError::Protocol("frame too large"));
    };

    write_all(writer, &header[..header_len]).await?;
    write_all(writer, payload).await
}

async fn write_all(writer: &mut TcpWriter<'_>, mut buf: &[u8]) -> Result<(), ServerError> {
    while !buf.is_empty() {
        let n = writer.write(buf).await?;
        if n == 0 {
            return Err(ServerError::Closed);
        }
        buf = &buf[n..];
    }
    Ok(())
}

async fn write_all_socket(socket: &mut TcpSocket<'_>, mut buf: &[u8]) -> Result<(), ServerError> {
    while !buf.is_empty() {
        let n = socket.write(buf).await?;
        if n == 0 {
            return Err(ServerError::Closed);
        }
        buf = &buf[n..];
    }
    Ok(())
}

async fn read_exact(reader: &mut TcpReader<'_>, buf: &mut [u8]) -> Result<(), ServerError> {
    let mut offset = 0;
    while offset < buf.len() {
        let n = reader.read(&mut buf[offset..]).await?;
        if n == 0 {
            return Err(ServerError::Closed);
        }
        offset += n;
    }
    Ok(())
}

fn find(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::task::{Context, Waker};
    use embassy_time::MockDriver;
    use modes::machine::{MachineState, operator_name};
    use modes::{Modes, RemoteId, Scope, SupervisorCell, patterns};
    use ossm::{MechanicalConfig, MotionChannels, MotionLimits};
    use pattern_engine::PatternEngine;
    use core::future::Future;
    use core::pin::pin;
    use std::boxed::Box;
    use std::string::{String as StdString, ToString};

    fn session(id: usize) -> Session {
        Session::new(id, None)
    }

    /// Messages of clients against the real supervisor, pattern engine and
    /// motion controller: who operates, and the codes of errors.
    #[test]
    fn who_operates_the_machine() {
        let _guard = control::ONE_CONTROLLER.lock().unwrap_or_else(|e| e.into_inner());
        let (receiver, motion_observer, motion) = Box::leak(Box::new(MotionChannels::new())).split();
        let (runner, _, sender) = Box::leak(Box::new(PatternEngine::new())).split();
        let board = sim_board::SimBoard::new(
            sim_motor::SimMotor::new(),
            Box::leak(Box::new(MechanicalConfig::default())),
        );
        let mut controller = receiver.into_controller(board, MotionLimits::default(), 0.01);
        let modes = Modes::new().mode(OssmMode::Patterns, patterns).start_in(OssmMode::Patterns);
        let (supervisor, remotes) = Box::leak(Box::new(SupervisorCell::new())).init(modes, sender);
        let remote = remotes.handle(RemoteId::Web, Scope::new().sends::<modes::PatternInput>().switches_modes());
        control::init(Some(*b"123456"), None);

        let scenario = async {
            let (one, two) = (session(0), session(1));
            let replies = Replies::new();
            // One message; the answer, if any
            let send = async |session: &Session, text: &str| -> StdString {
                handle_message(text.as_bytes(), session, &remote, &motion_observer, |_| {}, &replies).await.unwrap();
                Timer::after_millis(50).await;
                replies.try_receive().map(|reply| reply.as_str().to_string()).unwrap_or_default()
            };
            let operator = || operator_name(machine::shared().operator());
            let m5 = Client::M5([1; 6]);

            let error = |text: &str, code: &str| std::format!(r#"{{"type":"error","message":"{text}","code":"{code}"}}"#);
            assert_eq!(send(&two, r#"{"type":"play","pattern":1}"#).await, error("not in control", "not_in_control"));
            assert_eq!(send(&two, r#"{"type":"explode"}"#).await, error("unknown message", "unsupported"));
            assert_eq!(send(&two, r#"{"type":"set","speed":"fast"}"#).await, error("unknown message", "invalid"));
            // Stopping needs no control, and makes nobody the operator
            assert_eq!(send(&two, r#"{"type":"stop"}"#).await, "");
            assert_eq!(operator(), "free");

            // In control: the operator while nobody else is
            machine::shared().claim(m5);
            let ok = r#"{"type":"auth","ok":true}"#;
            assert_eq!(send(&one, r#"{"type":"auth","code":"123456","client":"ost"}"#).await, ok);
            assert_eq!(operator(), "m5");
            machine::shared().release(m5);
            assert_eq!(operator(), "ost");

            assert_eq!(send(&one, r#"{"type":"play","pattern":99}"#).await, error("unknown pattern", "invalid"));
            // An M5 operates: its control is over
            machine::shared().claim(m5);
            let _ = embassy_time::with_timeout(Duration::from_secs(1), heartbeat_loop(&one, &remote, &motion_observer, &replies)).await;
            assert_eq!(replies.try_receive().unwrap().as_str(), r#"{"type":"control","state":"taken","by":"m5"}"#);
            assert_eq!(control::controller(), None);
            // This older one gets it back, beside the M5: pausing does not take
            // over at standstill, a setting does
            assert_eq!(send(&one, r#"{"type":"auth","code":"123456","client":"ost"}"#).await, ok);
            send(&one, r#"{"type":"pause"}"#).await;
            assert_eq!(operator(), "m5");
            send(&one, r#"{"type":"set","speed":0.2}"#).await;
            assert_eq!(machine::shared().operator(), Some(Client::Web { id: 0, app: App::Ost }));

            // Playing: reported, and what a remote would start later
            assert_eq!(send(&one, r#"{"type":"play","pattern":5}"#).await, "");
            Timer::after_millis(500).await;
            let status = machine_status(&motion_observer, &remote);
            assert_eq!((status.state, status.pattern, status.fault), (MachineState::Active, 5, None));
            send(&two, r#"{"type":"stop"}"#).await;
            Timer::after_millis(1000).await;
            let status = machine_status(&motion_observer, &remote);
            assert_eq!((status.state, status.pattern, status.moving), (MachineState::Ready, 5, false));
            assert_eq!(operator(), "ost");

            // It says it is something else: still one operator
            assert_eq!(send(&one, r#"{"type":"auth","code":"123456","client":"viewer"}"#).await, ok);
            assert_eq!(operator(), "viewer");
            let released = r#"{"type":"control","state":"released"}"#;
            assert_eq!(send(&one, r#"{"type":"release"}"#).await, released);
            assert_eq!(operator(), "free");
            // An older client does not say what it is
            assert_eq!(send(&two, r#"{"type":"auth","code":"123456"}"#).await, ok);
            assert_eq!(operator(), "app");

            // Went quiet: control and the operator are gone
            let quiet = heartbeat_loop(&two, &remote, &motion_observer, &replies);
            let _ = embassy_time::with_timeout(Duration::from_secs(3), quiet).await;
            assert_eq!(replies.try_receive().unwrap().as_str(), r#"{"type":"control","state":"lost"}"#);
            assert_eq!((operator(), control::controller()), ("free", None));
            assert_eq!(send(&two, r#"{"type":"torque","on":true}"#).await, error("not in control", "not_in_control"));

            // ---- Clients that know about taking over ----
            let ost = |take: bool| std::format!(r#"{{"type":"auth","code":"123456","client":"ost","take":{take}}}"#);
            let viewer = |take: bool| std::format!(r#"{{"type":"auth","code":"123456","client":"viewer","take":{take}}}"#);
            let busy = r#"{"type":"auth","ok":false,"reason":"busy"}"#;
            let not_in_control = error("not in control", "not_in_control");
            let engine = || remote.status().engine;
            // Connecting takes nothing from the M5, also at standstill
            machine::shared().claim(m5);
            assert_eq!(send(&one, &ost(false)).await, busy);
            assert_eq!((operator(), control::controller()), ("m5", None));
            // The M5 moves it; taking over pauses that first
            remote.send(PatternUpdate::Speed(0.3)).await.unwrap();
            remote.send(PatternUpdate::Depth(0.8)).await.unwrap();
            remote.send(PatternUpdate::Stroke(0.7)).await.unwrap();
            remote.send(PatternEvent::Play(0)).await.unwrap();
            Timer::after_millis(1500).await;
            assert_eq!(engine(), EnginePhase::Playing(0));
            assert_eq!(send(&one, &ost(false)).await, busy);
            assert_eq!(engine(), EnginePhase::Playing(0));
            assert_eq!(send(&one, &ost(true)).await, ok);
            let status = machine_status(&motion_observer, &remote);
            assert_eq!((status.state, status.moving, operator()), (MachineState::Paused, false, "ost"));
            assert_eq!(send(&one, r#"{"type":"play","pattern":0}"#).await, "");
            Timer::after_millis(300).await;
            assert_eq!(engine(), EnginePhase::Playing(0));

            // From another app, which hears it and can do nothing any more
            assert_eq!(send(&two, &viewer(false)).await, busy);
            assert_eq!(send(&two, &viewer(true)).await, ok);
            assert_eq!((engine(), operator()), (EnginePhase::Paused(0), "viewer"));
            assert_eq!(send(&one, r#"{"type":"play","pattern":0}"#).await, not_in_control);
            assert_eq!(send(&one, r#"{"type":"set","speed":1}"#).await, not_in_control);
            let _ = embassy_time::with_timeout(Duration::from_secs(1), heartbeat_loop(&one, &remote, &motion_observer, &replies)).await;
            assert_eq!(replies.try_receive().unwrap().as_str(), r#"{"type":"control","state":"taken","by":"viewer"}"#);
            assert_eq!((control::controller(), operator()), (Some(1), "viewer"));

            // The connection of an M5 remote is that remote: its Torque
            // settings while it operates, and it goes on afterwards
            assert_eq!(send(&two, r#"{"type":"release"}"#).await, released);
            machine::shared().claim(m5);
            remote.send(PatternEvent::Play(0)).await.unwrap();
            Timer::after_millis(300).await;
            let part = r#"{"type":"auth","code":"123456","client":"m5","remote":"010101010101","take":false}"#;
            assert_eq!(send(&one, part).await, ok);
            assert_eq!(operator(), "m5");
            assert_eq!(send(&one, r#"{"type":"tracking","output":80}"#).await, r#"{"type":"tracking","ok":true}"#);
            assert_eq!(send(&one, r#"{"type":"release"}"#).await, released);
            assert_eq!((engine(), operator(), control::controller()), (EnginePhase::Playing(0), "m5", None));
            // That of another remote is not
            assert_eq!(send(&one, &part.replace("0101010101", "0202020202")).await, busy);
            // An older remote says nothing about itself: only Torque, and it
            // does not become the operator
            assert_eq!(send(&one, r#"{"type":"auth","code":"123456"}"#).await, ok);
            assert_eq!(send(&one, r#"{"type":"tracking","output":90}"#).await, r#"{"type":"tracking","ok":true}"#);
            assert_eq!(send(&one, r#"{"type":"play","pattern":3}"#).await, not_in_control);
            assert_eq!(send(&one, r#"{"type":"release"}"#).await, released);
            assert_eq!((engine(), operator()), (EnginePhase::Playing(0), "m5"));

            // What it moved itself does not go on without anyone
            assert_eq!(send(&one, &viewer(true)).await, ok);
            send(&one, r#"{"type":"play","pattern":0}"#).await;
            Timer::after_millis(300).await;
            assert_eq!(engine(), EnginePhase::Playing(0));
            assert_eq!(send(&one, r#"{"type":"release"}"#).await, released);
            Timer::after_millis(300).await;
            assert_eq!((engine(), operator()), (EnginePhase::Paused(0), "free"));
        };
        let mut motor = pin!(async {
            let mut tick = Ticker::every(Duration::from_millis(10));
            loop {
                controller.update().await.unwrap();
                tick.next().await;
            }
        });
        let mut run = pin!(supervisor.run(motion, runner));
        let mut scenario = pin!(scenario);
        let mut cx = Context::from_waker(Waker::noop());
        for _ in 0..10_000 {
            assert!(motor.as_mut().poll(&mut cx).is_pending());
            assert!(run.as_mut().poll(&mut cx).is_pending());
            if scenario.as_mut().poll(&mut cx).is_ready() {
                return;
            }
            MockDriver::get().advance(Duration::from_millis(5));
        }
        panic!("scenario stalled at {:?}", remote.status());
    }

    #[test]
    fn machine_messages_on_change_and_every_second() {
        let session = session(3);
        session.who.set(Who { app: App::Viewer, ..Who::UNKNOWN });
        let ready = MachineStatus {
            state: MachineState::Ready,
            moving: false,
            homed: false,
            fault: None,
            operator: Some(Client::Web { id: 2, app: App::Viewer }),
            pattern: 0,
        };
        let mut shown = Shown::default();
        let mut out: Message = String::new();
        shown.machine(&ready, &session, &mut out);
        // Another viewer operates, not this one
        assert!(out.contains(r#""seq":1,"#) && out.contains(r#""operator":"viewer","you":false"#), "{out}");
        for _ in 0..9 {
            assert!(!shown.due(&ready));
        }
        assert!(shown.due(&ready), "a second later");
        shown.machine(&ready, &session, &mut out);
        assert!(out.contains(r#""seq":2,"#), "{out}");
        let mine = MachineStatus { operator: Some(session.client()), ..ready };
        assert!(shown.due(&mine), "at once");
        shown.machine(&mine, &session, &mut out);
        assert!(out.contains(r#""seq":3,"#) && out.contains(r#""you":true"#), "{out}");
    }

    #[test]
    fn accept_key_matches_rfc6455_example() {
        assert_eq!(
            websocket_accept_key("dGhlIHNhbXBsZSBub25jZQ==").as_str(),
            "s3pPLMBiTxaQ9kYGzzhZRbK+xOo="
        );
    }
}
