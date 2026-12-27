//! WiFi station + network stack for the web telemetry server (`websocket` feature).
//!
//! The WiFi mode comes from, in order:
//! 1. what a remote sent over BLE (stored in flash, see `wifi_store`)
//! 2. `OSSM_WIFI_SSID` / `OSSM_WIFI_PASSWORD` at build time
//! 3. otherwise direct: no WiFi, ESP-NOW on the default channel
//!
//! Remotes may change it while the machine is not moving, for
//! [`PROVISIONING_WINDOW`] after boot and whenever it is not on the home WiFi.
//! New settings are a trial: `ble_remote::wifi_plan` decides what comes next,
//! and the tasks here carry it out.

use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use ble_remote::provisioning::{self, WifiMode};
use ble_remote::wifi_plan::{Doing, Next, Plan};
use ble_remote::wifi_record::{Network as KnownNetwork, WifiChoice};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, Either4, select, select4};
use embassy_net::{DhcpConfig, Runner, Stack, StackResources};
use embassy_time::{Duration, Instant, TimeoutError, Timer, with_timeout};
use esp_hal::rng::{Rng, Trng};
use esp_radio::esp_now::EspNowManager;
use esp_radio::wifi::event::{EventExt, StaDisconnected};
use esp_radio::wifi::{
    AuthMethod, ClientConfig, ModeConfig, PowerSaveMode, ScanConfig, WifiController, WifiDevice,
    WifiEvent, WifiStaState,
};
use heapless::String;
use log::{error, info, warn};
use ossm::motion::{MotionObserver, MotionPhase};
use ossm::OssmMode;
use ossm::access::{AppName, PairedApp};
use ossm::machine::{self, LinkRequest};
use ossm::platform::RemoteHandle;
use web_telemetry::{AccessKey, MachineInfo, Security, presets::Snapshot};

use crate::mk_static;
use crate::wifi_store::WifiStore;

/// How long after boot remotes may change the WiFi settings.
const PROVISIONING_WINDOW: Duration = Duration::from_secs(120);
/// Sent to the DHCP server and answered over mDNS: the viewer is at
/// `http://ossm.local/`.
const HOSTNAME: &str = "ossm";
/// The channel ESP-NOW uses without WiFi, and the M5 remote's default.
const DIRECT_CHANNEL: u8 = 1;
/// How long to try joining the home WiFi before falling back to direct mode.
/// Trying keeps the radio hopping channels, which interrupts ESP-NOW.
const HOME_WIFI_TIMEOUT: Duration = Duration::from_secs(30);
/// How often an unreachable home WiFi is tried again
const HOME_RETRY_INTERVAL: Duration = Duration::from_secs(120);
/// How long one connection attempt may take.
const CONNECT_ATTEMPT_TIMEOUT: Duration = Duration::from_secs(15);
/// How long the scan for the home WiFi may take.
const SCAN_TIMEOUT: Duration = Duration::from_secs(10);

/// How long new settings may take until the machine has an address.
const TRIAL_TIMEOUT: Duration = Duration::from_secs(40);
/// The network refuses, e.g. because of a wrong password: no use in going on
const TRIAL_ATTEMPTS: u32 = 3;
/// How long a failed trial is reported before going back
const TRIAL_REPORT: Duration = Duration::from_secs(3);
/// How long the setup waits for (other) settings
const SETUP_TIMEOUT: Duration = Duration::from_secs(180);
/// Time for the answer to a remote, before the channel changes
const REQUEST_DELAY: Duration = Duration::from_millis(400);

/// Sockets for the telemetry server plus one for DHCP.
const SOCKETS: usize = web_telemetry::SOCKETS + 1;

/// What the connection task is doing: one of the `MODE_*` values.
static MODE: AtomicU8 = AtomicU8::new(MODE_DIRECT);
const MODE_DIRECT: u8 = 0;
/// Joining or connected to the home WiFi.
const MODE_HOME: u8 = 1;
/// The home WiFi was not reachable: direct until the next restart.
const MODE_UNAVAILABLE: u8 = 2;

/// Whether remotes may change the WiFi settings right now.
static SETUP_OPEN: AtomicBool = AtomicBool::new(false);

/// The home WiFi settings came from a remote (Improv or the OSSM service)
/// this run, or a remote chose it again: once on that network, restart without Bluetooth, see
/// [`restart_after_setup_task`].
static REMOTE_SETUP: AtomicBool = AtomicBool::new(false);
/// New settings are tried: [`status_task`] leaves the reporting to
/// [`connection_task`], which stores them first.
static TRIAL: AtomicBool = AtomicBool::new(false);
/// WiFi settings from a remote wait to be stored (not while moving).
static SETTINGS_UNSAVED: AtomicBool = AtomicBool::new(false);
static RESTART_AFTER_SETUP: embassy_sync::signal::Signal<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    (),
> = embassy_sync::signal::Signal::new();
/// Time for the remote to get the result (the page's address) first
const RESTART_DELAY: Duration = Duration::from_secs(5);

fn home_mode() -> bool {
    MODE.load(Ordering::Acquire) == MODE_HOME
}

/// The stored choice, or else the one from the build.
pub fn initial_choice(store: Option<&mut WifiStore>) -> WifiChoice {
    if let Some(choice) = store.and_then(|store| store.load()) {
        info!("Using the WiFi settings from a remote");
        return choice;
    }

    match (option_env!("OSSM_WIFI_SSID"), option_env!("OSSM_WIFI_PASSWORD")) {
        (Some(ssid), password) if !ssid.is_empty() => {
            let mut home_ssid = String::new();
            let mut home_password = String::new();
            if home_ssid.push_str(ssid).is_err()
                || home_password.push_str(password.unwrap_or("")).is_err()
            {
                error!("OSSM_WIFI_SSID or OSSM_WIFI_PASSWORD is too long");
                return WifiChoice::default();
            }
            WifiMode::Home {
                ssid: home_ssid,
                password: home_password,
            }
            .into()
        }
        _ => WifiChoice::default(),
    }
}

fn client_config(ssid: &str, password: &str) -> ModeConfig {
    let auth_method = if password.is_empty() {
        AuthMethod::None
    } else {
        AuthMethod::Wpa2Personal
    };

    ModeConfig::Client(
        ClientConfig::default()
            .with_ssid(ssid.into())
            .with_password(password.into())
            .with_auth_method(auth_method),
    )
}

pub struct Network {
    pub controller: &'static mut WifiController<'static>,
    pub sta: WifiDevice<'static>,
    pub esp_now: &'static EspNowManager<'static>,
    pub plan: Plan,
    pub store: Option<WifiStore>,
    /// The stored WebSocket access key
    pub key: Option<web_telemetry::AccessKey>,
    /// The stored control code
    pub code: Option<web_telemetry::ControlCode>,
}

/// Bring up the network on the started WiFi and start the telemetry server.
pub fn start(
    spawner: &Spawner,
    network: Network,
    motion: MotionObserver,
    remote: &'static RemoteHandle<OssmMode>,
    info: MachineInfo,
) {
    let mut dhcp = DhcpConfig::default();
    dhcp.hostname = HOSTNAME.try_into().ok();

    let rng = Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;

    let (stack, runner) = embassy_net::new(
        network.sta,
        embassy_net::Config::dhcpv4(dhcp),
        mk_static!(StackResources<SOCKETS>, StackResources::new()),
        seed,
    );

    let mut store = network.store;
    let key = access_key(network.key, store.as_mut(), &motion);
    let code = control_code(network.code, store.as_mut(), &motion, &rng);
    // For changing the code later (the store only knows where it writes)
    critical_section::with(|cs| CODE_STORE.borrow(cs).set(store));
    let store = mk_static!(Option<WifiStore>, store);

    spawner.must_spawn(connection_task(
        network.controller,
        network.esp_now,
        stack,
        network.plan,
        motion.clone(),
        store,
    ));
    spawner.must_spawn(net_task(runner));
    spawner.must_spawn(status_task(stack));
    spawner.must_spawn(restart_after_setup_task(motion.clone()));
    spawner.must_spawn(provisioning_window_task(motion.clone()));
    #[cfg(feature = "indicator-ws2812b")]
    spawner.must_spawn(led_hints_task(stack));

    // Paired remotes read it over BLE (e.g. as a QR code)
    if let Ok(text) = core::str::from_utf8(&code) {
        provisioning::set_control_code(text);
    }
    machine::shared().set_access_key(key);
    machine::shared().update_link(|link| link.fixed_key = fixed_access_key().is_some());
    let key_text = web_telemetry::secure::encode_key(&key);
    provisioning::set_access_key(&key_text);
    // Whoever reads the serial log has the machine at hand anyway
    info!("WebSocket access key: {}", key_text.as_str());
    if let Ok(text) = core::str::from_utf8(&code) {
        info!("Control code: {}", text);
    }

    let stored = critical_section::with(|cs| STORED.borrow(cs).get());
    let storage = web_telemetry::Storage {
        save_limits: Some(save_limits),
        save_snapshot: Some(save_snapshot),
        save_tuning: Some(save_tuning),
        save_apps: Some(save_apps),
        save_name: Some(save_name),
        presets: stored.0,
        last: stored.1,
    };
    let security = Security {
        key,
        control_code: Some(code),
        random: fill_random,
        change_code: if fixed_control_code().is_some() { None } else { Some(change_code) },
    };
    web_telemetry::start(spawner, stack, motion, remote, info, HOSTNAME, security, storage);
}

/// The WebSocket access key: `OSSM_WS_KEY` from the build, else the stored
/// one, else a new random key that is stored for the next starts.
fn access_key(
    stored: Option<AccessKey>,
    store: Option<&mut WifiStore>,
    motion: &MotionObserver,
) -> AccessKey {
    if let Some(key) = fixed_access_key() {
        return key;
    }
    if let Some(key) = stored {
        return key;
    }

    let mut key = [0u8; 32];
    match Trng::try_new() {
        Ok(trng) => trng.read(&mut key),
        Err(_) => {
            // Not expected: the radio is running, which feeds the generator
            warn!("No true random source, the access key is only kept until restart");
            Rng::new().read(&mut key);
            return key;
        }
    }
    match store {
        // Writing parks the motion core, see `WifiStore::save`
        Some(store) if !is_moving(motion) => {
            store.save_key(&key);
        }
        _ => warn!("Could not store the new access key, a new one is made at the next start"),
    }
    key
}

/// `OSSM_WS_KEY` from the build.
fn fixed_access_key() -> Option<AccessKey> {
    let text = option_env!("OSSM_WS_KEY").filter(|text| !text.is_empty())?;
    let key = web_telemetry::secure::decode_key(text);
    if key.is_none() {
        error!("OSSM_WS_KEY is not 32 bytes in base64url, ignoring it");
    }
    key
}

/// Stores a new access key and control code, which count from the next start.
/// Everything that uses the old ones is out then; apps with a key of their own
/// stay. False: nothing changed. Only while the machine stands still.
fn renew_access(store: Option<&mut WifiStore>) -> bool {
    let (Some(store), Ok(trng)) = (store, Trng::try_new()) else { return false };
    let mut key = [0u8; 32];
    trng.read(&mut key);
    // The code first: when the power goes in between, the old key still works
    let code = fixed_control_code().is_some() || store.save_code(&random_code(&Rng::new()));
    code && store.save_key(&key)
}

/// Cryptographically secure random bytes for the WebSocket handshake
fn fill_random(buf: &mut [u8]) {
    match Trng::try_new() {
        Ok(trng) => trng.read(buf),
        Err(_) => Rng::new().read(buf),
    }
}

/// What a remote's request or new settings lead to, handled in one place.
struct Changes {
    plan: Plan,
    /// The choice still has to be stored (not while moving)
    unsaved: bool,
    /// The plan changed and nobody acted on it yet: [`wait`](Self::wait) may be
    /// dropped right after it took a request
    changed: bool,
    /// While in [`Doing::Setup`]
    setup_ends: Instant,
    store: &'static mut Option<WifiStore>,
    motion: MotionObserver,
}

impl Changes {
    /// Takes what the plan decided.
    async fn take(&mut self, next: Next) {
        match next {
            Next::Stay => {}
            Next::Go => self.changed = true,
            Next::StoreAndGo => {
                self.changed = true;
                self.unsaved = true;
            }
            Next::RestartIntoSetup => {
                info!("Restarting for new WiFi settings");
                Timer::after(REQUEST_DELAY).await;
                // The motor is off by then (see `ossm_m5_remote`); it may have
                // been started again just now
                if is_moving(&self.motion) {
                    warn!("Not restarting: the machine moves");
                    return;
                }
                crate::diagnostics::restart_into_setup();
            }
        }
    }

    /// Stores the choice, once the machine stands still.
    fn flush(&mut self) {
        if self.unsaved && !is_moving(&self.motion) {
            // Retried later if it fails. Without a store there is nothing to do
            self.unsaved = self.store.as_mut().is_some_and(|store| !store.save(self.plan.stored()));
        }
        SETTINGS_UNSAVED.store(self.unsaved, Ordering::Release);
    }

    /// Waits until something else is to be done, see [`Plan::doing`].
    /// Meanwhile stores what could not be stored yet.
    async fn wait(&mut self) {
        while !self.changed {
            self.flush();
            let setup = *self.plan.doing() == Doing::Setup;
            let retry_store = async {
                match self.unsaved {
                    true => Timer::after_millis(500).await,
                    false => core::future::pending().await,
                }
            };
            let setup_over = async {
                match setup {
                    true => Timer::at(self.setup_ends).await,
                    false => core::future::pending().await,
                }
            };
            let mut answering = false;
            let next = match select4(
                provisioning::REQUEST.wait(),
                machine::shared().next_link_request(),
                setup_over,
                retry_store,
            )
            .await
            {
                Either4::First(mode) => {
                    let reachable = MODE.load(Ordering::Acquire) != MODE_UNAVAILABLE;
                    self.plan.settings(mode, reachable)
                }
                Either4::Second(request) => {
                    if request == LinkRequest::Setup {
                        self.setup_ends = Instant::now() + SETUP_TIMEOUT;
                    }
                    answering = true;
                    if request == LinkRequest::NewKey {
                        // The answer first: writing holds up everything
                        Timer::after(REQUEST_DELAY).await;
                        if is_moving(&self.motion) || !renew_access(self.store.as_mut()) {
                            warn!("No new access key: could not store it now");
                            continue;
                        }
                        info!("New access key and control code");
                    }
                    self.plan.request(request, crate::radio::bluetooth_on())
                }
                Either4::Third(()) => {
                    info!("No new WiFi settings came");
                    self.plan.setup_over()
                }
                Either4::Fourth(()) => continue,
            };
            self.take(next).await;
            if self.changed {
                // The machine restarts without Bluetooth once this works
                REMOTE_SETUP.store(*self.plan.doing() == Doing::Home, Ordering::Release);
                if *self.plan.doing() == Doing::Home || matches!(self.plan.doing(), Doing::Trial(_)) {
                    // At once, so Improv does not take the old network's
                    // address for the new one's
                    provisioning::start_attempt();
                }
                self.flush();
                if answering {
                    Timer::after(REQUEST_DELAY).await;
                }
            }
        }
    }
}

/// Tells the remotes what the machine does about WiFi. The channel follows in
/// [`provisioning_window_task`].
fn publish_plan(plan: &Plan) {
    let network = plan.network().map_or(0, |network| machine::network_tag(&network.ssid));
    machine::shared().update_link(|link| {
        link.available = true;
        link.network = network;
        link.wanted = plan.wants_wifi();
        link.channel = 0;
    });
}

/// Applies the WiFi mode, keeps the WiFi connected and switches modes when a
/// remote asks for it or sends new settings.
#[embassy_executor::task]
async fn connection_task(
    controller: &'static mut WifiController<'static>,
    esp_now: &'static EspNowManager<'static>,
    stack: Stack<'static>,
    plan: Plan,
    motion: MotionObserver,
    store: &'static mut Option<WifiStore>,
) {
    let mut changes = Changes {
        plan,
        unsaved: false,
        changed: false,
        setup_ends: Instant::now() + SETUP_TIMEOUT,
        store,
        motion: motion.clone(),
    };
    // What the driver was told to join
    let mut configured: Option<KnownNetwork> = None;
    log_disconnect_reasons();
    // The driver's default modem sleep only wakes at the router's beacons
    // (about every 100 ms): replies, and with them the live telemetry, then
    // arrive in bursts.
    if let Err(err) = controller.set_power_saving(PowerSaveMode::None) {
        warn!("Could not turn off WiFi power saving: {:?}", err);
    }

    loop {
        changes.changed = false;
        publish_plan(&changes.plan);
        match changes.plan.doing().clone() {
            doing @ (Doing::Direct | Doing::Setup) => {
                leave(controller, esp_now).await;
                MODE.store(MODE_DIRECT, Ordering::Release);
                provisioning::set_status("direct");
                if doing == Doing::Setup {
                    info!("WiFi setup: waiting for new settings over Bluetooth, ESP-NOW on channel {}", DIRECT_CHANNEL);
                } else {
                    info!("WiFi: direct mode, ESP-NOW on channel {}", DIRECT_CHANNEL);
                }
                crate::radio::BLUETOOTH_NEEDED.signal(());
                changes.wait().await;
            }
            Doing::Trial(network) => {
                info!("Trying WiFi '{}'", network.ssid);
                TRIAL.store(true, Ordering::Release);
                machine::shared().set_home_wifi(false);
                MODE.store(MODE_HOME, Ordering::Release);
                provisioning::set_status("home:connecting");
                configured = Some(network.clone());
                let tried = select(try_network(controller, stack, &network), changes.wait()).await;
                if let Either::First(works) = tried {
                    let next = if works {
                        info!("WiFi '{}' works", network.ssid);
                        changes.plan.trial_worked()
                    } else {
                        warn!("WiFi '{}' does not work: going back", network.ssid);
                        leave(controller, esp_now).await;
                        MODE.store(MODE_UNAVAILABLE, Ordering::Release);
                        provisioning::set_status("home:unavailable");
                        machine::shared().update_link(|link| link.wanted = false);
                        Timer::after(TRIAL_REPORT).await;
                        changes.setup_ends = Instant::now() + SETUP_TIMEOUT;
                        changes.plan.trial_failed()
                    };
                    changes.take(next).await;
                    changes.flush();
                    if works && next != Next::Stay {
                        // Stored: now it counts
                        REMOTE_SETUP.store(true, Ordering::Release);
                        report_online(stack);
                    }
                }
                TRIAL.store(false, Ordering::Release);
            }
            Doing::Home => {
                let Some(network) = changes.plan.stored().in_use().cloned() else {
                    // Not possible, see `Plan`
                    let next = changes.plan.request(LinkRequest::Direct, true);
                    changes.take(next).await;
                    continue;
                };
                let ssid = network.ssid.as_str();
                MODE.store(MODE_HOME, Ordering::Release);
                let connected = matches!(esp_radio::wifi::sta_state(), WifiStaState::Connected);
                if !connected || configured.as_ref() != Some(&network) {
                    provisioning::set_status("home:connecting");
                    // Off another network, and an attempt the driver may still be making
                    let _ = with_timeout(Duration::from_secs(3), controller.disconnect_async()).await;
                    let _ = controller.disconnect();
                    configured = Some(network.clone());
                    if let Err(err) = controller.set_config(&client_config(ssid, &network.password)) {
                        error!("Invalid WiFi configuration: {:?}", err);
                    }
                }
                if let Either::First(()) = select(stay_connected(controller, ssid), changes.wait()).await {
                    // The home WiFi is not reachable: work directly (the stored
                    // choice stays home WiFi), with Bluetooth on so a remote or
                    // Home Assistant can set up another network, and try the
                    // home WiFi again now and then
                    leave(controller, esp_now).await;
                    warn!(
                        "WiFi '{}' not reachable: direct mode and Bluetooth, trying it again every {}s",
                        ssid,
                        HOME_RETRY_INTERVAL.as_secs()
                    );
                    MODE.store(MODE_UNAVAILABLE, Ordering::Release);
                    provisioning::set_status("home:unavailable");
                    crate::radio::BLUETOOTH_NEEDED.signal(());
                    // Reachable again, or something else to do: a retry may
                    // still be connecting in the driver, which could move
                    // ESP-NOW to the router's channel after all. What comes
                    // next stops it.
                    select(changes.wait(), retry_home(controller, ssid, esp_now, &motion)).await;
                }
            }
        }
    }
}

/// Off any WiFi network, on the channel remotes use without WiFi.
async fn leave(controller: &mut WifiController<'static>, esp_now: &EspNowManager<'static>) {
    // Also stops an attempt the driver is still making
    let _ = with_timeout(Duration::from_secs(3), controller.disconnect_async()).await;
    let _ = controller.disconnect();
    if let Err(err) = esp_now.set_channel(DIRECT_CHANNEL) {
        warn!("Could not set the ESP-NOW channel: {:?}", err);
    }
}

/// Joins `network` and waits for an address. False when that takes too long,
/// or it is refused a few times.
async fn try_network(
    controller: &mut WifiController<'static>,
    stack: Stack<'static>,
    network: &KnownNetwork,
) -> bool {
    let attempts = async {
        // The address must be the new network's
        let _ = with_timeout(Duration::from_secs(3), controller.disconnect_async()).await;
        let _ = controller.disconnect();
        let _ = with_timeout(Duration::from_secs(3), stack.wait_config_down()).await;
        if let Err(err) = controller.set_config(&client_config(&network.ssid, &network.password)) {
            error!("Invalid WiFi configuration: {:?}", err);
            return false;
        }
        log_access_points(controller, &network.ssid).await;
        for _ in 0..TRIAL_ATTEMPTS {
            match with_timeout(CONNECT_ATTEMPT_TIMEOUT, controller.connect_async()).await {
                Ok(Ok(())) => {
                    // The router may be slow to give an address, or lose us
                    let lost = async {
                        while matches!(esp_radio::wifi::sta_state(), WifiStaState::Connected) {
                            Timer::after_millis(200).await;
                        }
                    };
                    if let Either::First(()) = select(stack.wait_config_up(), lost).await {
                        return true;
                    }
                }
                Ok(Err(err)) => warn!("Failed to connect to WiFi: {:?}", err),
                Err(TimeoutError) => warn!("No answer from the WiFi driver"),
            }
            let _ = controller.disconnect();
            Timer::after_millis(1000).await;
        }
        false
    };
    with_timeout(TRIAL_TIMEOUT, attempts).await.unwrap_or(false)
}

/// The machine is on the home WiFi: tells the remotes its address. False
/// without one.
fn report_online(stack: Stack<'static>) -> bool {
    let Some(config) = stack.config_v4() else { return false };
    machine::shared().set_home_wifi(true);
    let mut status: String<32> = String::new();
    let _ = write!(status, "home:{}", config.address.address());
    provisioning::set_status(&status);
    if REMOTE_SETUP.swap(false, Ordering::AcqRel) && crate::radio::bluetooth_on() {
        RESTART_AFTER_SETUP.signal(());
    }
    true
}

/// While the home WiFi is unreachable: tries it again every
/// [`HOME_RETRY_INTERVAL`] while the machine stands still (joining moves
/// ESP-NOW to the network's channel). Returns once connected.
async fn retry_home(
    controller: &mut WifiController<'static>,
    ssid: &str,
    esp_now: &EspNowManager<'static>,
    motion: &MotionObserver,
) {
    loop {
        Timer::after(HOME_RETRY_INTERVAL).await;
        if is_moving(motion) {
            continue;
        }
        info!("Trying WiFi '{}' again", ssid);
        match with_timeout(CONNECT_ATTEMPT_TIMEOUT, controller.connect_async()).await {
            Ok(Ok(())) => {
                info!("WiFi '{}' reachable again", ssid);
                return;
            }
            _ => {
                // Also stops an attempt the driver is still making
                let _ = controller.disconnect();
                let _ = controller.disconnect_async().await;
                if let Err(err) = esp_now.set_channel(DIRECT_CHANNEL) {
                    warn!("Could not set the ESP-NOW channel: {:?}", err);
                }
            }
        }
    }
}

/// Keeps the WiFi connected. Returns when it could not (re)connect within
/// [`HOME_WIFI_TIMEOUT`]: at the start, or after the connection was lost (a
/// router that restarts is usually back within that time).
async fn stay_connected(controller: &mut WifiController<'static>, ssid: &str) {
    let mut give_up_at = Instant::now() + HOME_WIFI_TIMEOUT;

    if !matches!(esp_radio::wifi::sta_state(), WifiStaState::Connected) {
        log_access_points(controller, ssid).await;
    }

    loop {
        if Instant::now() >= give_up_at {
            return;
        }

        if matches!(esp_radio::wifi::sta_state(), WifiStaState::Connected) {
            controller.wait_for_event(WifiEvent::StaDisconnected).await;
            warn!("WiFi disconnected");
            provisioning::set_status("home:connecting");
            give_up_at = Instant::now() + HOME_WIFI_TIMEOUT;
            Timer::after(Duration::from_millis(2000)).await;
        }

        info!("Connecting to WiFi '{}'", ssid);
        // `connect_async` waits for a connected or disconnected event, which
        // never comes if the driver rejects the attempt: limit the wait so the
        // fallback to direct mode still happens.
        match with_timeout(CONNECT_ATTEMPT_TIMEOUT, controller.connect_async()).await {
            Ok(Ok(())) => {
                info!("WiFi connected");
            }
            Ok(Err(err)) => {
                error!("Failed to connect to WiFi: {:?}", err);
                Timer::after(Duration::from_millis(5000)).await;
            }
            Err(TimeoutError) => {
                error!(
                    "No answer from the WiFi driver within {}s, trying again",
                    CONNECT_ATTEMPT_TIMEOUT.as_secs()
                );
                let _ = controller.disconnect();
                Timer::after(Duration::from_millis(1000)).await;
            }
        }
    }
}

/// Logs the access points with this SSID, so a log shows whether the network
/// is in range and which channel and security it uses.
async fn log_access_points(controller: &mut WifiController<'static>, ssid: &str) {
    let config = ScanConfig::default().with_ssid(ssid);
    match with_timeout(SCAN_TIMEOUT, controller.scan_with_config_async(config)).await {
        Ok(Ok(found)) if found.is_empty() => warn!(
            "WiFi '{}' not found (it must be a 2.4 GHz network in range)",
            ssid
        ),
        Ok(Ok(found)) => {
            for ap in found.iter() {
                info!(
                    "Found WiFi '{}' on channel {}, signal {} dBm, security {:?}",
                    ap.ssid, ap.channel, ap.signal_strength, ap.auth_method
                );
            }
        }
        Ok(Err(err)) => warn!("WiFi scan failed: {:?}", err),
        Err(TimeoutError) => warn!("WiFi scan did not finish"),
    }
}

/// Logs why the station lost or could not make a connection (ESP-IDF
/// `wifi_err_reason_t`, e.g. 15 = wrong password, 201 = network not found).
fn log_disconnect_reasons() {
    StaDisconnected::update_handler(|event| {
        warn!("WiFi disconnect reason {}", event.reason());
    });
}

fn is_moving(motion: &MotionObserver) -> bool {
    matches!(
        motion.state().phase,
        MotionPhase::Moving | MotionPhase::Stopping
    )
}

/// The channel the radio is on, 0 while it looks for a network.
fn radio_channel() -> u8 {
    if home_mode() && !matches!(esp_radio::wifi::sta_state(), WifiStaState::Connected) {
        return 0;
    }
    unsafe extern "C" {
        fn esp_wifi_get_channel(primary: *mut u8, second: *mut u32) -> i32;
    }
    let (mut primary, mut second) = (0, 0);
    // SAFETY: only writes the two values; the WiFi driver runs
    match unsafe { esp_wifi_get_channel(&mut primary, &mut second) } {
        0 => primary,
        _ => 0,
    }
}

/// Remotes may change the WiFi settings shortly after boot, and whenever
/// there is no working home WiFi (none set up, or unreachable), while the
/// machine is not moving (switching modes moves ESP-NOW to another channel).
#[embassy_executor::task]
async fn provisioning_window_task(motion: MotionObserver) {
    let boot_window_end = Instant::now() + PROVISIONING_WINDOW;
    info!(
        "Remotes can change the WiFi settings for the next {}s, and while there is no home WiFi",
        PROVISIONING_WINDOW.as_secs()
    );
    // Someone is there to switch it on. After any other restart a remote has to
    // prove itself, also when it restarted for one.
    let switched_on = !crate::diagnostics::restarted_by_itself();
    let mut was_open = None;
    loop {
        let no_home_wifi = MODE.load(Ordering::Acquire) != MODE_HOME;
        let boot_window = Instant::now() < boot_window_end;
        let open = boot_window || no_home_wifi;
        // Asked before `update_link`, which runs with the interrupts off: the
        // driver waits for its own lock, e.g. while it scans, and would then
        // wait forever
        let channel = radio_channel();
        machine::shared().update_link(|link| {
            link.locked = !(no_home_wifi || (boot_window && switched_on));
            link.channel = channel;
        });
        let allowed = open && !is_moving(&motion);
        provisioning::set_allowed(allowed);
        SETUP_OPEN.store(allowed, Ordering::Release);
        if was_open != Some(open) {
            if open {
                info!("WiFi settings can be changed");
            } else {
                info!("WiFi settings locked while the home WiFi works");
            }
            was_open = Some(open);
        }
        Timer::after_millis(200).await;
    }
}

/// After a remote set up the home WiFi over Bluetooth and the machine got on
/// it: restarts, so the home WiFi is used without Bluetooth (which stays on
/// until a restart and takes much of the heap). Waits until the motor is off,
/// so it never interrupts homing or a session, and the settings are stored.
#[embassy_executor::task]
async fn restart_after_setup_task(motion: MotionObserver) {
    RESTART_AFTER_SETUP.wait().await;
    info!(
        "Home WiFi set up over Bluetooth: restarting without Bluetooth in {}s (once the motor is off)",
        RESTART_DELAY.as_secs()
    );
    Timer::after(RESTART_DELAY).await;
    loop {
        let motor_off = matches!(motion.state().phase, MotionPhase::Disabled);
        if motor_off && home_mode() && !SETTINGS_UNSAVED.load(Ordering::Acquire) {
            break;
        }
        Timer::after_millis(500).await;
    }
    info!("Restarting to turn Bluetooth off");
    // Let the log line leave
    Timer::after_millis(200).await;
    esp_hal::system::software_reset()
}

/// Reports the IP address to remotes
#[embassy_executor::task]
async fn status_task(stack: Stack<'static>) {
    loop {
        stack.wait_config_up().await;
        crate::ota::set_online(true);
        // A trial reports once it is stored
        if home_mode() && !TRIAL.load(Ordering::Acquire) {
            report_online(stack);
        }
        stack.wait_config_down().await;
        machine::shared().set_home_wifi(false);
        crate::ota::set_online(false);
    }
}

/// Shows the WiFi link, the setup window and app control on the status LED.
/// Runs on core 0 next to the indicator; the LED policy decides how much of
/// it to show (never over an active machine state or a fault).
#[cfg(feature = "indicator-ws2812b")]
#[embassy_executor::task]
async fn led_hints_task(stack: Stack<'static>) {
    use status_indicator::hints::{self, Hints, Link};

    loop {
        let link = match MODE.load(Ordering::Acquire) {
            MODE_HOME
                if stack.is_config_up()
                    && matches!(esp_radio::wifi::sta_state(), WifiStaState::Connected) =>
            {
                Link::Connected
            }
            MODE_HOME => Link::Connecting,
            MODE_UNAVAILABLE => Link::Unavailable,
            _ => Link::Off,
        };
        hints::set(Hints {
            link,
            setup_open: SETUP_OPEN.load(Ordering::Acquire),
            app_control: web_telemetry::control::controller().is_some(),
        });
        Timer::after_millis(100).await;
    }
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, WifiDevice<'static>>) {
    runner.run().await
}

/// Where a changed control code is stored, see [`change_code`]
static CODE_STORE: critical_section::Mutex<core::cell::Cell<Option<WifiStore>>> =
    critical_section::Mutex::new(core::cell::Cell::new(None));

/// The control code: `OSSM_CONTROL_CODE` from the build, else the stored one,
/// else a private initial PIN or a random one. It stays the same across restarts
/// and firmware updates, until a controlling client changes it.
fn control_code(
    stored: Option<web_telemetry::ControlCode>,
    store: Option<&mut WifiStore>,
    motion: &MotionObserver,
    rng: &Rng,
) -> web_telemetry::ControlCode {
    if let Some(code) = fixed_control_code() {
        return code;
    }
    if let Some(code) = stored {
        return code;
    }
    // A private OTA can seed an empty slot with the previous fixed PIN.
    // Once stored, a PIN set by the owner always wins over this initial value.
    let code = option_env!("OSSM_INITIAL_CONTROL_CODE")
        .and_then(|text| web_telemetry::ControlCode::try_from(text.as_bytes()).ok())
        .filter(|code| code.iter().all(u8::is_ascii_digit))
        .unwrap_or_else(|| random_code(rng));
    match store {
        // Writing parks the motion core, see `WifiStore::save`
        Some(store) if !is_moving(motion) => {
            store.save_code(&code);
        }
        _ => warn!("Could not store the initial control code"),
    }
    code
}

/// Stores a control code a controlling client chose (`web_telemetry`'s
/// `code` message) and gives it to the Bluetooth service.
fn change_code(code: &web_telemetry::ControlCode) -> Result<(), &'static str> {
    if fixed_control_code().is_some() {
        return Err("fixed");
    }
    let mut store = critical_section::with(|cs| CODE_STORE.borrow(cs).get()).ok_or("store_failed")?;
    if !store.save_code(code) {
        return Err("store_failed");
    }
    if let Ok(text) = core::str::from_utf8(code) {
        provisioning::set_control_code(text);
    }
    info!("Control code changed by the controlling client");
    Ok(())
}

type Stored = ([Option<Snapshot>; web_telemetry::presets::SLOTS], Option<Snapshot>);

/// Presets and the last settings read at start, see [`set_stored`]
static STORED: critical_section::Mutex<core::cell::Cell<Stored>> =
    critical_section::Mutex::new(core::cell::Cell::new(([None; web_telemetry::presets::SLOTS], None)));

/// The presets and last settings read from the flash at start, before the
/// motion core runs (reading is not safe later).
pub fn set_stored(presets: [Option<Snapshot>; web_telemetry::presets::SLOTS], last: Option<Snapshot>) {
    critical_section::with(|cs| STORED.borrow(cs).set((presets, last)));
}

/// Stores the paired apps. Only called while the machine stands still.
fn save_apps(apps: &[PairedApp]) -> Result<(), &'static str> {
    let mut store = critical_section::with(|cs| CODE_STORE.borrow(cs).get()).ok_or("store_failed")?;
    if store.save_apps(apps) { Ok(()) } else { Err("store_failed") }
}

/// Stores the machine's name. Only called while the machine stands still.
fn save_name(name: Option<AppName>) -> Result<(), &'static str> {
    let mut store = critical_section::with(|cs| CODE_STORE.borrow(cs).get()).ok_or("store_failed")?;
    if store.save_name(name) { Ok(()) } else { Err("store_failed") }
}

/// Stores a preset or the last settings. Only called while the machine stands still.
fn save_snapshot(slot: usize, data: Option<&[u8; web_telemetry::presets::RECORD_BYTES]>) -> Result<(), &'static str> {
    let mut store = critical_section::with(|cs| CODE_STORE.borrow(cs).get()).ok_or("store_failed")?;
    if store.save_snapshot(slot, data) { Ok(()) } else { Err("store_failed") }
}

/// Stores the motor tuning. Only called while the machine stands still.
fn save_tuning(saved: &ossm::tuning::Saved) -> Result<(), &'static str> {
    let mut store = critical_section::with(|cs| CODE_STORE.borrow(cs).get()).ok_or("store_failed")?;
    if store.save_tuning(saved) { Ok(()) } else { Err("store_failed") }
}

/// Stores safety limits the controlling client set (`web_telemetry`'s
/// `limits` message). Only called while the machine stands still.
fn save_limits(limits: &ossm::safety::SafetyLimits) -> Result<(), &'static str> {
    let mut store = critical_section::with(|cs| CODE_STORE.borrow(cs).get()).ok_or("store_failed")?;
    if store.save_limits(limits) { Ok(()) } else { Err("store_failed") }
}

/// A fixed control code from `OSSM_CONTROL_CODE` (6 digits) at build time,
/// for machines whose serial log and Bluetooth are out of reach.
fn fixed_control_code() -> Option<web_telemetry::ControlCode> {
    let text = option_env!("OSSM_CONTROL_CODE")?;
    match <web_telemetry::ControlCode>::try_from(text.as_bytes()) {
        Ok(code) if code.iter().all(u8::is_ascii_digit) => Some(code),
        _ => {
            error!("OSSM_CONTROL_CODE is not 6 digits, using a random code");
            None
        }
    }
}

/// A random 6 digit code that unlocks control over the WebSocket.
fn random_code(rng: &Rng) -> web_telemetry::ControlCode {
    // Rejection sampling, so every code is equally likely
    let value = loop {
        let value = rng.random();
        if value < u32::MAX - u32::MAX % 1_000_000 {
            break value % 1_000_000;
        }
    };
    let mut code = [b'0'; 6];
    let mut rest = value;
    for digit in code.iter_mut().rev() {
        *digit = b'0' + (rest % 10) as u8;
        rest /= 10;
    }
    code
}
