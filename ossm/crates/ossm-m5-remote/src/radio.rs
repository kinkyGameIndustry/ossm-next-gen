//! ESP-NOW tasks: receive packets and frames, pair remotes, send heartbeats,
//! acks and statuses.

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant, Ticker};
use esp_radio::esp_now::{BROADCAST_ADDRESS, EspNowManager, EspNowReceiver, EspNowSender, PeerInfo};
use log::{debug, error, info, warn};
use ossm::MotionObserver;
use static_cell::StaticCell;
use zerocopy::IntoBytes;

use crate::LINK;
use crate::frames::{Address, RemoteFrame};
use crate::handler::{Answer, Host, Remote, adds_peer, answers_search, handle_frame, handle_packet, next_start};
use crate::protocol::{HEARTBEAT_MARKER, M5Command, M5Packet, OSSM_ID, PACKET_SIZE, RemoteConfig};

/// ESP-NOW keeps at most 20 peers.
const MAX_PEERS: usize = 20;
/// How often is checked whether a status is due
const STATUS_CHECK: Duration = Duration::from_millis(100);

pub fn start(
    spawner: &Spawner,
    manager: &'static EspNowManager<'static>,
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    receiver: EspNowReceiver<'static>,
    remote: Remote,
    motion: MotionObserver,
    config: RemoteConfig,
) {
    static REMOTE: StaticCell<Remote> = StaticCell::new();
    static MOTION: StaticCell<MotionObserver> = StaticCell::new();
    let host = Host {
        remote: REMOTE.init(remote),
        link: &LINK,
        motion: MOTION.init(motion),
        config,
    };
    spawner.must_spawn(receiver_task(manager, sender, receiver, host));
    spawner.must_spawn(start_task(manager, sender, host));
    spawner.must_spawn(status_task(sender, host));
    spawner.must_spawn(heartbeat_send_task(manager, sender, host));
    spawner.must_spawn(heartbeat_check_task(host.remote));

    info!("ESP-NOW remote tasks started, waiting for connection...");
}

#[embassy_executor::task]
async fn receiver_task(
    manager: &'static EspNowManager<'static>,
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    mut receiver: EspNowReceiver<'static>,
    host: Host<'static>,
) {
    info!("ESP-NOW receiver task started");

    loop {
        let r = receiver.receive_async().await;
        let from = r.info.src_address;
        let now = Instant::now().as_millis();

        if r.data().len() != PACKET_SIZE {
            let Some(frame) = RemoteFrame::decode(r.data()) else {
                debug!("Ignored {} bytes that are not for us", r.data().len());
                continue;
            };
            let answer = handle_frame(&host, &from, &frame, now).await;
            // Also a remote that lost its place when the machine restarted
            if !manager.peer_exists(&from) {
                add_peer(manager, from);
            }
            send_answer(manager, sender, &from, &answer).await;
            continue;
        }

        let Some(packet) = M5Packet::decode(r.data()) else {
            error!("Failed to parse M5 packet ({} bytes)", r.data().len());
            continue;
        };
        if packet.command == M5Command::On && packet.target == OSSM_ID {
            // Can take seconds: an Off that follows must not wait for it
            host.link.queue_packet_start(&from, now);
        } else {
            let ack = handle_packet(&host, &from, &packet, now).await;
            send_answer(manager, sender, &from, &Answer { ack, ..Answer::default() }).await;
        }

        // Pairing: a remote the machine does not know yet (it searches by
        // broadcast, or it paired before the machine restarted) becomes a
        // peer and gets a heartbeat to confirm.
        // One it knows gets that answer too when it searches: it listens only
        // briefly on each channel.
        let known = manager.peer_exists(&from);
        let searches = answers_search(&packet, r.info.dst_address == BROADCAST_ADDRESS);
        if (adds_peer(&packet, known) && add_peer(manager, from)) || (known && searches) {
            let heartbeat = M5Packet::heartbeat(&host.config, chosen_pattern(host.remote));
            send_packet(sender, &from, &heartbeat).await;
        }
    }
}

/// Carries out an `On`, beside the receiver.
#[embassy_executor::task]
async fn start_task(
    manager: &'static EspNowManager<'static>,
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    host: Host<'static>,
) {
    loop {
        let (from, answer) = next_start(&host, || Instant::now().as_millis()).await;
        send_answer(manager, sender, &from, &answer).await;
    }
}

/// Keeps the remotes with a session up to date.
#[embassy_executor::task]
async fn status_task(
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    host: Host<'static>,
) {
    let mut ticker = Ticker::every(STATUS_CHECK);
    loop {
        ticker.next().await;
        for (address, status) in host.due_statuses(Instant::now().as_millis()) {
            send_status(sender, &address, &status).await;
        }
        for (address, note) in host.due_notes(Instant::now().as_millis()) {
            send_status(sender, &address, &note).await;
        }
    }
}

/// The pattern an `On` would start, for the heartbeat.
fn chosen_pattern(remote: &Remote) -> u32 {
    u32::from(LINK.machine().pattern(remote.status().engine))
}

fn add_peer(manager: &EspNowManager<'static>, address: Address) -> bool {
    let peer = PeerInfo {
        interface: esp_radio::esp_now::EspNowWifiInterface::Sta,
        peer_address: address,
        lmk: None,
        channel: None,
        encrypt: false,
    };
    match manager.add_peer(peer) {
        Ok(()) => info!("Added new peer {:?}", address),
        Err(err) => {
            warn!("Could not add peer {:?}: {:?}", address, err);
            return false;
        }
    }
    true
}

#[embassy_executor::task]
async fn heartbeat_send_task(
    manager: &'static EspNowManager<'static>,
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    host: Host<'static>,
) {
    info!("ESP-NOW heartbeat send task started");

    let mut ticker = Ticker::every(Duration::from_millis(5000));

    loop {
        ticker.next().await;
        let heartbeat = M5Packet::heartbeat(&host.config, chosen_pattern(host.remote));
        send_to_peers(manager, sender, &heartbeat, false).await;
    }
}

#[embassy_executor::task]
async fn heartbeat_check_task(remote: &'static Remote) {
    info!("ESP-NOW heartbeat check task started");

    let mut ticker = Ticker::every(Duration::from_millis(1000));

    loop {
        ticker.next().await;
        let now = Instant::now().as_millis();
        if LINK.operator_lost(now) {
            info!("Remote disconnected, heartbeat lost");
            LINK.cancel_starts();
            remote.lost().await;
        }
        LINK.expire(now);
    }
}

/// The status goes to the remote that asked, the ack to all that show it.
async fn send_answer(
    manager: &'static EspNowManager<'static>,
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    to: &Address,
    answer: &Answer,
) {
    if let Some(status) = &answer.status {
        send_status(sender, to, status).await;
    }
    if let Some(note) = &answer.note {
        send_status(sender, to, note).await;
    }
    if let Some(ack) = answer.ack {
        send_to_peers(manager, sender, &M5Packet::ack(ack), true).await;
    }
}

/// Every paired remote: with two remotes, both see the machine and its
/// on/off state. `without_session`: not to those that get statuses.
async fn send_to_peers(
    manager: &'static EspNowManager<'static>,
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    packet: &M5Packet,
    without_session: bool,
) {
    let mut peers = [[0u8; 6]; MAX_PEERS];
    let mut count = 0;
    // Unicast peers only (ESP-IDF skips the broadcast address)
    let mut next = manager.fetch_peer(true);
    while let Ok(peer) = next {
        if count == MAX_PEERS || peers[..count].contains(&peer.peer_address) {
            break;
        }
        peers[count] = peer.peer_address;
        count += 1;
        next = manager.fetch_peer(false);
    }
    for address in &peers[..count] {
        if !(without_session && LINK.has_session(address)) {
            send_packet(sender, address, packet).await;
        }
    }
}

async fn send_packet(
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    address: &Address,
    packet: &M5Packet,
) {
    let mut sender = sender.lock().await;
    if let Err(err) = sender.send_async(address, packet.as_bytes()).await {
        // A remote that was switched off stays a peer: no error every 5 s for it
        if packet.command == HEARTBEAT_MARKER {
            debug!("Could not send heartbeat to {:?}: {}", address, err);
        } else {
            warn!("Could not send {:?} to {:?}: {}", packet.command, address, err);
        }
    }
}

async fn send_status(
    sender: &'static Mutex<NoopRawMutex, EspNowSender<'static>>,
    address: &Address,
    status: &[u8],
) {
    // The next one follows within a second
    if let Err(err) = sender.lock().await.send_async(address, status).await {
        debug!("Could not send status to {:?}: {}", address, err);
    }
}
