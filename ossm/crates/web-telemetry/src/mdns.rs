//! Minimal mDNS responder (RFC 6762): answers IPv4 address queries for
//! `<hostname>.local`, so the viewer is at e.g. `http://ossm.local/`. Apps
//! that look for machines find each one by its own name, as the service
//! `_ossm._tcp` (RFC 6763).

use core::fmt::Write as _;

use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{IpAddress, IpEndpoint, Ipv4Address, Stack};
use embassy_time::{Duration, Timer};
use log::{info, warn};
use modes::machine::{DeviceId, DeviceName};

use crate::HTTP_PORT;

const MDNS_PORT: u16 = 5353;
const MDNS_GROUP: Ipv4Address = Ipv4Address::new(224, 0, 0, 251);
const TYPE_A: u16 = 1;
const TYPE_PTR: u16 = 12;
const TYPE_TXT: u16 = 16;
const TYPE_SRV: u16 = 33;
const TYPE_ANY: u16 = 255;
const CLASS_IN: u16 = 1;
/// Requests a unicast response (QU bit) in a question's class
const UNICAST_RESPONSE: u16 = 0x8000;
/// Tells caches to replace older records for the name, in an answer's class
const CACHE_FLUSH: u16 = 0x8000;
const TTL_SECS: u32 = 120;

/// How to answer a query.
#[derive(Debug, PartialEq, Eq)]
pub enum Reply {
    /// Send the answer to the multicast group
    Multicast(usize),
    /// Send the answer back to the sender only
    Unicast(usize),
}

/// What this machine answers to.
#[derive(Clone, Copy)]
pub struct Names {
    /// The same for every machine: `<hostname>.local`
    pub hostname: &'static str,
    /// Tells two machines apart: also `<hostname>-42ab.local`, and the
    /// service `_ossm._tcp` with the machine's name
    pub id: DeviceId,
}

/// The records to send, as bits.
const HOST: u8 = 1;
const OWN_HOST: u8 = 2;
const SERVICE: u8 = 4;
const DETAILS: u8 = 8;
const SERVICE_TYPE: [&str; 3] = ["_ossm", "_tcp", "local"];
/// Room for all records in one packet
pub const REPLY_SIZE: usize = 384;

type Label = heapless::String<24>;

impl Names {
    fn own_host(&self) -> Label {
        let mut label = Label::new();
        let _ = write!(label, "{}-{:02x}{:02x}", self.hostname, self.id.0[4], self.id.0[5]);
        label
    }

    /// Not the name the user gave it: two machines may have the same. Apps ask
    /// for that one with `GET /device`.
    fn instance(&self) -> Label {
        let mut label = Label::new();
        let _ = write!(label, "{}", DeviceName(self.id, None));
        label
    }

    /// The answer to `query` if it asks for this machine, written to `out`.
    pub fn answer(&self, query: &[u8], ip: [u8; 4], out: &mut [u8]) -> Option<Reply> {
        if query.len() < 12 || query[2] & 0x80 != 0 {
            // Too short, or a response
            return None;
        }
        let (own_host, instance) = (self.own_host(), self.instance());
        let questions = u16::from_be_bytes([query[4], query[5]]);
        let mut offset = 12;
        let mut unicast = true;
        let mut records = 0;
        for _ in 0..questions {
            let asks = |name: &[&str]| name_matches(query, offset, name);
            let (host, end) = asks(&[self.hostname, "local"])?;
            let own = asks(&[&own_host, "local"])?.0;
            let service = asks(&SERVICE_TYPE)?.0;
            let details = asks(&[&instance, SERVICE_TYPE[0], SERVICE_TYPE[1], SERVICE_TYPE[2]])?.0;
            let fields = query.get(end..end + 4)?;
            let qtype = u16::from_be_bytes([fields[0], fields[1]]);
            let qclass = u16::from_be_bytes([fields[2], fields[3]]);
            offset = end + 4;
            if qclass & !UNICAST_RESPONSE != CLASS_IN {
                continue;
            }
            let wants = |of: u16| qtype == of || qtype == TYPE_ANY;
            let asked = match () {
                () if host && wants(TYPE_A) => HOST,
                () if own && wants(TYPE_A) => OWN_HOST,
                // With all it takes to connect, so nobody has to ask again
                () if service && wants(TYPE_PTR) => SERVICE | DETAILS | OWN_HOST,
                () if details && (wants(TYPE_SRV) || qtype == TYPE_TXT) => DETAILS | OWN_HOST,
                () => 0,
            };
            if asked != 0 {
                records |= asked;
                unicast &= qclass & UNICAST_RESPONSE != 0;
            }
        }
        (records != 0).then_some(())?;
        let len = self.write(records, ip, out)?;
        Some(if unicast { Reply::Unicast(len) } else { Reply::Multicast(len) })
    }

    /// An unsolicited answer with everything, e.g. when the address changes.
    pub fn announcement(&self, ip: [u8; 4], out: &mut [u8]) -> Option<usize> {
        self.write(HOST | OWN_HOST | SERVICE | DETAILS, ip, out)
    }

    fn write(&self, records: u8, ip: [u8; 4], out: &mut [u8]) -> Option<usize> {
        let (own_host, instance) = (self.own_host(), self.instance());
        let own_name = [own_host.as_str(), "local"];
        let instance_name = [instance.as_str(), SERVICE_TYPE[0], SERVICE_TYPE[1], SERVICE_TYPE[2]];
        let mut packet = Packet { out, len: 0 };
        // id 0, flags: response + authoritative, no questions, the answers
        packet.put(&[0, 0, 0x84, 0, 0, 0, 0, 0, 0, 0, 0, 0])?;
        let mut answers = 0;
        // The type is shared with the other machines: no cache flush
        if records & SERVICE != 0 {
            packet.record(&SERVICE_TYPE, TYPE_PTR, CLASS_IN, |packet| packet.name(&instance_name))?;
            answers += 1;
        }
        let ours = CLASS_IN | CACHE_FLUSH;
        if records & DETAILS != 0 {
            packet.record(&instance_name, TYPE_SRV, ours, |packet| {
                // Priority and weight 0
                packet.put(&[0; 4])?;
                packet.put(&HTTP_PORT.to_be_bytes())?;
                packet.name(&own_name)
            })?;
            packet.record(&instance_name, TYPE_TXT, ours, |packet| {
                let mut id: heapless::String<15> = heapless::String::new();
                let _ = write!(id, "id={}", self.id);
                packet.put(&[id.len() as u8])?;
                packet.put(id.as_bytes())
            })?;
            answers += 2;
        }
        for (bit, name) in [(HOST, [self.hostname, "local"]), (OWN_HOST, own_name)] {
            if records & bit != 0 {
                packet.record(&name, TYPE_A, ours, |packet| packet.put(&ip))?;
                answers += 1;
            }
        }
        packet.out[7] = answers;
        Some(packet.len)
    }
}

struct Packet<'a> {
    out: &'a mut [u8],
    len: usize,
}

impl Packet<'_> {
    fn put(&mut self, bytes: &[u8]) -> Option<()> {
        self.out.get_mut(self.len..self.len + bytes.len())?.copy_from_slice(bytes);
        self.len += bytes.len();
        Some(())
    }

    fn name(&mut self, labels: &[&str]) -> Option<()> {
        for label in labels {
            self.put(&[label.len() as u8])?;
            self.put(label.as_bytes())?;
        }
        self.put(&[0])
    }

    fn record(&mut self, name: &[&str], of: u16, class: u16, data: impl FnOnce(&mut Self) -> Option<()>) -> Option<()> {
        self.name(name)?;
        self.put(&of.to_be_bytes())?;
        self.put(&class.to_be_bytes())?;
        self.put(&TTL_SECS.to_be_bytes())?;
        let length = self.len;
        self.put(&[0; 2])?;
        data(self)?;
        let written = (self.len - length - 2) as u16;
        self.out[length..length + 2].copy_from_slice(&written.to_be_bytes());
        Some(())
    }
}

/// Whether the name at `offset` is `expected`, and where it ends.
fn name_matches(packet: &[u8], offset: usize, expected: &[&str]) -> Option<(bool, usize)> {
    let mut matches = true;
    let mut label_index = 0;
    let mut position = offset;
    let mut end = None;
    // Bounded, so a compression loop can not hang
    for _ in 0..32 {
        let len = *packet.get(position)? as usize;
        if len == 0 {
            return Some((matches && label_index == expected.len(), end.unwrap_or(position + 1)));
        }
        if len & 0xC0 == 0xC0 {
            // Compression pointer: the name continues elsewhere
            let pointer = ((len & 0x3F) << 8) | *packet.get(position + 1)? as usize;
            end.get_or_insert(position + 2);
            position = pointer;
            continue;
        }
        let label = packet.get(position + 1..position + 1 + len)?;
        matches &= expected
            .get(label_index)
            .is_some_and(|expected| expected.as_bytes().eq_ignore_ascii_case(label));
        label_index += 1;
        position += 1 + len;
    }
    None
}

/// Answers mDNS queries for `<hostname>.local` while the network is up.
#[embassy_executor::task]
pub async fn mdns_task(stack: Stack<'static>, hostname: &'static str) {
    let mut rx_meta = [PacketMetadata::EMPTY; 4];
    let mut rx_buffer = [0u8; 512];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buffer = [0u8; 2 * REPLY_SIZE];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buffer, &mut tx_meta, &mut tx_buffer);
    if let Err(err) = socket.bind(MDNS_PORT) {
        warn!("mDNS: could not bind: {:?}", err);
        return;
    }
    let group = IpEndpoint::new(IpAddress::Ipv4(MDNS_GROUP), MDNS_PORT);
    let mut query = [0u8; 512];
    let mut reply = [0u8; REPLY_SIZE];
    let names = Names { hostname, id: modes::machine::shared().id() };

    loop {
        stack.wait_config_up().await;
        let Some(config) = stack.config_v4() else { continue };
        let ip = config.address.address().octets();
        if let Err(err) = stack.join_multicast_group(MDNS_GROUP) {
            warn!("mDNS: could not join the multicast group: {:?}", err);
        }
        info!("Also reachable as http://{}.local/ and http://{}.local/", hostname, names.own_host());

        // Announce the address twice, as RFC 6762 8.3 recommends
        for _ in 0..2 {
            if let Some(len) = names.announcement(ip, &mut reply) {
                let _ = socket.send_to(&reply[..len], group).await;
            }
            Timer::after(Duration::from_secs(1)).await;
        }

        while stack.is_config_up() {
            let Ok((len, meta)) = socket.recv_from(&mut query).await else {
                continue;
            };
            let destination = match names.answer(&query[..len], ip, &mut reply) {
                // Legacy resolvers (not from port 5353) expect a unicast reply
                Some(Reply::Multicast(len)) if meta.endpoint.port == MDNS_PORT => (len, group),
                Some(Reply::Multicast(len) | Reply::Unicast(len)) => (len, meta.endpoint),
                None => continue,
            };
            let _ = socket.send_to(&reply[..destination.0], destination.1).await;
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec::Vec;

    fn query(name: &[&str], qtype: u16, qclass: u16) -> Vec<u8> {
        let mut q = std::vec![0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0];
        for label in name {
            q.push(label.len() as u8);
            q.extend_from_slice(label.as_bytes());
        }
        q.push(0);
        q.extend_from_slice(&qtype.to_be_bytes());
        q.extend_from_slice(&qclass.to_be_bytes());
        q
    }

    const IP: [u8; 4] = [192, 168, 1, 42];
    const NAMES: Names = Names { hostname: "ossm", id: DeviceId([0x24, 0x58, 0x7c, 0x7c, 0x42, 0xab]) };

    fn answer(query: &[u8], _: &str, ip: [u8; 4], out: &mut [u8]) -> Option<Reply> {
        NAMES.answer(query, ip, out)
    }

    /// The names and types in a reply, with their data.
    fn records(packet: &[u8]) -> Vec<(std::string::String, u16, Vec<u8>)> {
        let name = |at: &mut usize| {
            let mut labels = Vec::new();
            while packet[*at] != 0 {
                let len = usize::from(packet[*at]);
                labels.push(std::str::from_utf8(&packet[*at + 1..*at + 1 + len]).unwrap());
                *at += 1 + len;
            }
            *at += 1;
            labels.join(".")
        };
        let mut at = 12;
        let found = (0..packet[7]).map(|_| {
            let name = name(&mut at);
            let of = u16::from_be_bytes([packet[at], packet[at + 1]]);
            let len = usize::from(u16::from_be_bytes([packet[at + 8], packet[at + 9]]));
            let data = packet[at + 10..at + 10 + len].to_vec();
            at += 10 + len;
            (name, of, data)
        }).collect();
        assert_eq!(at, packet.len());
        found
    }

    #[test]
    fn each_machine_has_its_own_name() {
        let mut out = [0u8; REPLY_SIZE];
        let Some(Reply::Multicast(len)) = answer(&query(&["ossm-42AB", "local"], TYPE_A, CLASS_IN), "", IP, &mut out) else { panic!() };
        assert_eq!(records(&out[..len]), [("ossm-42ab.local".into(), TYPE_A, IP.to_vec())]);
        assert_eq!(answer(&query(&["ossm-42ac", "local"], TYPE_A, CLASS_IN), "", IP, &mut out), None);
    }

    #[test]
    fn apps_find_the_service() {
        let mut out = [0u8; REPLY_SIZE];
        let q = query(&["_ossm", "_tcp", "local"], TYPE_PTR, CLASS_IN | UNICAST_RESPONSE);
        let Some(Reply::Unicast(len)) = answer(&q, "", IP, &mut out) else { panic!() };
        let found = records(&out[..len]);
        let instance = "OSSM 42AB._ossm._tcp.local";
        let names: Vec<_> = found.iter().map(|(name, of, _)| (name.as_str(), *of)).collect();
        assert_eq!(names, [("_ossm._tcp.local", TYPE_PTR), (instance, TYPE_SRV), (instance, TYPE_TXT), ("ossm-42ab.local", TYPE_A)]);
        assert_eq!(found[0].2, b"\x09OSSM 42AB\x05_ossm\x04_tcp\x05local\x00");
        assert_eq!(found[1].2, b"\x00\x00\x00\x00\x00\x50\x09ossm-42ab\x05local\x00");
        assert_eq!(found[2].2, b"\x0fid=24587c7c42ab");
        // Asked for by its name
        for of in [TYPE_SRV, TYPE_TXT, TYPE_ANY] {
            let q = query(&["OSSM 42AB", "_ossm", "_tcp", "local"], of, CLASS_IN);
            let Some(Reply::Multicast(len)) = answer(&q, "", IP, &mut out) else { panic!() };
            assert_eq!(records(&out[..len]).len(), 3);
        }
        // The announcement has everything, and fits
        let len = NAMES.announcement(IP, &mut out).unwrap();
        assert_eq!(records(&out[..len]).len(), 5);
        assert_eq!(answer(&query(&["_http", "_tcp", "local"], TYPE_PTR, CLASS_IN), "", IP, &mut out), None);
    }

    #[test]
    fn answers_own_name() {
        let mut out = [0u8; 128];
        let reply = answer(&query(&["OSSM", "local"], TYPE_A, CLASS_IN), "ossm", IP, &mut out);
        let Some(Reply::Multicast(len)) = reply else { panic!("{reply:?}") };
        assert_eq!(&out[len - 4..len], &IP);
        assert_eq!(&out[..12], &[0, 0, 0x84, 0, 0, 0, 0, 1, 0, 0, 0, 0]);
        assert_eq!(&out[12..24], b"\x04ossm\x05local\x00");
    }

    #[test]
    fn unicast_when_asked() {
        let mut out = [0u8; 128];
        let reply = answer(&query(&["ossm", "local"], TYPE_ANY, CLASS_IN | UNICAST_RESPONSE), "ossm", IP, &mut out);
        assert!(matches!(reply, Some(Reply::Unicast(_))));
    }

    #[test]
    fn ignores_others() {
        let mut out = [0u8; 128];
        assert_eq!(answer(&query(&["other", "local"], TYPE_A, CLASS_IN), "ossm", IP, &mut out), None);
        assert_eq!(answer(&query(&["ossm", "local"], 28, CLASS_IN), "ossm", IP, &mut out), None);
        assert_eq!(answer(&query(&["ossm", "local", "x"], TYPE_A, CLASS_IN), "ossm", IP, &mut out), None);
        let mut response = query(&["ossm", "local"], TYPE_A, CLASS_IN);
        response[2] = 0x84;
        assert_eq!(answer(&response, "ossm", IP, &mut out), None);
        assert_eq!(answer(&[0; 5], "ossm", IP, &mut out), None);
    }

    #[test]
    fn follows_compression_and_stops_on_loops() {
        // Second question points back to the first name
        let mut q = query(&["ossm", "local"], TYPE_A, CLASS_IN);
        q[5] = 2;
        q.extend_from_slice(&[0xC0, 12, 0, 1, 0, 1]);
        let mut out = [0u8; 128];
        assert!(answer(&q, "ossm", IP, &mut out).is_some());
        // A pointer to itself
        let mut looped = std::vec![0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0xC0, 12, 0, 1, 0, 1];
        assert_eq!(answer(&looped, "ossm", IP, &mut out), None);
        looped.clear();
    }
}
