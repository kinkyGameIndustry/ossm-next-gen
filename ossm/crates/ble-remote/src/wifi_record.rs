//! The WiFi choice as it is stored: whether to use the home WiFi, and the
//! network, which stays known while the machine works without it.

use crc::{CRC_32_ISO_HDLC, Crc};
use heapless::String;

use crate::provisioning::{MAX_PASSWORD_LENGTH, MAX_SSID_LENGTH, WifiMode};

const CRC: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);
const MAGIC: [u8; 4] = *b"OSWF";
const VERSION: u8 = 1;
const MODE_DIRECT: u8 = 0;
const MODE_HOME: u8 = 1;

// magic, version, mode, ssid length, password length, ssid, password, crc
const PASSWORD_OFFSET: usize = 8 + MAX_SSID_LENGTH;
const CRC_OFFSET: usize = PASSWORD_OFFSET + MAX_PASSWORD_LENGTH;
pub const RECORD_SIZE: usize = CRC_OFFSET + 4;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Network {
    pub ssid: String<MAX_SSID_LENGTH>,
    pub password: String<MAX_PASSWORD_LENGTH>,
}

/// What the machine does about WiFi. Using the home WiFi needs a network.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct WifiChoice {
    home: bool,
    network: Option<Network>,
}

impl WifiChoice {
    pub fn network(&self) -> Option<&Network> {
        self.network.as_ref()
    }

    /// Whether it wants to be on the home WiFi.
    pub fn home(&self) -> bool {
        self.home
    }

    /// The network to be on, `None` for direct.
    pub fn in_use(&self) -> Option<&Network> {
        self.network.as_ref().filter(|_| self.home)
    }

    /// The same, without WiFi. The network stays known.
    pub fn direct(&self) -> Self {
        Self { home: false, network: self.network.clone() }
    }

    /// The same, on the network it knows. `None` without one.
    pub fn back_home(&self) -> Option<Self> {
        self.network.is_some().then(|| Self { home: true, network: self.network.clone() })
    }
}

/// What a remote sent over Bluetooth.
impl From<WifiMode> for WifiChoice {
    fn from(mode: WifiMode) -> Self {
        match mode {
            WifiMode::Direct => Self::default(),
            WifiMode::Home { ssid, password } => Self { home: true, network: Some(Network { ssid, password }) },
        }
    }
}

/// Firmware from before the remembered network reads a direct choice as
/// direct, and forgets the network.
pub fn encode(choice: &WifiChoice) -> [u8; RECORD_SIZE] {
    let mut record = [0u8; RECORD_SIZE];
    record[..4].copy_from_slice(&MAGIC);
    record[4] = VERSION;
    record[5] = if choice.in_use().is_some() { MODE_HOME } else { MODE_DIRECT };
    if let Some(Network { ssid, password }) = &choice.network {
        record[6] = ssid.len() as u8;
        record[7] = password.len() as u8;
        record[8..8 + ssid.len()].copy_from_slice(ssid.as_bytes());
        record[PASSWORD_OFFSET..PASSWORD_OFFSET + password.len()].copy_from_slice(password.as_bytes());
    }
    let crc = CRC.checksum(&record[..CRC_OFFSET]);
    record[CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
    record
}

/// `None` when there is no record, or a damaged one.
pub fn decode(record: &[u8; RECORD_SIZE]) -> Option<WifiChoice> {
    if record[..4] != MAGIC || record[4] != VERSION {
        return None;
    }
    let crc = u32::from_le_bytes(record[CRC_OFFSET..].try_into().ok()?);
    if crc != CRC.checksum(&record[..CRC_OFFSET]) {
        return None;
    }
    let home = match record[5] {
        MODE_DIRECT => false,
        MODE_HOME => true,
        _ => return None,
    };
    let (ssid_len, password_len) = (usize::from(record[6]), usize::from(record[7]));
    if ssid_len == 0 {
        return (!home).then(WifiChoice::default);
    }
    if ssid_len > MAX_SSID_LENGTH || password_len > MAX_PASSWORD_LENGTH {
        return None;
    }
    let network = Network {
        ssid: text(&record[8..8 + ssid_len])?,
        password: text(&record[PASSWORD_OFFSET..PASSWORD_OFFSET + password_len])?,
    };
    Some(WifiChoice { home, network: Some(network) })
}

fn text<const N: usize>(bytes: &[u8]) -> Option<String<N>> {
    let mut out = String::new();
    out.push_str(core::str::from_utf8(bytes).ok()?).ok()?;
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn network(ssid: &str, password: &str) -> WifiChoice {
        WifiMode::Home { ssid: ssid.try_into().unwrap(), password: password.try_into().unwrap() }.into()
    }

    #[test]
    fn choices_come_back_as_stored() {
        let home = network("MyNetwork", "secret123");
        let longest = network(&"S".repeat(32), &"p".repeat(64));
        for choice in [
            WifiChoice::default(),
            home.clone(),
            home.direct(),
            network("Open Cafe", ""),
            network("Café ☕", "pässwörd").direct(),
            longest.clone(),
            longest.direct(),
        ] {
            assert_eq!(decode(&encode(&choice)), Some(choice));
        }
    }

    #[test]
    fn direct_keeps_the_network_until_it_is_forgotten() {
        let home = network("MyNetwork", "secret123");
        let direct = home.direct();
        assert_eq!((direct.home(), direct.in_use()), (false, None));
        assert_eq!(direct.network(), home.network());
        assert_eq!(direct.back_home(), Some(home));
        assert_eq!(WifiChoice::from(WifiMode::Direct).back_home(), None);
    }

    /// As earlier firmware wrote it.
    #[test]
    fn older_records() {
        let mut old = [0u8; RECORD_SIZE];
        old[..6].copy_from_slice(b"OSWF\x01\x00");
        let crc = CRC.checksum(&old[..CRC_OFFSET]);
        old[CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(decode(&old), Some(WifiChoice::default()));
        // And a direct choice is still direct for it: the same byte
        assert_eq!(encode(&network("MyNetwork", "secret123").direct())[5], 0);
    }

    #[test]
    fn damaged_records() {
        assert_eq!(decode(&[0xFF; RECORD_SIZE]), None);
        let good = encode(&network("MyNetwork", "secret123"));
        for i in 0..RECORD_SIZE {
            let mut bad = good;
            bad[i] ^= 0x10;
            assert_eq!(decode(&bad), None, "byte {i}");
        }
    }
}
