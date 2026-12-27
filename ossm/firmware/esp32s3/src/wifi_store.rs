//! Persists the WiFi settings a remote sent, the WebSocket access key, the
//! control code and the safety limits (`websocket` feature).
//!
//! Records in the last sector of the `nvs` partition. Nothing else uses
//! that partition in this firmware. The sector before it holds a copy, for when
//! the power goes during a write (see `ble_remote::sector`).

use alloc::vec::Vec;

use ble_remote::sector::{self, Repair, SEAL_OFFSET, Sector};
use ble_remote::wifi_record::{self, WifiChoice};
use crc::{CRC_32_ISO_HDLC, Crc};
use embedded_storage::{ReadStorage, Storage};
use esp_bootloader_esp_idf::partitions::{
    DataPartitionSubType, PARTITION_TABLE_MAX_LEN, PartitionType, read_partition_table,
};
use log::{error, info, warn};
use ossm::access::{AppName, MAX_APPS, NAME_SIZE, PairedApp};

const SECTOR_SIZE: u32 = 4096;
const VERSION: u8 = 1;

const CRC: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// The access key record: magic, version, key, crc
const KEY_MAGIC: [u8; 4] = *b"OSKY";
const KEY_RECORD_OFFSET: u32 = 512;
const KEY_CRC_OFFSET: usize = 5 + 32;
const KEY_RECORD_SIZE: usize = KEY_CRC_OFFSET + 4;

/// The control code record: magic, version, 6 ASCII digits, crc
const CODE_MAGIC: [u8; 4] = *b"OSCC";
const CODE_RECORD_OFFSET: u32 = 1024;
const CODE_CRC_OFFSET: usize = 5 + 6;
const CODE_RECORD_SIZE: usize = CODE_CRC_OFFSET + 4;

/// The safety limits record: magic, version, 4 little-endian f32 (speed,
/// depth, stroke, acceleration), crc
const LIMITS_MAGIC: [u8; 4] = *b"OSLM";
const LIMITS_RECORD_OFFSET: u32 = 1536;
const LIMITS_CRC_OFFSET: usize = 5 + 16;
const LIMITS_RECORD_SIZE: usize = LIMITS_CRC_OFFSET + 4;

/// The machine's own name: magic, version, name filled up with zeros, crc.
/// Erased when it has none
const NAME_MAGIC: [u8; 4] = *b"OSNM";
const NAME_RECORD_OFFSET: u32 = 1792;
const NAME_CRC_OFFSET: usize = 5 + NAME_SIZE;
const NAME_RECORD_SIZE: usize = NAME_CRC_OFFSET + 4;
const _: () = assert!(LIMITS_RECORD_OFFSET as usize + LIMITS_RECORD_SIZE <= NAME_RECORD_OFFSET as usize);
const _: () = assert!(NAME_RECORD_OFFSET as usize + NAME_RECORD_SIZE <= SNAPSHOT_OFFSET as usize);

/// Presets and the last settings: magic, version, slot, 32 bytes (see
/// `web_telemetry::presets::Snapshot`), crc. One record per slot, the last
/// settings in slot `SLOTS`.
const SNAPSHOT_MAGIC: [u8; 4] = *b"OSPR";
const SNAPSHOT_OFFSET: u32 = 2048;
const SNAPSHOT_STRIDE: u32 = 64;
const SNAPSHOT_DATA: usize = 6;
const SNAPSHOT_CRC_OFFSET: usize = SNAPSHOT_DATA + web_telemetry::presets::RECORD_BYTES;
const SNAPSHOT_RECORD_SIZE: usize = SNAPSHOT_CRC_OFFSET + 4;
const _: () = assert!(SNAPSHOT_RECORD_SIZE as u32 <= SNAPSHOT_STRIDE);
const _: () = assert!(SNAPSHOT_OFFSET + SNAPSHOT_STRIDE * (web_telemetry::presets::SLOTS as u32 + 1) <= SECTOR_SIZE);

/// The motor tuning: magic, version, data (see `ossm::tuning::Saved`), crc
const TUNING_MAGIC: [u8; 4] = *b"OSTU";
const TUNING_RECORD_OFFSET: u32 = 2560;
const TUNING_CRC_OFFSET: usize = 5 + ossm::tuning::Saved::BYTES;
const TUNING_RECORD_SIZE: usize = TUNING_CRC_OFFSET + 4;

/// The apps with a key of their own: magic, version, how many, room for all
/// of them, crc
const APPS_MAGIC: [u8; 4] = *b"OSAP";
const APPS_RECORD_OFFSET: u32 = 3072;
const APPS_DATA: usize = 6;
const APPS_CRC_OFFSET: usize = APPS_DATA + PairedApp::BYTES * MAX_APPS;
const APPS_RECORD_SIZE: usize = APPS_CRC_OFFSET + 4;
const _: () = assert!(TUNING_RECORD_OFFSET as usize + TUNING_RECORD_SIZE <= APPS_RECORD_OFFSET as usize);
const _: () = assert!(APPS_RECORD_OFFSET as usize + APPS_RECORD_SIZE <= SEAL_OFFSET);
const _: () = assert!(wifi_record::RECORD_SIZE as u32 <= KEY_RECORD_OFFSET);
const _: () = assert!(SNAPSHOT_OFFSET + SNAPSHOT_STRIDE * (web_telemetry::presets::SLOTS as u32 + 1) <= TUNING_RECORD_OFFSET);

#[derive(Clone, Copy)]
pub struct WifiStore {
    offset: u32,
    /// `None` when the partition has only one sector
    copy_offset: Option<u32>,
}

/// On the heap, and `None` when there is no room: 4 KB is much for the stack.
fn read_sector(offset: u32) -> Option<alloc::boxed::Box<Sector>> {
    let mut data = Vec::new();
    data.try_reserve_exact(SECTOR_SIZE as usize).ok()?;
    data.resize(SECTOR_SIZE as usize, 0u8);
    crate::flash::with(|flash| flash.read(offset, &mut data))?.ok()?;
    data.into_boxed_slice().try_into().ok()
}

impl WifiStore {
    /// Find the storage location.
    ///
    /// Must be called before the second core runs: reading the flash while the
    /// other core executes from it is not safe.
    pub fn new() -> Option<Self> {
        let mut table = [0u8; PARTITION_TABLE_MAX_LEN];
        let nvs = crate::flash::with(|flash| {
            read_partition_table(flash, &mut table).ok().and_then(|table| {
                table
                    .find_partition(PartitionType::Data(DataPartitionSubType::Nvs))
                    .ok()
                    .flatten()
                    .map(|nvs| (nvs.offset(), nvs.len()))
            })
        })
        .flatten();
        let (nvs_offset, nvs_len) = match nvs {
            Some(nvs) => nvs,
            None => {
                error!("No nvs partition, WiFi settings from remotes can not be stored");
                return None;
            }
        };

        Some(Self {
            offset: nvs_offset + nvs_len - SECTOR_SIZE,
            copy_offset: (nvs_len >= 2 * SECTOR_SIZE).then(|| nvs_offset + nvs_len - 2 * SECTOR_SIZE),
        })
    }

    /// The stored settings, if any. Same restriction as [`new`](Self::new).
    pub fn load(&mut self) -> Option<WifiChoice> {
        let mut record = [0u8; wifi_record::RECORD_SIZE];
        crate::flash::with(|flash| flash.read(self.offset, &mut record))?.ok()?;
        wifi_record::decode(&record)
    }

    /// Puts the settings back when the power went during the last write, and
    /// keeps the copy up to date. Writes only when something changed since the
    /// last start. Same restriction as [`new`](Self::new).
    pub fn repair(&mut self) {
        let Some(copy_offset) = self.copy_offset else { return };
        let (Some(mut settings), Some(copy)) = (read_sector(self.offset), read_sector(copy_offset)) else {
            warn!("Could not check the stored settings");
            return;
        };
        let write = |offset: u32, data: &Sector| {
            if !matches!(crate::flash::with(|flash| flash.write(offset, data)), Some(Ok(()))) {
                warn!("Could not write the stored settings or their copy");
            }
        };
        match sector::check(&settings, &copy) {
            Repair::None => {}
            Repair::Copy => write(copy_offset, &settings),
            Repair::Restore => {
                warn!("The power went while settings were stored: going back to those of the last start");
                write(self.offset, &copy);
            }
            Repair::Seal => {
                sector::seal(&mut settings);
                // The copy first: then one of the two is whole at any moment
                write(copy_offset, &settings);
                write(self.offset, &settings);
            }
        }
    }

    /// Writes a record, and the whole sector with it. Same restriction as
    /// [`save`](Self::save).
    fn write(&self, offset: u32, record: &[u8]) -> bool {
        let start = (offset - self.offset) as usize;
        let Some(mut settings) = read_sector(self.offset) else { return false };
        settings[start..start + record.len()].copy_from_slice(record);
        sector::seal(&mut settings);
        match crate::flash::with(|flash| flash.write(self.offset, settings.as_slice())) {
            Some(Ok(())) => true,
            Some(Err(err)) => {
                warn!("Could not write the settings: {:?}", err);
                false
            }
            None => false,
        }
    }

    /// The stored WebSocket access key, if any. Same restriction as [`new`](Self::new).
    pub fn load_key(&mut self) -> Option<[u8; 32]> {
        let mut record = [0u8; KEY_RECORD_SIZE];
        crate::flash::with(|flash| flash.read(self.offset + KEY_RECORD_OFFSET, &mut record))?.ok()?;
        if record[..4] != KEY_MAGIC || record[4] != VERSION {
            return None;
        }
        let crc = u32::from_le_bytes(record[KEY_CRC_OFFSET..].try_into().ok()?);
        if crc != CRC.checksum(&record[..KEY_CRC_OFFSET]) {
            warn!("Stored access key is corrupt");
            return None;
        }
        record[5..KEY_CRC_OFFSET].try_into().ok()
    }

    /// The stored control code, if any. Same restriction as [`new`](Self::new).
    pub fn load_code(&mut self) -> Option<[u8; 6]> {
        let mut record = [0u8; CODE_RECORD_SIZE];
        crate::flash::with(|flash| flash.read(self.offset + CODE_RECORD_OFFSET, &mut record))?.ok()?;
        if record[..4] != CODE_MAGIC || record[4] != VERSION {
            return None;
        }
        let crc = u32::from_le_bytes(record[CODE_CRC_OFFSET..].try_into().ok()?);
        if crc != CRC.checksum(&record[..CODE_CRC_OFFSET]) {
            warn!("Stored control code is corrupt");
            return None;
        }
        let code: [u8; 6] = record[5..CODE_CRC_OFFSET].try_into().ok()?;
        code.iter().all(u8::is_ascii_digit).then_some(code)
    }

    /// The stored safety limits, if any and valid. Same restriction as [`new`](Self::new).
    pub fn load_limits(&mut self) -> Option<ossm::safety::SafetyLimits> {
        let mut record = [0u8; LIMITS_RECORD_SIZE];
        crate::flash::with(|flash| flash.read(self.offset + LIMITS_RECORD_OFFSET, &mut record))?.ok()?;
        if record[..4] != LIMITS_MAGIC || record[4] != VERSION {
            return None;
        }
        let crc = u32::from_le_bytes(record[LIMITS_CRC_OFFSET..].try_into().ok()?);
        if crc != CRC.checksum(&record[..LIMITS_CRC_OFFSET]) {
            warn!("Stored safety limits are corrupt");
            return None;
        }
        let value = |i: usize| -> Option<f32> {
            Some(f32::from_le_bytes(record[5 + 4 * i..9 + 4 * i].try_into().ok()?))
        };
        let limits = ossm::safety::SafetyLimits {
            speed: value(0)?,
            depth: value(1)?,
            stroke: value(2)?,
            acceleration: value(3)?,
        };
        if !limits.valid() {
            warn!("Stored safety limits are out of range");
            return None;
        }
        Some(limits)
    }

    /// Store the safety limits. Same restriction as [`save`](Self::save).
    pub fn save_limits(&mut self, limits: &ossm::safety::SafetyLimits) -> bool {
        let mut record = [0u8; LIMITS_RECORD_SIZE];
        record[..4].copy_from_slice(&LIMITS_MAGIC);
        record[4] = VERSION;
        for (i, value) in [limits.speed, limits.depth, limits.stroke, limits.acceleration].into_iter().enumerate() {
            record[5 + 4 * i..9 + 4 * i].copy_from_slice(&value.to_le_bytes());
        }
        let crc = CRC.checksum(&record[..LIMITS_CRC_OFFSET]);
        record[LIMITS_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        let offset = self.offset + LIMITS_RECORD_OFFSET;
        let stored = self.write(offset, &record);
        if stored {
            info!("Stored the safety limits");
        }
        stored
    }

    /// The name the user gave the machine, if any. Same restriction as [`new`](Self::new).
    pub fn load_name(&mut self) -> Option<AppName> {
        let mut record = [0u8; NAME_RECORD_SIZE];
        crate::flash::with(|flash| flash.read(self.offset + NAME_RECORD_OFFSET, &mut record))?.ok()?;
        if record[..4] != NAME_MAGIC || record[4] != VERSION {
            return None;
        }
        if record[NAME_CRC_OFFSET..] != CRC.checksum(&record[..NAME_CRC_OFFSET]).to_le_bytes() {
            warn!("The stored name is corrupt");
            return None;
        }
        let name = &record[5..NAME_CRC_OFFSET];
        let end = name.iter().position(|byte| *byte == 0).unwrap_or(NAME_SIZE);
        AppName::new(core::str::from_utf8(&name[..end]).ok()?)
    }

    /// Store the name, or erase it (`None`). Same restriction as [`save`](Self::save).
    pub fn save_name(&mut self, name: Option<AppName>) -> bool {
        let mut record = [0xFFu8; NAME_RECORD_SIZE];
        if let Some(name) = name {
            record[..4].copy_from_slice(&NAME_MAGIC);
            record[4] = VERSION;
            record[5..NAME_CRC_OFFSET].copy_from_slice(name.bytes());
            let crc = CRC.checksum(&record[..NAME_CRC_OFFSET]);
            record[NAME_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        }
        let stored = self.write(self.offset + NAME_RECORD_OFFSET, &record);
        if stored {
            info!("Stored the name");
        }
        stored
    }

    /// The stored preset `slot`, or the last settings (`slot` = `SLOTS`).
    /// Same restriction as [`new`](Self::new).
    pub fn load_snapshot(&mut self, slot: usize) -> Option<web_telemetry::presets::Snapshot> {
        let mut record = [0u8; SNAPSHOT_RECORD_SIZE];
        let offset = self.offset + SNAPSHOT_OFFSET + SNAPSHOT_STRIDE * slot as u32;
        crate::flash::with(|flash| flash.read(offset, &mut record))?.ok()?;
        if record[..4] != SNAPSHOT_MAGIC || record[4] != VERSION || usize::from(record[5]) != slot {
            return None;
        }
        let crc = u32::from_le_bytes(record[SNAPSHOT_CRC_OFFSET..].try_into().ok()?);
        if crc != CRC.checksum(&record[..SNAPSHOT_CRC_OFFSET]) {
            warn!("Stored preset {} is corrupt", slot);
            return None;
        }
        web_telemetry::presets::Snapshot::from_bytes(record[SNAPSHOT_DATA..SNAPSHOT_CRC_OFFSET].try_into().ok()?)
    }

    /// Store preset `slot` or the last settings, or erase it (`None`). Same
    /// restriction as [`save`](Self::save).
    pub fn save_snapshot(&mut self, slot: usize, data: Option<&[u8; web_telemetry::presets::RECORD_BYTES]>) -> bool {
        let mut record = [0xFFu8; SNAPSHOT_RECORD_SIZE];
        if let Some(data) = data {
            record[..4].copy_from_slice(&SNAPSHOT_MAGIC);
            record[4] = VERSION;
            record[5] = slot as u8;
            record[SNAPSHOT_DATA..SNAPSHOT_CRC_OFFSET].copy_from_slice(data);
            let crc = CRC.checksum(&record[..SNAPSHOT_CRC_OFFSET]);
            record[SNAPSHOT_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        }
        let offset = self.offset + SNAPSHOT_OFFSET + SNAPSHOT_STRIDE * slot as u32;
        self.write(offset, &record)
    }

    /// The stored motor tuning, if any and valid. Same restriction as [`new`](Self::new).
    pub fn load_tuning(&mut self) -> Option<ossm::tuning::Saved> {
        let mut record = [0u8; TUNING_RECORD_SIZE];
        crate::flash::with(|flash| flash.read(self.offset + TUNING_RECORD_OFFSET, &mut record))?.ok()?;
        if record[..4] != TUNING_MAGIC || record[4] != VERSION {
            return None;
        }
        let crc = u32::from_le_bytes(record[TUNING_CRC_OFFSET..].try_into().ok()?);
        if crc != CRC.checksum(&record[..TUNING_CRC_OFFSET]) {
            warn!("Stored motor tuning is corrupt");
            return None;
        }
        ossm::tuning::Saved::from_bytes(record[5..TUNING_CRC_OFFSET].try_into().ok()?)
    }

    /// Store the motor tuning. Same restriction as [`save`](Self::save).
    pub fn save_tuning(&mut self, saved: &ossm::tuning::Saved) -> bool {
        let mut record = [0u8; TUNING_RECORD_SIZE];
        record[..4].copy_from_slice(&TUNING_MAGIC);
        record[4] = VERSION;
        record[5..TUNING_CRC_OFFSET].copy_from_slice(&saved.to_bytes());
        let crc = CRC.checksum(&record[..TUNING_CRC_OFFSET]);
        record[TUNING_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        let offset = self.offset + TUNING_RECORD_OFFSET;
        let stored = self.write(offset, &record);
        if stored {
            info!("Stored the motor tuning");
        }
        stored
    }

    /// The stored apps, none when there are none. Same restriction as [`new`](Self::new).
    pub fn load_apps(&mut self) -> heapless::Vec<PairedApp, MAX_APPS> {
        let none = heapless::Vec::new();
        let mut record = [0u8; APPS_RECORD_SIZE];
        let read = crate::flash::with(|flash| flash.read(self.offset + APPS_RECORD_OFFSET, &mut record));
        if !matches!(read, Some(Ok(()))) || record[..4] != APPS_MAGIC || record[4] != VERSION {
            return none;
        }
        if record[APPS_CRC_OFFSET..] != CRC.checksum(&record[..APPS_CRC_OFFSET]).to_le_bytes() {
            warn!("Stored apps are corrupt: they have to pair again");
            return none;
        }
        record[APPS_DATA..APPS_CRC_OFFSET]
            .chunks_exact(PairedApp::BYTES)
            .take(usize::from(record[5]))
            .filter_map(|bytes| PairedApp::from_bytes(bytes.try_into().ok()?))
            .collect()
    }

    /// Store the apps, all of them. Same restriction as [`save`](Self::save).
    pub fn save_apps(&mut self, apps: &[PairedApp]) -> bool {
        let mut record = [0u8; APPS_RECORD_SIZE];
        record[..4].copy_from_slice(&APPS_MAGIC);
        record[4] = VERSION;
        record[5] = apps.len().min(MAX_APPS) as u8;
        for (app, bytes) in apps.iter().zip(record[APPS_DATA..APPS_CRC_OFFSET].chunks_exact_mut(PairedApp::BYTES)) {
            bytes.copy_from_slice(&app.to_bytes());
        }
        let crc = CRC.checksum(&record[..APPS_CRC_OFFSET]);
        record[APPS_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        self.write(self.offset + APPS_RECORD_OFFSET, &record)
    }

    /// Store the control code. Same restriction as [`save`](Self::save).
    pub fn save_code(&mut self, code: &[u8; 6]) -> bool {
        let mut record = [0u8; CODE_RECORD_SIZE];
        record[..4].copy_from_slice(&CODE_MAGIC);
        record[4] = VERSION;
        record[5..CODE_CRC_OFFSET].copy_from_slice(code);
        let crc = CRC.checksum(&record[..CODE_CRC_OFFSET]);
        record[CODE_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        let offset = self.offset + CODE_RECORD_OFFSET;
        let stored = self.write(offset, &record);
        if stored {
            info!("Stored the control code");
        }
        stored
    }

    /// Store the WebSocket access key. Same restriction as [`save`](Self::save).
    pub fn save_key(&mut self, key: &[u8; 32]) -> bool {
        let mut record = [0u8; KEY_RECORD_SIZE];
        record[..4].copy_from_slice(&KEY_MAGIC);
        record[4] = VERSION;
        record[5..KEY_CRC_OFFSET].copy_from_slice(key);
        let crc = CRC.checksum(&record[..KEY_CRC_OFFSET]);
        record[KEY_CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
        let offset = self.offset + KEY_RECORD_OFFSET;
        let stored = self.write(offset, &record);
        if stored {
            info!("Stored the access key");
        }
        stored
    }

    /// Store the WiFi choice.
    ///
    /// Stops the motion core for the duration of the write (tens of ms), so
    /// only call this while the machine is not moving.
    pub fn save(&mut self, choice: &WifiChoice) -> bool {
        let stored = self.write(self.offset, &wifi_record::encode(choice));
        if stored {
            info!("Stored WiFi settings");
        }
        stored
    }
}
