//! Keeps the settings in the flash whole when the power goes while they are
//! written.
//!
//! Every write erases and rewrites the sector with all settings (the WiFi, the
//! access key, the control code, limits, presets). A second sector holds a copy
//! from the last start. The end of a sector, written last, has a seal: without
//! it the write was cut off, and the copy is used.

use crc::{CRC_32_ISO_HDLC, Crc};

const CRC: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);
pub const SECTOR_SIZE: usize = 4096;
const SEAL: [u8; 4] = *b"OSSE";
/// Records end before this
pub const SEAL_OFFSET: usize = SECTOR_SIZE - 8;

pub type Sector = [u8; SECTOR_SIZE];

/// Call after changing a sector, before writing it.
pub fn seal(sector: &mut Sector) {
    sector[SEAL_OFFSET..SEAL_OFFSET + 4].copy_from_slice(&SEAL);
    let crc = checksum(sector);
    sector[SEAL_OFFSET + 4..].copy_from_slice(&crc.to_le_bytes());
}

fn checksum(sector: &Sector) -> u32 {
    CRC.checksum(&sector[..SEAL_OFFSET])
}

fn written_to_the_end(sector: &Sector) -> bool {
    sector[SEAL_OFFSET..SEAL_OFFSET + 4] == SEAL
}

fn whole(sector: &Sector) -> bool {
    written_to_the_end(sector) && sector[SEAL_OFFSET + 4..] == checksum(sector).to_le_bytes()
}

/// What to do with the two sectors at a start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Repair {
    None,
    /// Seal the settings (nothing changes in them) and copy them
    Seal,
    /// Copy the settings
    Copy,
    /// The last write was cut off: back to the copy
    Restore,
}

pub fn check(settings: &Sector, copy: &Sector) -> Repair {
    if whole(settings) {
        return if settings == copy { Repair::None } else { Repair::Copy };
    }
    if whole(copy) && !written_to_the_end(settings) {
        return Repair::Restore;
    }
    // From firmware before the seal, or written by it since: it left the seal
    // of an earlier write. Each record has its own checksum.
    Repair::Seal
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::boxed::Box;

    fn sector(fill: u8) -> Box<Sector> {
        let mut sector = Box::new([0xFF; SECTOR_SIZE]);
        sector[..200].fill(fill);
        sector
    }

    fn sealed(fill: u8) -> Box<Sector> {
        let mut sector = sector(fill);
        seal(&mut sector);
        sector
    }

    #[test]
    fn a_first_start_and_an_update_from_older_firmware() {
        assert_eq!(check(&sector(0xFF), &sector(0xFF)), Repair::Seal);
        assert_eq!(check(&sector(1), &sector(0xFF)), Repair::Seal);
        assert_eq!(check(&sealed(1), &sector(0xFF)), Repair::Copy);
        assert_eq!(check(&sealed(1), &sealed(1)), Repair::None);
        assert_eq!(check(&sealed(2), &sealed(1)), Repair::Copy);
    }

    /// The power goes at any moment of the write.
    #[test]
    fn a_write_that_was_cut_off() {
        let (old, new) = (sealed(1), sealed(2));
        for written in (0..SECTOR_SIZE).step_by(4) {
            let mut settings = Box::new([0xFF; SECTOR_SIZE]);
            settings[..written].copy_from_slice(&new[..written]);
            let expected = match written {
                // The seal is there, its checksum is not: complete otherwise
                n if n > SEAL_OFFSET => Repair::Seal,
                _ => Repair::Restore,
            };
            assert_eq!(check(&settings, &old), expected, "{written}");
        }
        // During the erase
        let mut settings = old.clone();
        settings[100..].fill(0xFF);
        assert_eq!(check(&settings, &old), Repair::Restore);
        // While copying: the settings are whole
        let mut copy = old.clone();
        copy[..100].copy_from_slice(&new[..100]);
        assert_eq!(check(&new, &copy), Repair::Copy);
        assert_eq!(check(&new, &sector(0xFF)), Repair::Copy);
    }

    /// Older firmware changes a record and leaves the seal as it was.
    #[test]
    fn older_firmware_wrote_since() {
        let mut settings = sealed(1);
        settings[10] = 9;
        assert_eq!(check(&settings, &sealed(1)), Repair::Seal);
    }
}
