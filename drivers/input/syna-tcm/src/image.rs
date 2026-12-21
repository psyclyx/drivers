//! Synaptics flash and host-download image validation.
//!
//! linux: synaptics_touchcom_func_base_flash.h syna_tcm_parse_fw_image,
//! synaptics_tcm_reflash.c reflash_parse_fw_image. The host supplies an
//! authenticated, part-appropriate image. CRC only detects corruption.

use crate::{Error, Invalid, Result};

/// Maximum area descriptors retained by the validator, including
/// unrecognized and non-programmable regions.
pub const MAX_AREAS: usize = 32;
const IMAGE: u32 = 0x4818_472b;
const AREA: u32 = 0x7c05_e516;
const BAD: Error = Error::Invalid(Invalid::Image);

/// Known partitions. The update path has no selector for boot, locking
/// or OTP storage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    /// Application firmware.
    Code,
    /// Application configuration.
    Config,
    /// In-cell display configuration.
    Display,
    /// Separate test firmware on dual-image devices.
    Production,
    /// Open and short tuning.
    OpenShort,
    /// Production parameter data.
    Ppdt,
    /// Host-downloaded code for an F35 target.
    Host,
    /// ROM boot application.
    Rom,
}
impl Area {
    fn identify(name: &[u8]) -> Option<Self> {
        let used = name.iter().rposition(|&b| b != 0 && b != b' ')?;
        match &name[..=used] {
            b"APP_CODE" => Some(Self::Code),
            b"APP_CONFIG" => Some(Self::Config),
            b"DISPLAY" => Some(Self::Display),
            b"APP_PROD_TEST" => Some(Self::Production),
            b"OPEN_SHORT" => Some(Self::OpenShort),
            b"PPDT" => Some(Self::Ppdt),
            b"F35_APP_CODE" => Some(Self::Host),
            b"ROMBOOT_APP_CODE" => Some(Self::Rom),
            _ => None,
        }
    }
}
/// A checksum-verified section.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Section<'a> {
    /// Address in bytes, converted from 16-bit words.
    pub address: u32,
    /// Descriptor flags as supplied by the producer.
    pub flags: u32,
    /// Firmware or configuration contents.
    pub data: &'a [u8],
}
/// Firmware and configuration IDs from an application header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Version {
    /// Firmware build ID.
    pub build: u32,
    /// Padded customer configuration ID.
    pub config: [u8; 16],
}

fn u32_at(data: &[u8], at: usize) -> Result<u32> {
    let bytes = data
        .get(at..)
        .and_then(<[u8]>::first_chunk::<4>)
        .ok_or(BAD)?;
    Ok(u32::from_le_bytes(*bytes))
}
impl Version {
    /// Parse the configuration header before declaring an image usable.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let config = *data
            .get(18..)
            .and_then(<[u8]>::first_chunk::<16>)
            .ok_or(BAD)?;
        Ok(Self {
            build: u32_at(data, 14)?,
            config,
        })
    }
}

/// Validated image. Firmware payloads stay in the borrowed input.
#[derive(Debug)]
pub struct Image<'a> {
    sections: [Option<Section<'a>>; 8],
    version: Version,
}
impl<'a> Image<'a> {
    /// Validate the entire area table before any update operation.
    /// Reject overlapping file extents, repeated known sections and
    /// short descriptors. Unknown sections are checksum-checked and
    /// excluded from all updates.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        if u32_at(data, 0)? != IMAGE {
            return Err(BAD);
        }
        let count = u32_at(data, 4)? as usize;
        if !(1..=MAX_AREAS).contains(&count) {
            return Err(BAD);
        }
        let end = 8 + 4 * count;
        let table = data.get(8..end).ok_or(BAD)?;
        let mut spans = [(0usize, 0usize); MAX_AREAS];
        let mut sections = [None; 8];
        for (i, word) in table.as_chunks::<4>().0.iter().enumerate() {
            let offset = u32_at(word, 0)? as usize;
            if offset < end {
                return Err(BAD);
            }
            let (descriptor, tail) = data
                .get(offset..)
                .and_then(<[u8]>::split_first_chunk::<36>)
                .ok_or(BAD)?;
            if u32_at(descriptor, 0)? != AREA {
                return Err(BAD);
            }
            let size = u32_at(descriptor, 28)?;
            let bytes = tail.get(..size as usize).ok_or(BAD)?;
            let stop = data.len() - (tail.len() - bytes.len());
            if spans[..i].iter().any(|&(a, b)| offset < b && a < stop) {
                return Err(BAD);
            }
            spans[i] = (offset, stop);
            let address = u32_at(descriptor, 24)?.checked_mul(2).ok_or(BAD)?;
            address.checked_add(size).ok_or(BAD)?;
            let checksum = !hw::crc32::le(!0, bytes);
            if checksum != u32_at(descriptor, 32)? {
                return Err(Invalid::Checksum.into());
            }
            if let Some(area) = Area::identify(&descriptor[4..20]) {
                let slot = &mut sections[area as usize];
                if slot.is_some() || size == 0 {
                    return Err(BAD);
                }
                *slot = Some(Section {
                    address,
                    flags: u32_at(descriptor, 20)?,
                    data: bytes,
                });
            }
        }
        let version = Version::parse(sections[Area::Config as usize].ok_or(BAD)?.data)?;
        Ok(Self { sections, version })
    }
    /// Find a known area.
    pub const fn section(&self, area: Area) -> Option<Section<'a>> {
        self.sections[area as usize]
    }
    /// Application identity embedded in APP_CONFIG.
    pub const fn version(&self) -> Version {
        self.version
    }
}
