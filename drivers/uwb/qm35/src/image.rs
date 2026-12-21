//! Bounded parsing of caller-supplied, signed QM357xx firmware.
//!
//! linux: libqmrom/src/qm357xx_rom_common.c qm357xx_rom_unstitch_fw,
//! qm357xx_rom_fw_macro_pkg_get_fw_idx and qm357xx_rom_unpack_fw_pkg,
//! libqmrom/include/qm357xx_fwpkg.h, libfwupdater/src/fwupdater.c.
//!
//! This validates transport structure and ranges. The host authenticates
//! the selected artifact before requesting an update. The chip performs
//! its certificate, version and cryptographic checks. Opaque bytes are
//! forwarded unchanged.
use crate::{Invalid, Result};
use hw::ByteSource;

const MACRO: u32 = u32::from_be_bytes(*b"FWMP");
const PACKAGE: u32 = u32::from_be_bytes(*b"CFWP");
const IMAGES: u32 = u32::from_be_bytes(*b"IMGS");
const VERSION: u32 = 1 << 16;
/// Number of bytes in the firmware package header.
pub const HEADER: usize = 144;
/// Number of bytes in the image descriptor header.
pub const DESCRIPTORS: usize = 80;
/// Fixed-length certificate envelope.
pub const CERTIFICATES: usize = 2 * 840 + 868;
/// Maximum payload per updater transfer.
pub const CHUNK: usize = 3072;
/// Updates with multi-image containers use a ROM bootstrap followed by
/// a package written through the authenticated updater.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Four little-endian length-prefixed components.
    Stitched,
    /// One plaintext container sent through ROM.
    Package,
    /// Two-stage update.
    Macro,
}
/// Metadata of the package that carries the application. Version
/// encoding depends on the issuer. Keep the host's authorization and
/// rollback checks separate from this structural view.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Manifest<'a> {
    /// ICV or OEM package type.
    pub package_type: u8,
    /// Envelope declares encrypted application bytes.
    pub encrypted: bool,
    /// Opaque 32-byte version supplied by the issuer.
    pub version: &'a [u8],
    /// Declared payload length after the package header.
    pub payload_len: u32,
}
/// One validated update. Bytes are borrowed for the entire operation.
#[derive(Clone, Copy)]
pub struct Image<'a> {
    format: Format,
    parts: [&'a [u8]; 4],
    package: Option<&'a [u8]>,
}
pub(crate) fn bounds(data: &[u8], at: usize, min: usize) -> Result<core::ops::Range<usize>> {
    let raw = data
        .get(at..)
        .and_then(|d| d.get(..8))
        .ok_or(Invalid::Image)?;
    let begin = raw.u32_at(0) as usize;
    let n = raw.u32_at(4) as usize;
    let end = begin.checked_add(n).ok_or(Invalid::Image)?;
    if begin < min || n == 0 || end > data.len() {
        return Err(Invalid::Image.into());
    }
    Ok(begin..end)
}
fn parts(mut raw: &[u8]) -> Result<[&[u8]; 4]> {
    let mut parts = [&[][..]; 4];
    for part in &mut parts {
        let (len, tail) = raw.split_first_chunk().ok_or(Invalid::Image)?;
        let n = u32::from_le_bytes(*len) as usize;
        if n == 0 {
            return Err(Invalid::Image.into());
        }
        let (data, rest) = tail.split_at_checked(n).ok_or(Invalid::Image)?;
        *part = data;
        raw = rest;
    }
    if !raw.is_empty() {
        return Err(Invalid::Image.into());
    }
    Ok(parts)
}
fn envelope(data: &[u8]) -> Result<&[u8]> {
    let (header, body) = data.split_at_checked(HEADER).ok_or(Invalid::Image)?;
    if header.u32_at(0) != PACKAGE
        || header.u32_at(4) != VERSION
        || !matches!(header[8], 1 | 2)
        || header[9] > 1
        || header[10] != 0
        || body.len() < DESCRIPTORS + CERTIFICATES + 16
        || header.u32_at(124) as usize != body.len()
    {
        return Err(Invalid::Image.into());
    }
    Ok(body)
}
fn bootstrap(data: &[u8]) -> Result<[&[u8]; 4]> {
    let body = envelope(data)?;
    if data[9] != 0
        || body.u32_at(0) != IMAGES
        || body.u32_at(4) != VERSION
        || usize::from(body.u16_at(12)) != CERTIFICATES
        || body[14] != 1
    {
        return Err(Invalid::Image.into());
    }
    let offset = body.u32_at(8) as usize;
    if offset < DESCRIPTORS {
        return Err(Invalid::Image.into());
    }
    let end = offset.checked_add(CERTIFICATES).ok_or(Invalid::Image)?;
    let certs = body.get(offset..end).ok_or(Invalid::Image)?;
    let image = bounds(body, 16, DESCRIPTORS)?;
    if image.start < end && image.end > offset {
        return Err(Invalid::Image.into());
    }
    Ok([
        &certs[..840],
        &certs[840..1680],
        &certs[1680..],
        &body[image],
    ])
}
impl<'a> Image<'a> {
    /// Check every referenced span before entering the boot loader.
    pub fn parse(raw: &'a [u8]) -> Result<Self> {
        let magic = raw.get(..4).ok_or(Invalid::Image)?.u32_at(0);
        let (format, parts, package) = match magic {
            MACRO => {
                // Header, two descriptors and a 32-byte package hash.
                let minimum = 12 + 2 * 8 + 32;
                if raw.len() < minimum || raw[8] != 2 {
                    return Err(Invalid::Image.into());
                }
                let first = bounds(raw, 12, minimum)?;
                let second = bounds(raw, 20, minimum)?;
                if first.start < second.end && second.start < first.end {
                    return Err(Invalid::Image.into());
                }
                let package = &raw[second];
                envelope(package)?;
                if !package.len().is_multiple_of(4) {
                    return Err(Invalid::Image.into());
                }
                (Format::Macro, bootstrap(&raw[first])?, Some(package))
            }
            PACKAGE => (Format::Package, bootstrap(raw)?, Some(raw)),
            _ => (Format::Stitched, parts(raw)?, None),
        };
        if parts[0].get(12).is_none_or(|v| *v > 2)
            || parts[3].len() < 16
            || !parts[3].len().is_multiple_of(16)
        {
            return Err(Invalid::Image.into());
        }
        Ok(Self {
            format,
            parts,
            package,
        })
    }
    /// CFWP application header fields. In a macro these come from the
    /// second descriptor. Stitched images have no package header.
    pub fn manifest(self) -> Option<Manifest<'a>> {
        self.package.map(|header| Manifest {
            package_type: header[8],
            encrypted: header[9] != 0,
            version: &header[92..124],
            payload_len: header.u32_at(124),
        })
    }
    fn updater(self) -> Option<&'a [u8]> {
        self.package.filter(|_| self.format == Format::Macro)
    }
    /// Parsed container kind.
    pub const fn format(self) -> Format {
        self.format
    }
    /// Certificate lengths and secure image length sent through ROM.
    pub fn lengths(self) -> [usize; 4] {
        self.parts.map(<[u8]>::len)
    }
    /// Size of the second package if using the updater.
    pub fn updater_len(self) -> Option<usize> {
        self.updater().map(<[u8]>::len)
    }
    pub(crate) const fn parts(self) -> [&'a [u8]; 4] {
        self.parts
    }
    pub(crate) fn hbk(self) -> u8 {
        self.parts[0][12]
    }
    /// Updater transfer order. The first three items are the package
    /// header, image header and certificate envelope, then data chunks.
    pub fn chunks(self) -> impl Iterator<Item = &'a [u8]> {
        self.updater().into_iter().flat_map(|bytes| {
            let (header, tail) = bytes.split_at(HEADER);
            let (info, tail) = tail.split_at(DESCRIPTORS);
            let (certs, data) = tail.split_at(CERTIFICATES);
            [header, info, certs].into_iter().chain(data.chunks(CHUNK))
        })
    }
}
/// Updater wrapping sum over complete little-endian dwords. Alignment
/// is guaranteed for each chunk returned by [`Image::chunks`].
pub fn checksum(bytes: &[u8]) -> Result<u32> {
    let (words, rest) = bytes.as_chunks::<4>();
    if !rest.is_empty() {
        return Err(Invalid::Length.into());
    }
    Ok(words
        .iter()
        .fold(0u32, |sum, b| sum.wrapping_add(u32::from_le_bytes(*b))))
}
