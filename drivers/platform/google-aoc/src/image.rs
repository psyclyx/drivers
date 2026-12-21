//! Signed image metadata and boot parameters. linux: aoc_firmware.c.
//! Layout checks here are separate from authentication by GSA.
use crate::{Error, Invalid, Result, Unsupported};
use hw::{Barrier, DmaBuffer, Fence};
/// Fixed-size GSA authentication page.
pub const HEADER: usize = 4096;
/// First word replacing the service directory before boot.
pub const PARAMETERS: u32 = 0x0a0c_da7a;
const BAD: Error = Error::Invalid(Invalid::Image);
/// One firmware-defined boot parameter. No implicit board settings.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Parameter {
    /// Firmware-defined key.
    pub key: u32,
    /// Supplied 32-bit value.
    pub value: u32,
}
/// Borrowed validated superbin and authentication metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image<'a> {
    header: &'a [u8; HEADER],
    body: &'a [u8],
    version: &'a [u8],
    uuid: &'a [u8],
    offset: usize,
    generation: u32,
    release: bool,
}
fn word(data: &[u8], offset: usize) -> Result<u32> {
    let bytes = data
        .get(offset..)
        .and_then(|b| b.first_chunk::<4>())
        .ok_or(BAD)?;
    Ok(u32::from_le_bytes(*bytes))
}
fn part(data: &[u8], offset: usize) -> Result<&[u8]> {
    let start = word(data, offset)? as usize;
    let size = word(data, offset + 4)? as usize;
    data.get(start..).and_then(|b| b.get(..size)).ok_or(BAD)
}
impl<'a> Image<'a> {
    /// Check header generation, superbin, boot and interface tables before
    /// allowing any of the image to be copied to the reserved region.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (header, body) = bytes.split_first_chunk::<HEADER>().ok_or(BAD)?;
        if word(header, 1024)? != 0x0043_4f41 || body.len() < 160 || word(body, 0)? != 0xaabb_ccdd {
            return Err(BAD);
        }
        let generation = word(header, 1028)?;
        if !matches!(generation, 1 | 2) {
            return Err(Error::Unsupported(Unsupported::Generation(generation)));
        }
        let offset = word(body, 12)? as usize;
        if offset < 160 || !offset.is_multiple_of(4) {
            return Err(BAD);
        }
        let _boot = part(body, 24)?;
        let uuid = part(body, 32)?;
        let v = &body[48..112];
        let n = v.iter().position(|&b| b == 0).ok_or(BAD)?;
        Ok(Self {
            header,
            body,
            version: &v[..n],
            uuid,
            offset,
            generation,
            release: word(body, 4)? == 1,
        })
    }
    /// Pass this page unchanged to GSA along with the staged body address.
    pub const fn header(&self) -> &'a [u8; HEADER] {
        self.header
    }
    /// Authentication format generation.
    pub const fn generation(&self) -> u32 {
        self.generation
    }
    /// Superbin bytes after the separate authentication page.
    pub const fn body(&self) -> &'a [u8] {
        self.body
    }
    /// Firmware version bytes.
    pub const fn version(&self) -> &'a [u8] {
        self.version
    }
    /// Method identifiers for the caller's ABI compatibility check.
    pub const fn interfaces(&self) -> &'a [u8] {
        self.uuid
    }
    /// True for release firmware.
    pub const fn release(&self) -> bool {
        self.release
    }
    /// Offset of the parameter and service area in the carveout.
    pub const fn ipc(&self) -> usize {
        self.offset
    }
}
/// Encoded parameter bytes including the header.
pub(crate) fn parameter_size(count: usize) -> Result<usize> {
    count
        .checked_add(1)
        .and_then(|n| n.checked_mul(12))
        .filter(|&n| u32::try_from(n).is_ok())
        .ok_or(Error::Invalid(Invalid::Parameters))
}
pub(crate) fn boot_data(
    mem: &mut impl DmaBuffer,
    h: &(impl Barrier + ?Sized),
    base: usize,
    params: &[Parameter],
) -> Result<()> {
    let len = parameter_size(params.len())?;
    if base > mem.len() || len > mem.len() - base {
        return Err(Error::Invalid(Invalid::Parameters));
    }
    mem.write_u32_le(base, PARAMETERS);
    mem.write_u32_le(base + 4, params.len() as u32);
    mem.write_u32_le(base + 8, len as u32);
    for (i, p) in params.iter().enumerate() {
        let start = base + 12 + 12 * i;
        mem.write_u32_le(start, p.key);
        mem.write_u32_le(start + 4, 4);
        mem.write_u32_le(start + 8, p.value);
    }
    mem.sync_for_device(base, len);
    h.fence(Fence::DmaWrite);
    Ok(())
}
