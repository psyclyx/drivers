//! Firmware transport for caller-supplied Android Packet Filter (APF)
//! images. The host supplies a trusted image for the reported version.
//! This codec handles only DHD framing and the firmware's data area.
//!
//! linux: `dhd_linux.c` _dhd_apf_add_filter and _dhd_apf_read_filter_data,
//! `dhd_common.c` dhd_download_blob, `include/wlioctl.h` wl_apf_program_t.
use super::{Blob, code};
use crate::{Fault, Invalid, Result};
use hw::ByteSource;

/// `PKT_FILTER_APF_ID`, the APF slot on a single interface.
pub const ID: u32 = 200;
/// `WL_APF_PROGRAM_MAX_SIZE`, the largest supported version-one memory.
pub const MAX: usize = 4096;
/// Filter header followed by the fixed APF header.
const PREFIX: usize = 12 + 8;
const VERSION: u16 = 1;

/// The filter instruction version and available memory, reported
/// separately from the fixed `wl_apf_program_t` envelope version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    version: u32,
    size: usize,
}
impl Limits {
    /// Check `apf_ver` and `apf_size_limit` before any image transfer.
    pub fn new(version: u32, size: u32) -> Result<Self> {
        if version == 0 || size == 0 || size > MAX as u32 {
            return Err(Fault::Response {
                code: code::GET_VAR,
            }
            .into());
        }
        Ok(Self {
            version,
            size: size as usize,
        })
    }
    /// Supported host instruction version.
    pub const fn version(self) -> u32 {
        self.version
    }
    /// Combined code and data bytes.
    pub const fn size(self) -> usize {
        self.size
    }
    /// Destination size for `apf_buf_get` including its internal header.
    pub const fn response(self) -> usize {
        self.size + 8
    }
}

/// An opaque program that fits the current firmware's advertised size.
pub struct Program<'a>(&'a [u8]);
impl<'a> Program<'a> {
    /// Validate program length. The host checks version and content.
    pub fn new(limits: Limits, bytes: &'a [u8]) -> Result<Self> {
        if bytes.is_empty() || bytes.len() > limits.size {
            return Err(Invalid::Command.into());
        }
        Ok(Self(bytes))
    }
    /// Number of DHD transfer records including the two nested headers.
    pub const fn chunks(&self) -> usize {
        (PREFIX + self.0.len()).div_ceil(Blob::CHUNK)
    }
    /// Encode one zero-based `apf_pkt_dload` segment in at most
    /// [`Blob::SCRATCH`] bytes. Restart at index zero after a partial
    /// download. The fragment offsets include the nested headers.
    pub fn chunk(&self, index: usize, out: &mut [u8]) -> Result<usize> {
        if index >= self.chunks() {
            return Err(Invalid::Command.into());
        }
        let start = index * Blob::CHUNK;
        let n = Blob::CHUNK.min(PREFIX + self.0.len() - start);
        // DL_TYPE_DRRBLOB for split iovars.
        let dst = Blob::download(3, n, index == 0, index + 1 == self.chunks(), out)?;
        let data = &mut dst[12..12 + n];
        if index == 0 {
            data[..4].copy_from_slice(&ID.to_le_bytes());
            data[4..8].copy_from_slice(&4u32.to_le_bytes()); // WL_PKT_FILTER_TYPE_APF_MATCH
            data[12..14].copy_from_slice(&VERSION.to_le_bytes());
            data[14..16].copy_from_slice(&(self.0.len() as u16).to_le_bytes());
            data[PREFIX..].copy_from_slice(&self.0[..n - PREFIX]);
        } else {
            data.copy_from_slice(&self.0[start - PREFIX..start - PREFIX + n]);
        }
        Ok(dst.len())
    }
}

/// Snapshot of the disabled filter. Data and counter layout belong to
/// the image supplied by the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Memory<'a> {
    /// Device installation timestamp.
    pub timestamp: u32,
    /// Installed instructions.
    pub program: &'a [u8],
    /// Remaining data memory.
    pub data: &'a [u8],
}
impl<'a> Memory<'a> {
    /// Require the advertised memory size and a valid header.
    pub fn parse(limits: Limits, bytes: &'a [u8]) -> Result<Self> {
        let bad = Fault::Response {
            code: code::GET_VAR,
        };
        if bytes.len() != limits.response() || bytes.u16_at(0) != VERSION {
            return Err(bad.into());
        }
        let n = usize::from(bytes.u16_at(2));
        if n == 0 || n > limits.size() {
            return Err(bad.into());
        }
        let (program, data) = bytes[8..].split_at(n);
        Ok(Self {
            timestamp: bytes.u32_at(4),
            program,
            data,
        })
    }
}
