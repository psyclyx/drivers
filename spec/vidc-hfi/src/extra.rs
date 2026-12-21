//! Per-frame metadata. The record header is five dwords. Declared
//! sizes include padding, payload sizes exclude it.
use crate::{Error, Result};
mod content;
pub use content::{Content, RoiHeader};
/// Encoder region-of-interest quantizer map.
pub const ROI_QP: u32 = 0x13;
/// HDR mastering display primaries and luminance.
pub const MASTERING_DISPLAY: u32 = 0x15;
/// HDR content light level.
pub const CONTENT_LIGHT: u32 = 0x16;
/// Dynamic HDR10+ metadata.
pub const HDR10_PLUS: u32 = 0x1a;
/// Computer vision metadata for encoder use.
pub const CVP: u32 = 0x1b;
/// Histogram of HDR samples.
pub const HDR_HISTOGRAM: u32 = 0x7f10_0008;
/// Indexed ratio.
pub const ASPECT_RATIO: u32 = 0x7f10_0003;
/// Input rectangle index.
pub const INPUT_CROP: u32 = 0x0700_000e;
/// Decoded rectangle and signatures.
pub const OUTPUT_CROP: u32 = 0x0700_000f;
/// Video signal and color information.
pub const VUI_DISPLAY: u32 = 0x7f10_0006;
/// `HFI_EXTRADATA_NONE`.
pub const NONE: u32 = 0x0;
/// `HFI_EXTRADATA_MB_QUANTIZATION`.
pub const MB_QUANTIZATION: u32 = 0x1;
/// `HFI_EXTRADATA_INTERLACE_VIDEO`.
pub const INTERLACE_VIDEO: u32 = 0x2;
/// `HFI_EXTRADATA_TIMESTAMP`.
pub const TIMESTAMP: u32 = 0x5;
/// `HFI_EXTRADATA_S3D_FRAME_PACKING`.
pub const S3D_FRAME_PACKING: u32 = 0x6;
/// `HFI_EXTRADATA_FRAME_RATE`.
pub const FRAME_RATE: u32 = 0x7;
/// `HFI_EXTRADATA_PANSCAN_WINDOW`.
pub const PANSCAN_WINDOW: u32 = 0x8;
/// `HFI_EXTRADATA_RECOVERY_POINT_SEI`.
pub const RECOVERY_POINT_SEI: u32 = 0x9;
/// `HFI_EXTRADATA_MPEG2_SEQDISP`.
pub const MPEG2_SEQDISP: u32 = 0xd;
/// `HFI_EXTRADATA_STREAM_USERDATA`.
pub const STREAM_USERDATA: u32 = 0xe;
/// `HFI_EXTRADATA_FRAME_QP`.
pub const FRAME_QP: u32 = 0xf;
/// `HFI_EXTRADATA_FRAME_BITS_INFO`.
pub const FRAME_BITS_INFO: u32 = 0x10;
/// `HFI_EXTRADATA_VPX_COLORSPACE`.
pub const VPX_COLORSPACE: u32 = 0x14;
/// `HFI_EXTRADATA_UBWC_CR_STAT_INFO`.
pub const UBWC_CR_STAT_INFO: u32 = 0x19;
/// `HFI_EXTRADATA_MULTISLICE_INFO`.
pub const MULTISLICE_INFO: u32 = 0x7f10_0000;
/// `HFI_EXTRADATA_NUM_CONCEALED_MB`.
pub const NUM_CONCEALED_MB: u32 = 0x7f10_0001;
/// `HFI_EXTRADATA_INDEX`.
pub const INDEX: u32 = 0x7f10_0002;
/// `HFI_EXTRADATA_METADATA_LTR`.
pub const METADATA_LTR: u32 = 0x7f10_0004;
/// `HFI_EXTRADATA_METADATA_FILLER`.
pub const METADATA_FILLER: u32 = 0x7fe0_0002;

/// Opaque record payload and its header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Record<'a> {
    /// Layout version.
    pub version: u32,
    /// Queue index.
    pub port: u32,
    /// Metadata type code. Zero terminates the list.
    pub kind: u32,
    /// Payload excluding padding.
    pub data: &'a [u8],
}

fn word(bytes: &[u8], i: usize) -> u32 {
    let j = i * 4;
    u32::from_le_bytes([bytes[j], bytes[j + 1], bytes[j + 2], bytes[j + 3]])
}
impl<'a> Record<'a> {
    /// Construct a terminator.
    pub const fn end() -> Self {
        Self {
            version: 0,
            port: 0,
            kind: NONE,
            data: &[],
        }
    }
    /// Read one record and return the remainder of the area.
    pub fn split(bytes: &'a [u8]) -> Result<(Self, &'a [u8])> {
        let header = bytes.get(..20).ok_or(Error::Length)?;
        let len = word(header, 0) as usize;
        let version = word(header, 1);
        let port = word(header, 2);
        let kind = word(header, 3);
        let size = word(header, 4) as usize;
        if len < 20 || len & 3 != 0 || size > len - 20 || kind == NONE && size != 0 {
            return Err(Error::Length);
        }
        let (record, remaining) = bytes.split_at_checked(len).ok_or(Error::Length)?;
        Ok((
            Self {
                version,
                port,
                kind,
                data: &record[20..20 + size],
            },
            remaining,
        ))
    }
    /// Write one dword-aligned record and clear padding.
    pub fn write(self, bytes: &mut [u8]) -> Result<usize> {
        emit(bytes, self.version, self.port, self.kind, &[], self.data)
    }
}

fn emit(
    bytes: &mut [u8],
    version: u32,
    port: u32,
    kind: u32,
    words: &[u32],
    body: &[u8],
) -> Result<usize> {
    let head = words.len().checked_mul(4).ok_or(Error::Length)?;
    let size = u32::try_from(head.checked_add(body.len()).ok_or(Error::Length)?)
        .map_err(|_| Error::Length)?;
    if kind == NONE && size != 0 {
        return Err(Error::Value);
    }
    let len = (size.checked_add(23).ok_or(Error::Length)? & !3).max(24);
    let dst = bytes.get_mut(..len as usize).ok_or(Error::Space)?;
    for (slot, value) in dst.as_chunks_mut::<4>().0.iter_mut().zip(
        [len, version, port, kind, size]
            .into_iter()
            .chain(words.iter().copied()),
    ) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
    let end = 20 + size as usize;
    dst[20 + head..end].copy_from_slice(body);
    dst[end..].fill(0);
    Ok(len as usize)
}

/// Iterate until the terminator, failing once on a malformed or
/// unterminated list. A buffer may have unused space after the terminator.
pub fn records(mut bytes: &[u8]) -> impl Iterator<Item = Result<Record<'_>>> {
    let mut done = false;
    core::iter::from_fn(move || {
        if done {
            return None;
        }
        match Record::split(bytes) {
            Ok((v, rest)) if v.kind != NONE => {
                bytes = rest;
                Some(Ok(v))
            }
            Ok(_) => {
                done = true;
                None
            }
            Err(e) => {
                done = true;
                Some(Err(e))
            }
        }
    })
}
