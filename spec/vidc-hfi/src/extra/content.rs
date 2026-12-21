//! Payload layouts from `msm_vidc_utils.h`. External pointers never
//! appear in a record. Variable data stays borrowed from the byte stream.
use super::{Record, emit, word};
use crate::{Error, Result};

/// Two Linux encoder ROI layouts share one metadata type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoiHeader {
    /// Enable and byte count.
    Delta,
    /// Signed upper and lower offsets precede the enable and byte count.
    Offsets,
}
/// Structured per-frame payloads. Arrays follow wire field order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Content<'a> {
    /// End of the metadata list.
    End,
    /// Microseconds.
    Timestamp(u64),
    /// Frame rate in Q16.
    FrameRate(u32),
    /// One quantizer byte per macroblock.
    MacroblockQp(&'a [u8]),
    /// Interlace format in the earlier HFI layout.
    InterlaceFormat(u32),
    /// Interlace and color format.
    Interlace([u32; 2]),
    /// Concealed macroblocks.
    Concealed(u32),
    /// Recovery status.
    Recovery(u32),
    /// Stereoscopic frame-packing arrangement.
    Stereo([u32; 18]),
    /// Pan-scan windows in little-endian wire order. Each contains Y offset,
    /// X offset, width and height.
    PanScan(&'a [[u8; 16]]),
    /// Slice offsets and lengths, each a pair of little-endian dwords.
    Slices(&'a [[u8; 8]]),
    /// MPEG-2 sequence display extension.
    SequenceDisplay([u32; 7]),
    /// VPx color space, nominal range and chroma subsampling.
    VpxColor([u32; 4]),
    /// Computer vision metadata.
    Cvp(&'a [u8; 1024]),
    /// HDR histogram of 1024 little-endian dwords.
    Histogram(&'a [u8; 4096]),
    /// Sample aspect ratio.
    Aspect([u32; 2]),
    /// Left, top, width and height.
    InputCrop([u32; 4]),
    /// Display and coded geometry in the earlier indexed layout.
    LegacyOutputCrop([u32; 6]),
    /// Display and coded geometry, frame number and depth, followed by two MISR records.
    OutputCrop([u32; 9], &'a [u8]),
    /// User data type and payload.
    User(u32, &'a [u8]),
    /// Per-picture QP, summed QP, skipped QP, skipped blocks and total blocks.
    FrameQp([u32; 5]),
    /// Frame bits and header bits.
    FrameBits([u32; 2]),
    /// Long-term reference use and mark bits.
    LongTerm(u32),
    /// Mastering display primaries, white point and luminance.
    Mastering([u32; 10]),
    /// Maximum content and frame-average light levels.
    Light([u32; 2]),
    /// Video signal, sample depths, color and chroma placement.
    Display([u32; 14]),
    /// Dynamic HDR10+ bytes.
    Hdr10Plus(&'a [u8]),
    /// Region-of-interest map. The offset form carries upper then lower QP.
    Roi {
        /// Optional signed bounds.
        offsets: Option<[i32; 2]>,
        /// Apply the map.
        enabled: bool,
        /// Serialized map bytes.
        map: &'a [u8],
    },
    /// Uninterpreted extensions retain the type code.
    Raw(u32, &'a [u8]),
}
fn fixed<const N: usize>(data: &[u8]) -> Result<[u32; N]> {
    if data.len() != 4 * N {
        return Err(Error::Length);
    }
    Ok(core::array::from_fn(|i| word(data, i)))
}
fn parts<const N: usize>(data: &[u8]) -> Result<([u32; N], &[u8])> {
    let (header, rest) = data.split_at_checked(4 * N).ok_or(Error::Length)?;
    Ok((fixed(header)?, rest))
}
fn counted(bytes: &[u8], size: u32) -> Result<&[u8]> {
    let (data, pad) = bytes.split_at_checked(size as usize).ok_or(Error::Length)?;
    if pad.len() > 3 {
        return Err(Error::Length);
    }
    Ok(data)
}
fn list<const N: usize>(data: &[u8]) -> Result<&[[u8; N]]> {
    let ([count], bytes) = parts(data)?;
    let (entries, pad) = bytes.as_chunks::<N>();
    if !pad.is_empty() || entries.len() != count as usize {
        return Err(Error::Length);
    }
    Ok(entries)
}
fn roi(on: u32, size: u32, data: &[u8], offsets: Option<[i32; 2]>) -> Result<Content<'_>> {
    if on > 1 {
        return Err(Error::Value);
    }
    Ok(Content::Roi {
        offsets,
        enabled: on != 0,
        map: counted(data, size)?,
    })
}
impl<'a> Record<'a> {
    /// Interpret recognized metadata. Uses the compact delta-QP layout.
    pub fn content(self) -> Result<Content<'a>> {
        self.content_with_roi(RoiHeader::Delta)
    }
    /// Select the ROI layout negotiated with the encoder.
    pub fn content_with_roi(self, mode: RoiHeader) -> Result<Content<'a>> {
        use Content as C;
        let (kind, data) = if self.kind == super::INDEX {
            let ([kind], data) = parts(self.data)?;
            if !matches!(
                kind,
                super::INPUT_CROP | super::OUTPUT_CROP | super::ASPECT_RATIO
            ) {
                return Ok(C::Raw(self.kind, self.data));
            }
            (kind, data)
        } else {
            (self.kind, self.data)
        };
        Ok(match kind {
            super::NONE if data.is_empty() => C::End,
            super::NONE => return Err(Error::Length),
            super::TIMESTAMP => {
                let [lo, hi] = fixed(data)?;
                C::Timestamp(u64::from(lo) | u64::from(hi) << 32)
            }
            super::FRAME_RATE => C::FrameRate(fixed::<1>(data)?[0]),
            super::MB_QUANTIZATION => C::MacroblockQp(data),
            super::INTERLACE_VIDEO if data.len() == 4 => C::InterlaceFormat(fixed::<1>(data)?[0]),
            super::S3D_FRAME_PACKING => C::Stereo(fixed(data)?),
            super::PANSCAN_WINDOW => C::PanScan(list(data)?),
            super::MULTISLICE_INFO => C::Slices(list(data)?),
            super::MPEG2_SEQDISP => C::SequenceDisplay(fixed(data)?),
            super::VPX_COLORSPACE => C::VpxColor(fixed(data)?),
            super::CVP => C::Cvp(data.try_into().map_err(|_| Error::Length)?),
            super::HDR_HISTOGRAM => C::Histogram(data.try_into().map_err(|_| Error::Length)?),
            super::INTERLACE_VIDEO => C::Interlace(fixed(data)?),
            super::NUM_CONCEALED_MB => C::Concealed(fixed::<1>(data)?[0]),
            super::RECOVERY_POINT_SEI => C::Recovery(fixed::<1>(data)?[0]),
            super::INPUT_CROP => {
                let ([size, _, _], rect) = parts(data)?;
                if size != 28 {
                    return Err(Error::Length);
                }
                C::InputCrop(fixed(rect)?)
            }
            super::ASPECT_RATIO => {
                let ([size, _, _], rest) = parts(data)?;
                if size != 20 || !matches!(rest.len(), 8 | 16) {
                    return Err(Error::Length);
                }
                C::Aspect(fixed(rest.get(..8).ok_or(Error::Length)?)?)
            }
            super::OUTPUT_CROP => {
                let ([size, _, _], rest) = parts(data)?;
                if size == 36 {
                    return Ok(C::LegacyOutputCrop(fixed(rest)?));
                }
                let (fields, signatures) = parts(rest)?;
                if size != 312 || signatures.len() != 264 {
                    return Err(Error::Length);
                }
                C::OutputCrop(fields, signatures)
            }
            super::STREAM_USERDATA => {
                let ([kind], payload) = parts(data)?;
                C::User(kind, payload)
            }
            super::FRAME_QP => C::FrameQp(fixed(data)?),
            super::FRAME_BITS_INFO => C::FrameBits(fixed(data)?),
            super::METADATA_LTR => C::LongTerm(fixed::<1>(data)?[0]),
            super::MASTERING_DISPLAY => C::Mastering(fixed(data)?),
            super::CONTENT_LIGHT => C::Light(fixed(data)?),
            super::VUI_DISPLAY => C::Display(fixed(data)?),
            super::HDR10_PLUS => {
                let ([size], payload) = parts(data)?;
                C::Hdr10Plus(counted(payload, size)?)
            }
            super::ROI_QP => match mode {
                RoiHeader::Delta => {
                    let ([on, n], map) = parts(data)?;
                    roi(on, n, map, None)?
                }
                RoiHeader::Offsets => {
                    let ([upper, lower, on, n], map) = parts(data)?;
                    roi(on, n, map, Some([upper.cast_signed(), lower.cast_signed()]))?
                }
            },
            _ => C::Raw(self.kind, self.data),
        })
    }
}
impl Content<'_> {
    /// Emit one complete record including the outer header, declared size
    /// and zero padding. Indexed crop and aspect records include nested
    /// headers with the same version and port.
    pub fn write(self, bytes: &mut [u8], version: u32, port: u32) -> Result<usize> {
        let mut put =
            |kind, words: &[u32], data: &[u8]| emit(bytes, version, port, kind, words, data);
        match self {
            Self::End => put(super::NONE, &[], &[]),
            Self::Timestamp(time) => {
                put(super::TIMESTAMP, &[time as u32, (time >> 32) as u32], &[])
            }
            Self::FrameRate(v) => put(super::FRAME_RATE, &[v], &[]),
            Self::MacroblockQp(v) => put(super::MB_QUANTIZATION, &[], v),
            Self::InterlaceFormat(v) => put(super::INTERLACE_VIDEO, &[v], &[]),
            Self::Stereo(v) => put(super::S3D_FRAME_PACKING, &v, &[]),
            Self::PanScan(v) => put(
                super::PANSCAN_WINDOW,
                &[u32::try_from(v.len()).map_err(|_| Error::Length)?],
                v.as_flattened(),
            ),
            Self::Slices(v) => put(
                super::MULTISLICE_INFO,
                &[u32::try_from(v.len()).map_err(|_| Error::Length)?],
                v.as_flattened(),
            ),
            Self::SequenceDisplay(v) => put(super::MPEG2_SEQDISP, &v, &[]),
            Self::VpxColor(v) => put(super::VPX_COLORSPACE, &v, &[]),
            Self::Cvp(v) => put(super::CVP, &[], v),
            Self::Histogram(v) => put(super::HDR_HISTOGRAM, &[], v),
            Self::LegacyOutputCrop([x, y, w, h, cw, ch]) => put(
                super::INDEX,
                &[super::OUTPUT_CROP, 36, version, port, x, y, w, h, cw, ch],
                &[],
            ),
            Self::Interlace(v) => put(super::INTERLACE_VIDEO, &v, &[]),
            Self::Concealed(v) => put(super::NUM_CONCEALED_MB, &[v], &[]),
            Self::Recovery(v) => put(super::RECOVERY_POINT_SEI, &[v], &[]),
            Self::InputCrop([x, y, w, h]) => put(
                super::INDEX,
                &[super::INPUT_CROP, 28, version, port, x, y, w, h],
                &[],
            ),
            Self::Aspect([w, h]) => put(
                super::INDEX,
                &[super::ASPECT_RATIO, 20, version, port, w, h],
                &[],
            ),
            Self::OutputCrop(fields, sigs) => {
                if sigs.len() != 264 {
                    return Err(Error::Length);
                }
                let mut header = [0; 12];
                header[..3].copy_from_slice(&[312, version, port]);
                header[3..].copy_from_slice(&fields);
                put(super::OUTPUT_CROP, &header, sigs)
            }
            Self::User(kind, data) => put(super::STREAM_USERDATA, &[kind], data),
            Self::FrameQp(v) => put(super::FRAME_QP, &v, &[]),
            Self::FrameBits(v) => put(super::FRAME_BITS_INFO, &v, &[]),
            Self::LongTerm(v) => put(super::METADATA_LTR, &[v], &[]),
            Self::Mastering(v) => put(super::MASTERING_DISPLAY, &v, &[]),
            Self::Light(v) => put(super::CONTENT_LIGHT, &v, &[]),
            Self::Display(v) => put(super::VUI_DISPLAY, &v, &[]),
            Self::Hdr10Plus(data) => put(
                super::HDR10_PLUS,
                &[u32::try_from(data.len()).map_err(|_| Error::Length)?],
                data,
            ),
            Self::Roi {
                offsets,
                enabled,
                map,
            } => {
                let n = u32::try_from(map.len()).map_err(|_| Error::Length)?;
                if let Some([upper, lower]) = offsets {
                    put(
                        super::ROI_QP,
                        &[
                            upper.cast_unsigned(),
                            lower.cast_unsigned(),
                            enabled.into(),
                            n,
                        ],
                        map,
                    )
                } else {
                    put(super::ROI_QP, &[enabled.into(), n], map)
                }
            }
            Self::Raw(kind, data) => put(kind, &[], data),
        }
    }
}
