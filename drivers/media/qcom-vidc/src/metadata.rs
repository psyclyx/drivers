//! Extra video planes. Linux uses the corresponding calculations in
//! `msm_vidc_buffer_calculations.c` and `VENUS_EXTRADATA_SIZE`.
use crate::{Invalid, Metadata, Result, Setup};
use vidc_hfi::extra::{self, Content, RoiHeader};
use video::{Codec, Port, Size};

const HDR_LIMIT: u32 = 1024;
const CVP_BYTES: u32 = 1024;
const HEADER: u32 = 24;

/// One 16-bit entry per coding unit. Pad rows to eight entries and
/// include partial right and bottom blocks in the reservation.
pub(crate) const fn map_bytes(size: Size, codec: Codec) -> u32 {
    let (columns, rows) = map_layout(size, codec);
    columns * rows * 2
}
pub(crate) const fn map_layout(size: Size, codec: Codec) -> (u32, u32) {
    let edge = if matches!(codec, Codec::Hevc) { 32 } else { 16 };
    let columns = (size.width.div_ceil(edge) as u32).next_multiple_of(8);
    (columns, size.height.div_ceil(edge) as u32)
}
impl Setup {
    /// Exact byte count for a full encoder delta-QP map.
    pub fn roi_bytes(self) -> Result<u32> {
        self.check()?;
        if self.mode().decoding() {
            return Err(Invalid::Metadata.into());
        }
        Ok(map_bytes(self.size, self.codec))
    }
    /// Space per input and output slot for the selected metadata.
    /// The planner also honors larger firmware-provided requirements.
    pub fn metadata_capacities(self) -> Result<[u32; 2]> {
        self.check()?;
        Ok([
            self.extra_size(Port::Input, 0),
            self.extra_size(Port::Output, 0),
        ])
    }
    pub(crate) fn extra_size(self, port: Port, firmware: u32) -> u32 {
        let m = self.metadata;
        if port == Port::Output {
            let n = firmware.max(self.extra_bytes[1]);
            return if m.output() || n != 0 {
                n.max(if self.mode().decoding() {
                    16 * 1024
                } else {
                    4096
                })
            } else {
                0
            };
        }
        let mut input = firmware.max(self.extra_bytes[0]);
        if m.input() || input != 0 {
            // Reserve CVP and terminator as in the Linux estimator. Include
            // the full longer ROI header and the optional crop union.
            let mut bytes = CVP_BYTES + 2 * HEADER;
            if m.contains(Metadata::ROI) {
                bytes += map_bytes(self.size, self.codec) + HEADER + 16;
            }
            if m.contains(Metadata::HDR10_PLUS) {
                bytes += HDR_LIMIT + HEADER;
            }
            if m.contains(Metadata::CROP) {
                bytes += 32 + HEADER;
            }
            input = input.max(bytes.next_multiple_of(4096));
        }
        input
    }
    pub(crate) fn validate_extra(self, bytes: &[u8], mode: RoiHeader) -> Result<()> {
        let mut seen = Metadata::NONE;
        for item in extra::records(bytes) {
            let record = item
                .and_then(|r| r.content_with_roi(mode))
                .map_err(|_| Invalid::Metadata)?;
            let flag = match record {
                Content::InputCrop([x, y, w, h]) => {
                    if w == 0
                        || h == 0
                        || u64::from(x) + u64::from(w) > u64::from(self.size.width)
                        || u64::from(y) + u64::from(h) > u64::from(self.size.height)
                    {
                        return Err(Invalid::Metadata.into());
                    }
                    Metadata::CROP
                }
                Content::Roi { enabled, map, .. } => {
                    if (enabled || !map.is_empty())
                        && map.len() != map_bytes(self.size, self.codec) as usize
                    {
                        return Err(Invalid::Metadata.into());
                    }
                    Metadata::ROI
                }
                Content::Hdr10Plus(body) if body.len() <= HDR_LIMIT as usize => {
                    Metadata::HDR10_PLUS
                }
                Content::Cvp(_) => Metadata::CVP,
                Content::Raw(extra::METADATA_FILLER, _) => continue,
                _ => return Err(Invalid::Metadata.into()),
            };
            if !self.metadata.contains(flag) || seen.contains(flag) {
                return Err(Invalid::Metadata.into());
            }
            seen |= flag;
        }
        Ok(())
    }
}
