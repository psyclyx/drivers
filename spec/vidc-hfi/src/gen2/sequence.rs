use super::{Packet, Payload, id::property as p};
use crate::{Error, Result};

/// Rows and columns cut from each side of the coded picture.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Crop {
    /// Columns on the left.
    pub left: u16,
    /// Rows at the top.
    pub top: u16,
    /// Columns on the right.
    pub right: u16,
    /// Rows at the bottom.
    pub bottom: u16,
}

/// Stream properties a decoder reports before a settings change.
///
/// The host sends its own idea of the same values when it subscribes, and
/// the firmware reports a change against them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Sequence {
    /// Coded width in pixels.
    pub width: u16,
    /// Coded height in rows.
    pub height: u16,
    /// Displayed part.
    pub crop: Crop,
    /// Luma depth in bits.
    pub luma: u16,
    /// Chroma depth in bits.
    pub chroma: u16,
    /// Bit 0 is set for frame coded H.264.
    pub coded_frames: u32,
    /// Pictures the firmware needs to make progress.
    pub outputs: u32,
    /// H.264 picture order type.
    pub order: u32,
    /// Profile number of the codec.
    pub profile: u32,
    /// Level number of the codec.
    pub level: u32,
    /// HEVC or AV1 tier.
    pub tier: u32,
    /// Packed colour description.
    pub color: u32,
    /// Reordered pictures.
    pub reorder: u32,
    /// AV1 film grain, which separates output from reference.
    pub film_grain: u32,
    /// AV1 128x128 blocks.
    pub super_block: u32,
}
impl Sequence {
    /// Take one property. `false` means that this packet describes something
    /// other than the sequence.
    /// linux: `handle_session_property`.
    pub fn apply(&mut self, packet: &Packet<'_>) -> Result<bool> {
        match packet.code {
            p::BITSTREAM_RESOLUTION => {
                let v = packet.word()?;
                if v >> 16 == 0 || v as u16 == 0 {
                    return Err(Error::Value);
                }
                (self.width, self.height) = ((v >> 16) as u16, v as u16);
            }
            p::CROP_OFFSETS => {
                let [a, b] = packet.pair()?;
                self.crop = Crop {
                    left: (a >> 16) as u16,
                    top: a as u16,
                    right: (b >> 16) as u16,
                    bottom: b as u16,
                };
            }
            p::LUMA_CHROMA_BIT_DEPTH => {
                let v = packet.word()?;
                (self.luma, self.chroma) = ((v >> 16) as u16, v as u16);
            }
            p::CODED_FRAMES => self.coded_frames = packet.word()?,
            p::FW_MIN_OUTPUT_COUNT => self.outputs = packet.word()?,
            p::PIC_ORDER_CNT_TYPE => self.order = packet.word()?,
            p::PROFILE => self.profile = packet.word()?,
            p::LEVEL => self.level = packet.word()?,
            p::TIER => self.tier = packet.word()?,
            p::SIGNAL_COLOR_INFO => self.color = packet.word()?,
            p::MAX_NUM_REORDER_FRAMES => self.reorder = packet.word()?,
            p::AV1_FILM_GRAIN_PRESENT => self.film_grain = packet.word()?,
            p::AV1_SUPER_BLOCK_ENABLED => self.super_block = packet.word()?,
            _ => return Ok(false),
        }
        Ok(true)
    }
    /// Value of one property as the host sends it.
    /// linux: `msm_vdec_subscribe_output_port_settings_change`.
    pub const fn value(&self, code: u32) -> Option<Payload<'static>> {
        Some(Payload::Word(match code {
            p::CROP_OFFSETS => {
                return Some(Payload::Packed64([
                    pair(self.crop.left, self.crop.top),
                    pair(self.crop.right, self.crop.bottom),
                ]));
            }
            p::BITSTREAM_RESOLUTION => pair(self.width, self.height),
            p::LUMA_CHROMA_BIT_DEPTH => pair(self.luma, self.chroma),
            p::CODED_FRAMES => self.coded_frames,
            p::FW_MIN_OUTPUT_COUNT => self.outputs,
            p::PIC_ORDER_CNT_TYPE => self.order,
            p::PROFILE => self.profile,
            p::LEVEL => self.level,
            p::TIER => self.tier,
            p::SIGNAL_COLOR_INFO => self.color,
            p::MAX_NUM_REORDER_FRAMES => self.reorder,
            p::AV1_FILM_GRAIN_PRESENT => self.film_grain,
            p::AV1_SUPER_BLOCK_ENABLED => self.super_block,
            _ => return None,
        }))
    }
    /// The displayed part is not empty.
    pub const fn visible(&self) -> bool {
        (self.crop.left as u32 + self.crop.right as u32) < self.width as u32
            && (self.crop.top as u32 + self.crop.bottom as u32) < self.height as u32
    }
}
const fn pair(high: u16, low: u16) -> u32 {
    (high as u32) << 16 | low as u32
}
