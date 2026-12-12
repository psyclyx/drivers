//! The video probe and commit controls (UVC 1.5 4.3.1.1, Linux `struct
//! uvc_streaming_control`): 26 bytes in UVC 1.0, 34 in 1.1, 48 in 1.5.
//!
//! [`StreamingControl::decode`] and [`StreamingControl::encode`] are
//! `uvc_get_video_ctrl`'s and `uvc_set_video_ctrl`'s byte layouts; the
//! fix-ups Linux applies after a GET are the negotiation's
//! ([`crate::negotiate::fixup_video_ctrl`]).

use hw::ByteSource;

/// `bmHint` bit 0: keep `dwFrameInterval` fixed.
pub const HINT_FRAME_INTERVAL: u16 = 1 << 0;

/// UVC 1.0 control size.
pub const SIZE_10: usize = 26;
/// UVC 1.1 control size.
pub const SIZE_11: usize = 34;
/// UVC 1.5 control size.
pub const SIZE_15: usize = 48;

/// `uvc_video_ctrl_size`: the probe/commit size for a function's `bcdUVC`.
#[must_use]
pub const fn ctrl_size(uvc_version: u16) -> usize {
    if uvc_version < 0x0110 {
        SIZE_10
    } else if uvc_version < 0x0150 {
        SIZE_11
    } else {
        SIZE_15
    }
}

/// The probe/commit control block.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct StreamingControl {
    /// `bmHint`.
    pub hint: u16,
    /// `bFormatIndex`.
    pub format_index: u8,
    /// `bFrameIndex`.
    pub frame_index: u8,
    /// `dwFrameInterval` (100 ns units).
    pub frame_interval: u32,
    /// `wKeyFrameRate`.
    pub key_frame_rate: u16,
    /// `wPFrameRate`.
    pub p_frame_rate: u16,
    /// `wCompQuality`.
    pub comp_quality: u16,
    /// `wCompWindowSize`.
    pub comp_window_size: u16,
    /// `wDelay` (ms).
    pub delay: u16,
    /// `dwMaxVideoFrameSize`.
    pub max_video_frame_size: u32,
    /// `dwMaxPayloadTransferSize`.
    pub max_payload_transfer_size: u32,
    /// `dwClockFrequency` (1.1+).
    pub clock_frequency: u32,
    /// `bmFramingInfo` (1.1+).
    pub framing_info: u8,
    /// `bPreferedVersion` (1.1+).
    pub preferred_version: u8,
    /// `bMinVersion` (1.1+).
    pub min_version: u8,
    /// `bMaxVersion` (1.1+).
    pub max_version: u8,
    /// `bUsage` (1.5).
    pub usage: u8,
    /// `bBitDepthLuma` (1.5).
    pub bit_depth_luma: u8,
    /// `bmSettings` (1.5).
    pub settings: u8,
    /// `bMaxNumberOfRefFramesPlus1` (1.5).
    pub max_ref_frames_plus1: u8,
    /// `bmRateControlModes` (1.5).
    pub rate_control_modes: u16,
    /// `bmLayoutPerStream` (1.5).
    pub layout_per_stream: u64,
}

impl StreamingControl {
    /// Decode a `size`-byte reply (26, 34 or 48). Below 34 bytes the 1.1
    /// fields are Linux's defaults: `dwClockFrequency` from the VC header
    /// (`clock_frequency`), the rest zero. Bytes past the source read zero.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B, size: usize, clock_frequency: u32) -> Self {
        let at8 = |o: usize| if o < b.len() { b.u8_at(o) } else { 0 };
        let at16 = |o: usize| u16::from_le_bytes([at8(o), at8(o + 1)]);
        let at32 = |o: usize| u32::from(at16(o)) | u32::from(at16(o + 2)) << 16;
        let mut c = Self {
            hint: at16(0),
            format_index: at8(2),
            frame_index: at8(3),
            frame_interval: at32(4),
            key_frame_rate: at16(8),
            p_frame_rate: at16(10),
            comp_quality: at16(12),
            comp_window_size: at16(14),
            delay: at16(16),
            max_video_frame_size: at32(18),
            max_payload_transfer_size: at32(22),
            clock_frequency,
            ..Self::default()
        };
        if size >= SIZE_11 {
            c.clock_frequency = at32(26);
            c.framing_info = at8(30);
            c.preferred_version = at8(31);
            c.min_version = at8(32);
            c.max_version = at8(33);
        }
        if size >= SIZE_15 {
            c.usage = at8(34);
            c.bit_depth_luma = at8(35);
            c.settings = at8(36);
            c.max_ref_frames_plus1 = at8(37);
            c.rate_control_modes = at16(38);
            c.layout_per_stream = u64::from(at32(40)) | u64::from(at32(44)) << 32;
        }
        c
    }

    /// Encode into the first `size` bytes of `out` (26, 34 or 48; the rest
    /// of `out` is zeroed). Returns the bytes written.
    pub fn encode(&self, size: usize, out: &mut [u8; SIZE_15]) -> usize {
        *out = [0; SIZE_15];
        out[0..2].copy_from_slice(&self.hint.to_le_bytes());
        out[2] = self.format_index;
        out[3] = self.frame_index;
        out[4..8].copy_from_slice(&self.frame_interval.to_le_bytes());
        out[8..10].copy_from_slice(&self.key_frame_rate.to_le_bytes());
        out[10..12].copy_from_slice(&self.p_frame_rate.to_le_bytes());
        out[12..14].copy_from_slice(&self.comp_quality.to_le_bytes());
        out[14..16].copy_from_slice(&self.comp_window_size.to_le_bytes());
        out[16..18].copy_from_slice(&self.delay.to_le_bytes());
        out[18..22].copy_from_slice(&self.max_video_frame_size.to_le_bytes());
        out[22..26].copy_from_slice(&self.max_payload_transfer_size.to_le_bytes());
        if size >= SIZE_11 {
            out[26..30].copy_from_slice(&self.clock_frequency.to_le_bytes());
            out[30] = self.framing_info;
            out[31] = self.preferred_version;
            out[32] = self.min_version;
            out[33] = self.max_version;
        }
        if size >= SIZE_15 {
            out[34] = self.usage;
            out[35] = self.bit_depth_luma;
            out[36] = self.settings;
            out[37] = self.max_ref_frames_plus1;
            out[38..40].copy_from_slice(&self.rate_control_modes.to_le_bytes());
            out[40..48].copy_from_slice(&self.layout_per_stream.to_le_bytes());
        }
        size.min(SIZE_15)
    }

    /// The same control without the UVC 1.5 fields: Linux's `struct
    /// uvc_streaming_control` has none, so `uvc_set_video_ctrl` always
    /// sends them as zeros.
    #[must_use]
    pub const fn without_v15(self) -> Self {
        Self {
            usage: 0,
            bit_depth_luma: 0,
            settings: 0,
            max_ref_frames_plus1: 0,
            rate_control_modes: 0,
            layout_per_stream: 0,
            ..self
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn arb() -> impl Strategy<Value = StreamingControl> {
        (
            any::<(u16, u8, u8, u32, u16, u16, u16, u16, u16, u32)>(),
            any::<(u32, u32, u8, u8, u8, u8)>(),
            any::<(u8, u8, u8, u8, u16, u64)>(),
        )
            .prop_map(|(a, b, c)| StreamingControl {
                hint: a.0,
                format_index: a.1,
                frame_index: a.2,
                frame_interval: a.3,
                key_frame_rate: a.4,
                p_frame_rate: a.5,
                comp_quality: a.6,
                comp_window_size: a.7,
                delay: a.8,
                max_video_frame_size: a.9,
                max_payload_transfer_size: b.0,
                clock_frequency: b.1,
                framing_info: b.2,
                preferred_version: b.3,
                min_version: b.4,
                max_version: b.5,
                usage: c.0,
                bit_depth_luma: c.1,
                settings: c.2,
                max_ref_frames_plus1: c.3,
                rate_control_modes: c.4,
                layout_per_stream: c.5,
            })
    }

    #[test]
    fn sizes() {
        assert_eq!(ctrl_size(0x0100), 26);
        assert_eq!(ctrl_size(0x010a), 26);
        assert_eq!(ctrl_size(0x0110), 34);
        assert_eq!(ctrl_size(0x0150), 48);
    }

    proptest! {
        /// Each size round-trips the fields it carries; the 1.0 form takes
        /// the clock frequency it is given and zeroes the rest.
        #[test]
        fn roundtrip(c in arb(), clk: u32) {
            let mut b = [0u8; SIZE_15];
            prop_assert_eq!(c.encode(SIZE_15, &mut b), 48);
            prop_assert_eq!(StreamingControl::decode(&b[..], SIZE_15, clk), c);
            c.encode(SIZE_11, &mut b);
            prop_assert_eq!(StreamingControl::decode(&b[..SIZE_11], SIZE_11, clk), c.without_v15());
            c.encode(SIZE_10, &mut b);
            let d = StreamingControl::decode(&b[..SIZE_10], SIZE_10, clk);
            prop_assert_eq!(d, StreamingControl {
                clock_frequency: clk, framing_info: 0, preferred_version: 0, min_version: 0, max_version: 0,
                ..c.without_v15()
            });
            prop_assert!(b[SIZE_10..].iter().all(|&x| x == 0));
        }
    }
}
