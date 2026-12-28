//! Display Stream Compression 1.1/1.2 RGB picture parameter sets.
//!
//! Linux `drivers/gpu/drm/display/drm_dsc_helper.c` and
//! `include/drm/display/drm_dsc.h`. The source encoder, host controller
//! and panel must all agree on the geometry and rate-control profile.
//! This crate describes the stream. It does not compress pixels.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(kani)]
mod proofs;
/// Bytes in one picture parameter set.
pub const SIZE: usize = 128;
/// Invalid geometry or unsupported rate control.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Slices do not tile the image.
    Geometry,
    /// Rate-control parameters do not fit the chosen slices.
    Rate,
    /// Inconsistent, reserved or unsupported PPS fields.
    Payload,
}
/// A DSC calculation.
pub type Result<T> = core::result::Result<T, Error>;
/// DSC bitstream syntax version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Version {
    /// DSC 1.1.
    V1_1 = 0x11,
    /// DSC 1.2.
    V1_2 = 0x12,
}
/// Rate control range tables. Some 1.2 panels require the older table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Profile {
    /// 1.1 prior to the fractional bpp underflow correction.
    PreScr,
    /// 1.2 RGB 4:4:4.
    Rgb444,
    /// 1.2 RGB 4:4:4 at ten bits per component. The budget of the first line
    /// depends on the slice height, which the table for eight bits leaves out.
    /// linux: techpack/display sde_dsc_helper.c, DSC_V12_444_10BPC_8BPP.
    Deep,
}
/// One signed rate-control range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Range {
    /// Minimum quantizer index.
    pub min: u8,
    /// Maximum quantizer index.
    pub max: u8,
    /// Signed six-bit bits-per-group offset.
    pub offset: i8,
}
impl Range {
    /// Pack without truncation.
    pub const fn encode(self) -> Result<u16> {
        if self.min > self.max || self.max > 31 || self.offset < -32 || self.offset > 31 {
            return Err(Error::Rate);
        }
        Ok((self.min as u16) << 11
            | (self.max as u16) << 6
            | (self.offset.cast_unsigned() as u16 & 0x3f))
    }
    /// Unpack a host-order range word.
    pub const fn decode(word: u16) -> Self {
        Self {
            min: (word >> 11) as u8,
            max: ((word >> 6) & 31) as u8,
            offset: ((word as u8) << 2).cast_signed() >> 2,
        }
    }
}
impl Profile {
    /// Bits per component before compression.
    pub const fn depth(self) -> u8 {
        match self {
            Self::PreScr | Self::Rgb444 => 8,
            Self::Deep => 10,
        }
    }
    /// Additional bits per group in the first line of a slice.
    /// linux: _get_dsc_v1_2_bpg_offset.
    pub const fn first_line(self, slice_height: u16) -> u8 {
        match (self, slice_height) {
            (Self::PreScr | Self::Rgb444, _) | (_, 8..=19) => 12,
            (_, 0..=7) => 2 * (slice_height as u8).saturating_sub(1),
            (_, 20..=30) => 13,
            (_, 31..=41) => 14,
            (_, 42..) => 15,
        }
    }
    /// Fifteen RGB quantization ranges at 8 bits/pixel.
    /// linux: rc_parameters_pre_scr, rc_parameters_1_2_444.
    pub fn ranges(self) -> [Range; 15] {
        let mut ranges = [
            (0, 4, 2),
            (0, 4, 0),
            (1, 5, 0),
            (1, 6, -2),
            (3, 7, -4),
            (3, 7, -6),
            (3, 7, -8),
            (3, 8, -8),
            (3, 9, -8),
            (3, 10, -10),
            (5, 10, -10),
            (5, 11, -12),
            (5, 11, -12),
            (9, 12, -12),
            (12, 13, -12),
        ];
        if self == Self::PreScr {
            ranges[10..].copy_from_slice(&[
                (5, 11, -10),
                (5, 12, -12),
                (5, 13, -12),
                (7, 13, -12),
                (13, 15, -12),
            ]);
        }
        if self == Self::Deep {
            for (range, (min, max)) in ranges.iter_mut().zip([
                (0, 8),
                (4, 8),
                (5, 9),
                (5, 10),
                (7, 11),
                (7, 11),
                (7, 11),
                (7, 12),
                (7, 13),
                (7, 14),
                (9, 14),
                (9, 15),
                (9, 15),
                (13, 16),
                (16, 17),
            ]) {
                (range.0, range.1) = (min, max);
            }
        }
        ranges.map(|(min, max, offset)| Range { min, max, offset })
    }
}
/// DSC image and slice dimensions, in pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Geometry {
    /// Image width.
    pub width: u16,
    /// Image height.
    pub height: u16,
    /// Slice width.
    pub slice_width: u16,
    /// Slice height.
    pub slice_height: u16,
}

impl Geometry {
    /// Number of slices per line for a fully tiled image.
    pub const fn slices(self) -> Result<u16> {
        if self.height == 0
            || self.slice_width == 0
            || self.slice_height < 2
            || !self.height.is_multiple_of(self.slice_height)
        {
            return Err(Error::Geometry);
        }
        let columns = self.width / self.slice_width;
        if columns == 0 || columns as u32 * self.slice_width as u32 != self.width as u32 {
            return Err(Error::Geometry);
        }
        Ok(columns)
    }
    /// Byte length of a chunk at a given rate in sixteenths of a bit
    /// per pixel. Uses the full RGB slice width.
    pub fn chunk(self, bpp_x16: u16) -> Result<u16> {
        self.slices()?;
        if bpp_x16 == 0 || bpp_x16 > 1023 {
            return Err(Error::Rate);
        }
        u16::try_from((u32::from(self.slice_width) * u32::from(bpp_x16)).div_ceil(128))
            .map_err(|_| Error::Rate)
    }
}
/// RGB at eight compressed bits per pixel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rate {
    /// Initial decoder delay.
    pub decoder_delay: u16,
    /// Initial scale factor.
    pub initial_scale: u8,
    /// Scale increment interval.
    pub increment: u16,
    /// Scale decrement interval.
    pub decrement: u16,
    /// Non-first-line bits per group.
    pub non_first: u16,
    /// Additional slice bits per group.
    pub slice_bpg: u16,
    /// Final rate buffer offset.
    pub final_offset: u16,
}

impl Rate {
    /// linux: drm_dsc_compute_rc_parameters, for a 48-bit multiplexer,
    /// 8192-bit buffer, initial offset 6144 and transmit delay 512.
    pub fn compute(geometry: Geometry) -> Result<Self> {
        Self::with_profile(geometry, Profile::Rgb444)
    }
    /// The same for the depth and first line of a profile.
    pub fn with_profile(geometry: Geometry, profile: Profile) -> Result<Self> {
        geometry.slices()?;
        let width = u64::from(geometry.slice_width);
        let height = u64::from(geometry.slice_height);
        let groups = width.div_ceil(3);
        let bits = 8 * width * height;
        // Three substreams, each with 48 + 4 * depth + 4 - 2 bits.
        let most = 3 * (50 + 4 * u64::from(profile.depth()));
        if bits < most {
            return Err(Error::Rate);
        }
        // Largest mux overhead leaving a whole word.
        let extra = most - (most + 48 - bits % 48) % 48;
        let first = u64::from(profile.first_line(geometry.slice_height));
        let final_offset = 4096 + extra;
        let final_scale = 65536 / (8192 - final_offset);
        let non_first = (first << 11).div_ceil(height - 1);
        let slice_bpg = ((2048 + extra) << 11).div_ceil(groups * height);
        let increment = (final_offset << 11) / ((non_first + slice_bpg) * (final_scale - 9));
        let initial_scale = 32_u64.min(groups + 8);
        let decrement = groups / (initial_scale - 8);
        let delay = (2048 + 4096 + groups * first).div_ceil(8) - 512;
        let checked = |value| u16::try_from(value).map_err(|_| Error::Rate);
        if decrement > 0xfff {
            return Err(Error::Rate);
        }
        Ok(Self {
            decoder_delay: checked(delay)?,
            initial_scale: initial_scale as u8,
            increment: checked(increment)?,
            decrement: checked(decrement)?,
            non_first: checked(non_first)?,
            slice_bpg: checked(slice_bpg)?,
            final_offset: checked(final_offset)?,
        })
    }
}
/// RGB display stream with 8 compressed bits per pixel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Picture and slice dimensions.
    pub geometry: Geometry,
    /// PPS version.
    pub version: Version,
    /// Receiver rate-control profile.
    pub profile: Profile,
    /// PPS identifier.
    pub id: u8,
}

impl Config {
    /// Build the 128-byte, big-endian VESA PPS payload.
    /// linux: drm_dsc_pps_payload_pack.
    pub fn pack(self) -> Result<[u8; SIZE]> {
        let g = self.geometry;
        let rc = Rate::with_profile(g, self.profile)?;
        let deep = self.profile.depth() == 10;
        let bits = if deep { 0xab } else { 0x89 };
        let mut out = [0; SIZE];
        out[..6].copy_from_slice(&[self.version as u8, self.id, 0, bits, 0x30, 0x80]);
        for (i, value) in [
            (6, g.height),
            (8, g.width),
            (10, g.slice_height),
            (12, g.slice_width),
            (14, g.chunk(128)?),
            (16, 512),
            (18, rc.decoder_delay),
            (22, rc.increment),
            (24, rc.decrement),
            (28, rc.non_first),
            (30, rc.slice_bpg),
            (32, 6144),
            (34, rc.final_offset),
            (38, 8192),
        ] {
            out[i..i + 2].copy_from_slice(&value.to_be_bytes());
        }
        out[21] = rc.initial_scale;
        out[27] = self.profile.first_line(g.slice_height);
        let [flat, limit] = if deep { [7, 15] } else { [3, 11] };
        out[36] = flat;
        out[37] = flat + 9;
        out[40..44].copy_from_slice(&[6, limit, limit, 0x33]);
        out[44..58].copy_from_slice(&[
            14, 28, 42, 56, 70, 84, 98, 105, 112, 119, 121, 123, 125, 126,
        ]);
        for (dst, range) in out[58..88]
            .as_chunks_mut::<2>()
            .0
            .iter_mut()
            .zip(self.profile.ranges())
        {
            *dst = range.encode()?.to_be_bytes();
        }
        Ok(out)
    }
    /// Recognize a supported exact parameter set, including rate fields
    /// and zero reserved bits. Other receiver-specific tables are rejected.
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() != SIZE {
            return Err(Error::Payload);
        }
        let read = |i: usize| u16::from_be_bytes([data[i], data[i + 1]]);
        let geometry = Geometry {
            width: read(8),
            height: read(6),
            slice_width: read(12),
            slice_height: read(10),
        };
        let version = match data[0] {
            0x11 => Version::V1_1,
            0x12 => Version::V1_2,
            _ => return Err(Error::Payload),
        };
        for profile in [Profile::PreScr, Profile::Rgb444, Profile::Deep] {
            let cfg = Self {
                geometry,
                version,
                profile,
                id: data[1],
            };
            if cfg.pack()? == data {
                return Ok(cfg);
            }
        }
        Err(Error::Payload)
    }
}
