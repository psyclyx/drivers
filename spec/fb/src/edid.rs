//! The EDID base block (VESA E-EDID 1.3/1.4), decoded the way
//! `drivers/gpu/drm/drm_edid.c` reads it: the header score
//! (`drm_edid_header_is_valid`), the block checksum
//! (`drm_edid_block_checksum`), the vendor/product fields, the four
//! 18-byte descriptors with the detailed timing turned into a display mode
//! (`drm_mode_detailed`), the monitor name (`drm_edid_get_monitor_name`)
//! and the standard timings (`drm_mode_std`).
//!
//! Fields are read through [`ByteSource`], so the same decoder runs over
//! a `&[u8]` the caller copied out of a BAR (bochs), a `DmaBuffer` the
//! device wrote (virtio-gpu `GET_EDID`) or a firmware table.

use hw::ByteSource;

/// `EDID_LENGTH`: one block.
pub const EDID_LENGTH: usize = 128;

/// The fixed 8-byte header (`edid_header[]`).
pub const HEADER: [u8; 8] = [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00];

/// `drm_edid_header_is_valid()`: how many of the 8 header bytes match.
/// Linux requires 8 to trust a block it has not repaired (and `bochs`
/// requires 8 to believe EDID is present at all).
#[must_use]
pub fn header_score(src: &(impl ByteSource + ?Sized)) -> u32 {
    let mut h = [0u8; 8];
    if src.len() < 8 {
        return 0;
    }
    src.read_into(0, &mut h);
    h.iter().zip(HEADER).filter(|(a, b)| **a == *b).count() as u32
}

/// `drm_edid_block_checksum()` of block `n`: the byte sum, which is 0 for
/// a valid block.
#[must_use]
pub fn block_sum(src: &(impl ByteSource + ?Sized), n: usize) -> u8 {
    let mut b = [0u8; EDID_LENGTH];
    src.read_into(n * EDID_LENGTH, &mut b);
    b.iter().fold(0u8, |a, &x| a.wrapping_add(x))
}

/// Why a buffer is not a usable EDID base block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdidError {
    /// Shorter than 128 bytes.
    Short,
    /// The header did not match (the score).
    Header(u32),
    /// The block's bytes do not sum to zero.
    Checksum(u8),
}

impl core::fmt::Display for EdidError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            EdidError::Short => f.write_str("EDID shorter than one block"),
            EdidError::Header(s) => write!(f, "EDID header matches {s}/8 bytes"),
            EdidError::Checksum(s) => write!(f, "EDID checksum off by {s:#04x}"),
        }
    }
}

/// A display mode: `struct drm_display_mode`'s timing fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Mode {
    /// Pixel clock in kHz.
    pub clock_khz: u32,
    /// Active pixels per line.
    pub hdisplay: u16,
    /// Start of horizontal sync.
    pub hsync_start: u16,
    /// End of horizontal sync.
    pub hsync_end: u16,
    /// Total pixels per line.
    pub htotal: u16,
    /// Active lines.
    pub vdisplay: u16,
    /// Start of vertical sync.
    pub vsync_start: u16,
    /// End of vertical sync.
    pub vsync_end: u16,
    /// Total lines.
    pub vtotal: u16,
    /// Interlaced.
    pub interlace: bool,
    /// Positive horizontal sync (`DRM_MODE_FLAG_PHSYNC`).
    pub phsync: bool,
    /// Positive vertical sync (`DRM_MODE_FLAG_PVSYNC`).
    pub pvsync: bool,
    /// Physical width of the image in mm (0 if unknown).
    pub width_mm: u16,
    /// Physical height in mm.
    pub height_mm: u16,
}

impl Mode {
    /// Both axes have a visible area and a nonempty sync pulse inside
    /// the blanking interval. Either porch may be zero. Clock and
    /// interlace restrictions depend on the destination interface.
    #[must_use]
    pub const fn valid_raster(&self) -> bool {
        const fn ordered(active: u16, start: u16, end: u16, total: u16) -> bool {
            active > 0 && active <= start && start < end && end <= total
        }
        ordered(self.hdisplay, self.hsync_start, self.hsync_end, self.htotal)
            && ordered(self.vdisplay, self.vsync_start, self.vsync_end, self.vtotal)
    }

    /// `drm_mode_vrefresh()`: refresh in Hz, rounded to nearest; 0 when the
    /// totals are zero.
    #[must_use]
    pub const fn vrefresh(&self) -> u32 {
        let total = self.htotal as u64 * self.vtotal as u64;
        if total == 0 {
            return 0;
        }
        let num = self.clock_khz as u64 * 1000 * if self.interlace { 2 } else { 1 };
        ((num + total / 2) / total) as u32
    }
}

/// One 18-byte descriptor of the base block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Descriptor {
    /// A detailed timing (`pixel_clock != 0`), as the mode
    /// `drm_mode_detailed()` builds; `None` where Linux ignores it (tiny,
    /// stereo, zero sync widths).
    Timing(Option<Mode>),
    /// `EDID_DETAIL_MONITOR_NAME` (`0xfc`): up to 13 characters.
    Name(Text),
    /// `EDID_DETAIL_MONITOR_SERIAL` (`0xff`).
    Serial(Text),
    /// `EDID_DETAIL_MONITOR_STRING` (`0xfe`).
    String(Text),
    /// `EDID_DETAIL_MONITOR_RANGE` (`0xfd`): vertical and horizontal rate
    /// limits (Hz, kHz) and the maximum pixel clock (MHz).
    Range {
        /// Minimum vertical rate.
        min_vfreq: u8,
        /// Maximum vertical rate.
        max_vfreq: u8,
        /// Minimum horizontal rate.
        min_hfreq_khz: u8,
        /// Maximum horizontal rate.
        max_hfreq_khz: u8,
        /// Maximum pixel clock.
        max_clock_mhz: u16,
    },
    /// Any other display descriptor (its tag).
    Other(u8),
}

/// A descriptor's text: 13 bytes, cut at the first `\n` and with trailing
/// spaces dropped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Text {
    bytes: [u8; 13],
    len: u8,
}

impl Text {
    fn new(raw: &[u8]) -> Self {
        let mut bytes = [0u8; 13];
        bytes.copy_from_slice(&raw[..13]);
        let mut len = bytes.iter().position(|&b| b == b'\n').unwrap_or(13);
        while len > 0 && bytes[len - 1] == b' ' {
            len -= 1;
        }
        Self {
            bytes,
            len: len as u8,
        }
    }
    /// The bytes.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
    /// The text, if it is UTF-8 (EDID says ASCII).
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        core::str::from_utf8(self.as_bytes()).ok()
    }
}

/// A standard timing (`struct std_timing`), decoded by `drm_mode_std()`'s
/// size rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StandardTiming {
    /// Horizontal pixels.
    pub hsize: u16,
    /// Vertical lines.
    pub vsize: u16,
    /// Refresh in Hz.
    pub refresh: u8,
}

/// The offsets of the four descriptors.
const DESCRIPTORS: [usize; 4] = [0x36, 0x48, 0x5a, 0x6c];

/// A validated EDID base block over any byte container.
#[derive(Debug, Clone, Copy)]
pub struct Edid<S> {
    src: S,
}

impl<S: ByteSource> Edid<S> {
    /// Accept `src` if its first block has the full header and a zero
    /// checksum (`drm_edid_block_valid()` without the repair).
    pub fn new(src: S) -> Result<Self, EdidError> {
        let e = Self::new_unchecked(src)?;
        let sum = block_sum(&e.src, 0);
        if sum != 0 {
            return Err(EdidError::Checksum(sum));
        }
        Ok(e)
    }

    /// Accept `src` on the header alone (Linux tolerates a bad checksum on
    /// some monitors after logging it).
    pub fn new_unchecked(src: S) -> Result<Self, EdidError> {
        if src.len() < EDID_LENGTH {
            return Err(EdidError::Short);
        }
        let score = header_score(&src);
        if score != 8 {
            return Err(EdidError::Header(score));
        }
        Ok(Self { src })
    }

    /// The underlying bytes.
    pub fn source(&self) -> &S {
        &self.src
    }
    /// `(version, revision)`: `(1, 3)` or `(1, 4)`.
    pub fn version(&self) -> (u8, u8) {
        (self.src.u8_at(0x12), self.src.u8_at(0x13))
    }
    /// The three-letter PNP manufacturer id (`mfg_id`, big-endian 5-bit
    /// letters).
    pub fn manufacturer(&self) -> [u8; 3] {
        let v = u16::from_be_bytes([self.src.u8_at(0x08), self.src.u8_at(0x09)]);
        [
            b'@' + ((v >> 10) & 0x1f) as u8,
            b'@' + ((v >> 5) & 0x1f) as u8,
            b'@' + (v & 0x1f) as u8,
        ]
    }
    /// `prod_code`.
    pub fn product(&self) -> u16 {
        self.src.u16_at(0x0a)
    }
    /// `serial`.
    pub fn serial(&self) -> u32 {
        self.src.u32_at(0x0c)
    }
    /// `(week, year)` of manufacture.
    pub fn manufactured(&self) -> (u8, u16) {
        (self.src.u8_at(0x10), 1990 + u16::from(self.src.u8_at(0x11)))
    }
    /// `(width_cm, height_cm)`: the maximum image size (0 if unknown).
    pub fn size_cm(&self) -> (u8, u8) {
        (self.src.u8_at(0x15), self.src.u8_at(0x16))
    }
    /// The number of extension blocks that follow.
    pub fn extensions(&self) -> u8 {
        self.src.u8_at(0x7e)
    }
    /// Established timings I, II and the manufacturer byte (0x23..=0x25).
    pub fn established(&self) -> u32 {
        u32::from_le_bytes([
            self.src.u8_at(0x23),
            self.src.u8_at(0x24),
            self.src.u8_at(0x25),
            0,
        ])
    }

    /// Descriptor `i` (0..4); `None` past the end.
    pub fn descriptor(&self, i: usize) -> Option<Descriptor> {
        let off = *DESCRIPTORS.get(i)?;
        let b: [u8; 18] = self.src.array_at(off);
        Some(decode_descriptor(&b))
    }

    /// The preferred mode: the first detailed timing (EDID 1.4 makes it
    /// preferred always; 1.3 says so with feature bit 1, which every
    /// monitor sets).
    pub fn preferred_mode(&self) -> Option<Mode> {
        (0..4).find_map(|i| match self.descriptor(i) {
            Some(Descriptor::Timing(m)) => m,
            _ => None,
        })
    }

    /// `drm_edid_get_monitor_name()`.
    pub fn monitor_name(&self) -> Option<Text> {
        (0..4).find_map(|i| match self.descriptor(i) {
            Some(Descriptor::Name(t)) => Some(t),
            _ => None,
        })
    }

    /// Standard timing `i` (0..8); `None` when unused (`0x0101`, or a
    /// zero first byte) or past the end.
    pub fn standard_timing(&self, i: usize) -> Option<StandardTiming> {
        if i >= 8 {
            return None;
        }
        let b0 = self.src.u8_at(0x26 + 2 * i);
        let b1 = self.src.u8_at(0x27 + 2 * i);
        decode_std(b0, b1, self.version().1)
    }
}

/// `drm_mode_std()`'s size rule. `revision` is the EDID minor version (the
/// 16:10 aspect code means 1:1 before 1.3).
#[must_use]
pub const fn decode_std(b0: u8, b1: u8, revision: u8) -> Option<StandardTiming> {
    if b0 == 0 || (b0 == 1 && b1 == 1) {
        return None;
    }
    let hsize = (b0 as u32 + 31) * 8;
    let vsize = match b1 >> 6 {
        0 => {
            if revision < 3 {
                hsize
            } else {
                hsize * 10 / 16
            }
        }
        1 => hsize * 3 / 4,
        2 => hsize * 4 / 5,
        _ => hsize * 9 / 16,
    };
    Some(StandardTiming {
        hsize: hsize as u16,
        vsize: vsize as u16,
        refresh: (b1 & 0x3f) + 60,
    })
}

/// One 18-byte descriptor.
#[must_use]
pub fn decode_descriptor(b: &[u8; 18]) -> Descriptor {
    if b[0] != 0 || b[1] != 0 {
        return Descriptor::Timing(decode_detailed(b));
    }
    match b[3] {
        0xfc => Descriptor::Name(Text::new(&b[5..])),
        0xff => Descriptor::Serial(Text::new(&b[5..])),
        0xfe => Descriptor::String(Text::new(&b[5..])),
        0xfd => Descriptor::Range {
            min_vfreq: b[5],
            max_vfreq: b[6],
            min_hfreq_khz: b[7],
            max_hfreq_khz: b[8],
            max_clock_mhz: u16::from(b[9]) * 10,
        },
        t => Descriptor::Other(t),
    }
}

/// `drm_mode_detailed()`: a detailed timing descriptor as a mode, `None`
/// where Linux discards it (stereo, active area under 64 pixels, a zero
/// sync pulse width, a zero pixel clock). Sync ends past the total are
/// fixed up the way Linux does (total = end + 1).
#[must_use]
pub const fn decode_detailed(b: &[u8; 18]) -> Option<Mode> {
    let clock = u16::from_le_bytes([b[0], b[1]]) as u32 * 10;
    let hactive = (b[2] as u16) | (((b[4] & 0xf0) as u16) << 4);
    let hblank = (b[3] as u16) | (((b[4] & 0x0f) as u16) << 8);
    let vactive = (b[5] as u16) | (((b[7] & 0xf0) as u16) << 4);
    let vblank = (b[6] as u16) | (((b[7] & 0x0f) as u16) << 8);
    let hsync_offset = (b[8] as u16) | (((b[11] & 0xc0) as u16) << 2);
    let hsync_width = (b[9] as u16) | (((b[11] & 0x30) as u16) << 4);
    let vsync_offset = ((b[10] >> 4) as u16) | (((b[11] & 0x0c) as u16) << 2);
    let vsync_width = ((b[10] & 0x0f) as u16) | (((b[11] & 0x03) as u16) << 4);
    let misc = b[17];
    if clock == 0 || misc & 0x60 != 0 || hactive < 64 || vactive < 64 {
        return None;
    }
    if hsync_width == 0 || vsync_width == 0 {
        return None;
    }
    let hsync_start = hactive + hsync_offset;
    let hsync_end = hsync_start + hsync_width;
    let mut htotal = hactive + hblank;
    let vsync_start = vactive + vsync_offset;
    let vsync_end = vsync_start + vsync_width;
    let mut vtotal = vactive + vblank;
    if hsync_end > htotal {
        htotal = hsync_end + 1;
    }
    if vsync_end > vtotal {
        vtotal = vsync_end + 1;
    }
    // DRM_EDID_PT_SEPARATE_SYNC: polarity bits only mean that with
    // digital separate sync; Linux reads them regardless.
    Some(Mode {
        clock_khz: clock,
        hdisplay: hactive,
        hsync_start,
        hsync_end,
        htotal,
        vdisplay: vactive,
        vsync_start,
        vsync_end,
        vtotal,
        interlace: misc & 0x80 != 0,
        phsync: misc & 0x02 != 0,
        pvsync: misc & 0x04 != 0,
        width_mm: (b[12] as u16) | (((b[14] & 0xf0) as u16) << 4),
        height_mm: (b[13] as u16) | (((b[14] & 0x0f) as u16) << 8),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A real QEMU EDID (`qemu_edid_generate`, 1024x768 preferred) base
    /// block as `-device bochs-display,xres=1024,yres=768` exposes it.
    pub(crate) fn sample() -> [u8; 128] {
        let mut e = [0u8; 128];
        e[..8].copy_from_slice(&HEADER);
        // "RHT", product 0x1234, serial 0, week 42 of 2014, EDID 1.4.
        e[8..10].copy_from_slice(&[0x49, 0x14]);
        e[10..12].copy_from_slice(&0x1234u16.to_le_bytes());
        e[0x10] = 42;
        e[0x11] = 24;
        e[0x12] = 1;
        e[0x13] = 4;
        e[0x15] = 33;
        e[0x16] = 25;
        // Standard timings unused but one: 1280x1024@60 (5:4).
        for i in 0..8 {
            e[0x26 + 2 * i] = 1;
            e[0x27 + 2 * i] = 1;
        }
        e[0x26] = (1280 / 8 - 31) as u8;
        e[0x27] = 0x80;
        // DTD: 1024x768, 65 MHz, hblank 320, vblank 38, sync 24/136, 3/6.
        let dtd: [u8; 18] = [
            0x64, 0x19, 0x00, 0x40, 0x41, 0x00, 0x26, 0x30, 0x18, 0x88, 0x36, 0x00, 0x30, 0xe4,
            0x10, 0x00, 0x00, 0x18,
        ];
        e[0x36..0x48].copy_from_slice(&dtd);
        let mut name = [0u8; 18];
        name[3] = 0xfc;
        name[5..18].copy_from_slice(b"QEMU Monitor\n");
        e[0x48..0x5a].copy_from_slice(&name);
        let sum = e.iter().fold(0u8, |a, &x| a.wrapping_add(x));
        e[127] = 0u8.wrapping_sub(sum);
        e
    }

    #[test]
    fn decodes_the_sample() {
        let b = sample();
        let e = Edid::new(&b[..]).unwrap();
        assert_eq!(e.version(), (1, 4));
        assert_eq!(&e.manufacturer(), b"RHT");
        assert_eq!(e.product(), 0x1234);
        assert_eq!(e.manufactured(), (42, 2014));
        assert_eq!(e.size_cm(), (33, 25));
        let m = e.preferred_mode().unwrap();
        assert_eq!((m.hdisplay, m.vdisplay), (1024, 768));
        assert_eq!(m.clock_khz, 65_000);
        assert_eq!((m.hsync_start, m.hsync_end, m.htotal), (1048, 1184, 1344));
        assert_eq!((m.vsync_start, m.vsync_end, m.vtotal), (771, 777, 806));
        assert_eq!(m.vrefresh(), 60);
        assert_eq!((m.width_mm, m.height_mm), (304, 228));
        assert_eq!(e.monitor_name().unwrap().as_str(), Some("QEMU Monitor"));
        assert_eq!(
            e.standard_timing(0),
            Some(StandardTiming {
                hsize: 1280,
                vsize: 1024,
                refresh: 60
            })
        );
        assert_eq!(e.standard_timing(1), None);
        assert_eq!(e.standard_timing(8), None);
    }

    #[test]
    fn rejects() {
        let mut b = sample();
        assert_eq!(Edid::new(&b[..64]).unwrap_err(), EdidError::Short);
        b[127] = b[127].wrapping_add(1);
        assert_eq!(Edid::new(&b[..]).unwrap_err(), EdidError::Checksum(1));
        assert!(Edid::new_unchecked(&b[..]).is_ok());
        b[1] = 0;
        b[2] = 0;
        assert_eq!(Edid::new(&b[..]).unwrap_err(), EdidError::Header(6));
        assert_eq!(header_score(&[0u8; 4][..]), 0);
    }
}
