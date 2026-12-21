//! Pure encodings for `csi_hw_s_lane`, `csi_hw_s_control` and
//! `csi_hw_s_config`. The packet filter uses the sensor's wire VC.
//! The destination slot is a separate local output index.
use crate::{Invalid, Result, Unsupported, regs as r};
use csi2::{DataType, Link, PacketId, Phy, frame::Layout};
use hw::{
    Bound,
    time::{ms, us},
};

/// Selected register layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Revision {
    /// Six register banks and up to four pixels per clock.
    V54,
    /// Ten register banks and up to eight pixels per clock.
    V80,
}
impl Revision {
    /// Major and minor bytes. Compare the high half of VERSION.
    #[must_use]
    pub const fn version(self) -> u32 {
        match self {
            Self::V54 => r::V54,
            Self::V80 => r::V80,
        }
    }
    /// Number of local output register sets.
    #[must_use]
    pub const fn outputs(self) -> usize {
        match self {
            Self::V54 => 6,
            Self::V80 => 10,
        }
    }
    /// Width of the channel mask and shadow-update registers.
    #[must_use]
    pub const fn mask(self) -> u32 {
        match self {
            Self::V54 => 0x3f,
            Self::V80 => u32::MAX,
        }
    }
    /// Receiver interrupt bits implemented on this revision.
    #[must_use]
    pub const fn errors(self) -> u32 {
        match self {
            Self::V54 => 0x00ff_f07f,
            Self::V80 => 0x01ff_f1ff,
        }
    }
    /// Linux default pixels per internal clock.
    #[must_use]
    pub const fn pixels(self) -> Pixels {
        match self {
            Self::V54 => Pixels::Four,
            Self::V80 => Pixels::Eight,
        }
    }
}

/// Filter keys from `CSI_MODE_*` in `exynos_is_dt.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Interleave {
    /// Route everything to output zero.
    ChannelZero = 0,
    /// Select by packet data type.
    DataType = 1,
    /// Select by sensor virtual channel.
    VirtualChannel = 2,
    /// Select by both fields.
    Both = 3,
}
impl Interleave {
    /// Whether two packet identifiers match under this mode.
    #[inline]
    #[must_use]
    pub const fn matches(self, a: PacketId, b: PacketId) -> bool {
        (self as u8 & 1 == 0 || a.dt().bits() == b.dt().bits())
            && (self as u8 & 2 == 0 || a.vc() == b.vc())
    }
}

/// Internal pixels per cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Pixels {
    /// One.
    One,
    /// Two.
    Two,
    /// Four.
    Four,
    /// Eight.
    Eight,
}
/// Parallel output selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Parallel {
    /// Normal on-the-fly connection.
    #[default]
    Off,
    /// 32 bits.
    Bits32,
    /// 64 bits.
    Bits64,
    /// 128 bits. Linux uses this for POTF.
    Bits128,
}
/// RAW prediction format on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Decompress {
    /// Pass through.
    #[default]
    Off = 0,
    /// RAW7 or RAW8 to 10 bits.
    Simple = 1,
    /// RAW6 to 10 bits or RAW10 to 14 bits.
    Advanced = 3,
}

/// Stream description for a single output.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Packet selector from the sensor.
    pub id: PacketId,
    /// Programmed horizontal resolution.
    pub width: u16,
    /// Programmed vertical resolution.
    pub height: u16,
    /// Optional line interrupt number.
    pub line: Option<u16>,
    /// Optional pixel packing override.
    pub pixels: Option<Pixels>,
    /// Parallel on-the-fly bus width.
    pub parallel: Parallel,
    /// DPCM expansion.
    pub decompress: Decompress,
    /// Reverse color channels in an RGB stream.
    pub swap_rgb: bool,
    /// Initial frame counter.
    pub count: u32,
}
impl Stream {
    /// Uncompressed stream with revision-specific internal pixel width.
    #[must_use]
    pub const fn new(id: PacketId, width: u16, height: u16) -> Self {
        Self {
            id,
            width,
            height,
            line: None,
            pixels: None,
            parallel: Parallel::Off,
            decompress: Decompress::Off,
            swap_rgb: false,
            count: 0,
        }
    }
    /// Translate an uncompressed CSI-2 packet layout into the dimensions
    /// programmed by [Self::words]. RAW uses pixels. User-defined and
    /// embedded data travel as opaque bytes. A format known only to the
    /// sensor must be interpreted after capture.
    pub fn packets(layout: Layout) -> Result<Self> {
        layout.encoded_bytes().map_err(|_| Invalid::Geometry)?;
        let width = packet_width(layout.id, layout.word_count)?;
        Ok(Self::new(layout.id, width, layout.rows))
    }

    /// Validate the combination and encode ISP_CONFIG, ISP_RESOL and ISP_SYNC.
    #[inline]
    pub fn words(self, rev: Revision) -> Result<Words> {
        if self.width == 0
            || self.height == 0
            || self.line.is_some_and(|l| l == 0 || l > self.height)
        {
            return Err(Invalid::Geometry.into());
        }
        let dt = self.id.dt().bits();
        let valid = match self.decompress {
            Decompress::Off => matches!(dt,0x12|0x18..=0x24|0x28..=0x2e|0x30..=0x37|0x3a),
            Decompress::Simple => matches!(dt, 0x29 | 0x2a),
            Decompress::Advanced => matches!(dt, 0x28 | 0x2b),
        };
        if !valid || self.swap_rgb && !(0x20..=0x24).contains(&dt) {
            return Err(Unsupported::Format(dt).into());
        }
        let pixels = self.pixels.unwrap_or(rev.pixels());
        if pixels as u8 > rev.pixels() as u8 {
            return Err(Unsupported::Pixels.into());
        }
        let format = (u32::from(self.id.vc()) << 16)
            | ((self.parallel as u32) << 14)
            | ((pixels as u32) << 12)
            | (u32::from(self.swap_rgb) << 10)
            | ((self.decompress as u32) << 8)
            | (u32::from(dt) << 2);
        let size = (u32::from(self.height) << 16) | u32::from(self.width);
        let sync = if self.decompress == Decompress::Off {
            0
        } else {
            7 << 18
        };
        Ok(Words { format, size, sync })
    }
}

// linux: csi_hw_s_config selects the wire data type. USER and
// EMBEDDED8 payloads use packed byte transfer in csi_hw_s_config_dma.
pub(crate) fn packet_width(id: PacketId, count: u16) -> Result<u16> {
    let dt = id.dt();
    if dt.is_user() || dt == DataType::EMBEDDED8 {
        Ok(count)
    } else if let Some(raw) = dt.raw() {
        raw.pixels(count)
            .and_then(|n| u16::try_from(n).ok())
            .ok_or_else(|| Invalid::Geometry.into())
    } else {
        Err(Unsupported::Format(dt.bits()).into())
    }
}

/// One output's requested or active registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Words {
    /// VC, data type, packing and compression.
    pub format: u32,
    /// Height in the upper 16 bits and width in the lower 16 bits.
    pub size: u32,
    /// Horizontal synchronization interval.
    pub sync: u32,
}

hw::flags! {
    /// Link behavior. These option bits are independent of the register layout.
    pub struct Options(u8) {
        /// Enable pixel alignment.
        ALIGN=0,"ALIGN";
        /// Enable efficient packet delimiters.
        LRTE=1,"LRTE";
        /// Descramble incoming traffic.
        DESCRAMBLE=2,"DESCRAMBLE";
        /// Enable automatic clock gating when disabled.
        QCHANNEL=3,"QCHANNEL";
        /// Route frame notifications through a separate downstream owner.
        ERRORS_ONLY=4,"ERRORS_ONLY";
    }
}

/// Receiver polling bounds.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Software reset.
    pub reset: Bound,
    /// End of one selected frame, polling mode only.
    pub frame: Bound,
    /// Lane stop or ULPS.
    pub idle: Bound,
}
impl Timeouts {
    /// Linux reset cadence and budget. The optional frame and idle
    /// waits have independent configurable host watchdogs.
    pub const LINUX: Self = Self {
        reset: Bound::new(us(100), us(10)),
        frame: Bound::new(ms(200), us(50)),
        idle: Bound::new(ms(10), us(10)),
    };
}
impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// One link and its complete output selection.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Expected link layout.
    pub revision: Revision,
    /// Shared with the caller's PHY driver.
    pub link: Link,
    /// Packet comparison mode.
    pub interleave: Interleave,
    /// Active on-the-fly routes, indexed by local channel.
    pub streams: [Option<Stream>; r::CHANNELS],
    /// Receiver features and interrupt policy.
    pub options: Options,
    /// Reset and observation limits.
    pub timeouts: Timeouts,
}
impl Config {
    /// Start with empty routes and full packet matching.
    #[must_use]
    pub const fn new(revision: Revision, link: Link) -> Self {
        Self {
            revision,
            link,
            interleave: Interleave::Both,
            streams: [None; r::CHANNELS],
            options: Options::ALIGN,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Install a stream at an existing output index. Whole-link checks
    /// happen in [`Self::plan`] before taking ownership of any hardware.
    pub fn output(mut self, id: u8, stream: Stream) -> Result<Self> {
        let i = usize::from(id);
        if i >= self.revision.outputs() {
            return Err(Invalid::Channel(id).into());
        }
        self.streams[i] = Some(stream);
        Ok(self)
    }
    /// Route all members of a uniform packet group to distinct unused
    /// outputs. Check lane agreement and interleave collisions before
    /// exposing the updated configuration.
    pub fn route<const N: usize>(
        mut self,
        group: &csi2::frame::Multiplex<N>,
        outputs: [u8; N],
    ) -> Result<Self> {
        for (&layout, index) in group.streams().iter().zip(outputs) {
            if layout.lanes != self.link.lanes() {
                return Err(Invalid::Lanes.into());
            }
            let i = usize::from(index);
            if i >= self.revision.outputs() {
                return Err(Invalid::Channel(index).into());
            }
            if self.streams[i].is_some() {
                return Err(Invalid::Ambiguous(index).into());
            }
            self.streams[i] = Some(Stream::packets(layout)?);
        }
        self.plan()?;
        Ok(self)
    }
    /// Derive the complete lane, option and stream masks.
    pub fn plan(&self) -> Result<Plan> {
        let t = self.timeouts;
        if [t.reset, t.frame, t.idle]
            .iter()
            .any(|b| b.poll.is_zero() && !b.limit.is_zero())
        {
            return Err(Invalid::Interval.into());
        }
        if self.options.0 & !31 != 0 {
            return Err(Invalid::Options(self.options.0).into());
        }
        let mut active = 0;
        let mut line = 0;
        for (i, s) in self.streams.iter().enumerate() {
            let Some(stream) = s else {
                continue;
            };
            if i >= self.revision.outputs() {
                return Err(Invalid::Channel(i as u8).into());
            }
            stream.words(self.revision)?;
            if self.streams[..i]
                .iter()
                .flatten()
                .any(|other| self.interleave.matches(stream.id, other.id))
            {
                return Err(Invalid::Ambiguous(i as u8).into());
            }
            active |= 1 << i;
            if stream.line.is_some() {
                line |= 1 << i;
            }
        }
        if active == 0 || self.interleave == Interleave::ChannelZero && active != 1 {
            return Err(Invalid::Routes.into());
        }
        let (lane, data) = lane_words(self.link)?;
        let control = lane
            | ((self.interleave as u32) << 10)
            | (u32::from(self.options.contains(Options::DESCRAMBLE)) << 3);
        Ok(Plan {
            active,
            line,
            control,
            data,
        })
    }
}

/// Linux `csi_hw_s_lane` enables shared C-PHY inputs in pairs.
#[inline]
pub(crate) fn lane_words(link: Link) -> Result<(u32, u32)> {
    let lanes = link.lanes();
    if !lanes.is_identity() {
        return Err(Invalid::Lanes.into());
    }
    let mut control = u32::from(lanes.count() - 1) << 8;
    let data = match lanes.phy() {
        Phy::Dphy => u32::from(lanes.mask()),
        Phy::Cphy => {
            control |= r::TRIOS;
            if lanes.count() == 3 { 15 } else { 3 }
        }
    };
    Ok((control, data))
}

/// Shared register contributions from all routes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Output channel mask.
    pub active: u32,
    /// Subset of active channels with line notification.
    pub line: u32,
    /// PHY selection, lane count, interleave and descrambler.
    pub control: u32,
    /// Four-bit PHY data enable value before shifting.
    pub data: u32,
}

/// Raw PHY_STATUS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyStatus(pub u32);
impl PhyStatus {
    /// Data lanes in stop state.
    #[must_use]
    pub const fn stopped(self) -> u8 {
        ((self.0 >> 4) & 15) as u8
    }
    /// Data lanes in ultra-low-power state.
    #[must_use]
    pub const fn ulps(self) -> u8 {
        ((self.0 >> 8) & 15) as u8
    }
    /// Differential clock stop state.
    #[must_use]
    pub const fn clock_stopped(self) -> bool {
        self.0 & 1 != 0
    }
    /// Differential clock ultra-low-power state.
    #[must_use]
    pub const fn clock_ulps(self) -> bool {
        self.0 & 2 != 0
    }
    /// Every selected data slice is stopped or in ULPS. A continuously
    /// supplied differential clock does not prevent data quiescence.
    #[must_use]
    pub const fn idle(self, data: u32) -> bool {
        ((self.stopped() | self.ulps()) as u32) & data == data
    }
}
