//! First-access and stream timing, frame geometry and CSI-2 payload budget.
use super::Chip;
use crate::{Invalid, Result};
use core::time::Duration;
use csi2::{Link, PacketId, Phy, Raw, frame::Layout};
use hw::Instant;

/// Minimum intervals measured from the same physical edge. Use the
/// later of reset release and master clock becoming stable, sampled
/// on the HAL clock. Supply the limits for this module and clock rate.
///
/// Google Linux `zuma-komodo-camera.dtsi`, IMX858 changes 604e0c6
/// and 24b851f. A register access, including reading the product ID,
/// has its own delay even when stream enable is deferred.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ResetTiming {
    /// Time before the first register transaction.
    pub registers: Duration,
    /// Time before the first stream enable, inclusive of register delay.
    pub stream: Duration,
}
impl ResetTiming {
    /// Earliest legal register access and stream enable. Reject a delay
    /// that would be shortened by saturation of the monotonic clock.
    pub(super) fn deadlines(self, edge: Instant) -> Result<(Instant, Instant)> {
        window(edge, self.registers.as_nanos(), self.stream.as_nanos())
    }
}

// Check the full Duration range before narrowing to the HAL counter.
pub(super) fn window(edge: Instant, registers: u128, stream: u128) -> Result<(Instant, Instant)> {
    let at = edge.as_nanos();
    let enable = registers.max(stream);
    if enable > u128::from(u64::MAX - at) {
        return Err(Invalid::Interval.into());
    }
    Ok((
        Instant::from_nanos(at + registers as u64),
        Instant::from_nanos(at + enable as u64),
    ))
}

/// One operating mode, supplied alongside the matching sensor table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mode {
    /// Active output pixels per line.
    pub width: u16,
    /// Active output lines.
    pub height: u16,
    /// Precision transmitted by the primary image data type.
    pub depth: Raw,
    /// Active physical link, shared with the receiver.
    pub link: Link,
    /// Clock that advances the line counter, in Hz.
    pub clock_hz: u32,
    /// Periods of that clock per line including horizontal blanking.
    pub line_clocks: u32,
    /// Minimum frame length in line periods including vertical blanking.
    pub minimum_frame: u16,
}

impl Mode {
    /// Image word count per CSI-2 long packet.
    #[inline]
    pub fn word_count(self) -> Option<u16> {
        self.depth
            .word_count(u32::from(self.width))
            .filter(|&n| n > 0)
    }
    /// Build a primary-image filter and complete packet geometry. The
    /// receiver must separately check its virtual channel capacity.
    pub fn layout(self, vc: u8, markers: bool) -> Result<Layout> {
        self.delivered(vc, self.width, self.height, markers)
    }
    /// Build the full primary transport geometry when the receiver
    /// delivers extra columns or rows. Pass the total pixel dimensions
    /// and call [Self::outputs] to check the aggregate link budget.
    pub fn delivered(self, vc: u8, width: u16, rows: u16, markers: bool) -> Result<Layout> {
        let layout = Layout {
            lanes: self.link.lanes(),
            id: PacketId::new(vc, self.depth.dt()).ok_or(Invalid::Mode)?,
            rows,
            word_count: self.depth.word_count(width.into()).ok_or(Invalid::Mode)?,
            markers,
        };
        if !self.covers(layout) {
            return Err(Invalid::Mode.into());
        }
        layout.encoded_bytes().map_err(|_| Invalid::Mode)?;
        Ok(layout)
    }
    pub(super) fn covers(self, primary: Layout) -> bool {
        primary.lanes == self.link.lanes()
            && primary.id.dt() == self.depth.dt()
            && self.height > 0
            && primary.rows >= self.height
            && self.word_count().is_some_and(|n| primary.word_count >= n)
            && self.depth.pixels(primary.word_count).is_some()
    }
    /// Round a requested interval up to whole line periods. The return
    /// value must fit the standard 16-bit exposure and frame registers.
    #[inline]
    pub fn lines(self, interval: Duration) -> Option<u16> {
        u16::try_from(self.lines32(interval)?).ok()
    }
    /// Round an interval up to line periods including long exposures.
    #[inline]
    pub fn lines32(self, interval: Duration) -> Option<u32> {
        if self.clock_hz == 0 || self.line_clocks == 0 {
            return None;
        }
        let n = interval.as_nanos() * u128::from(self.clock_hz);
        let div = u128::from(self.line_clocks) * 1_000_000_000;
        u32::try_from(n.div_ceil(div)).ok()
    }
    /// Duration of a whole number of lines, rounded up to nanoseconds.
    #[inline]
    pub fn duration(self, lines: u16) -> Option<Duration> {
        self.duration32(u32::from(lines))
    }
    /// As [Self::duration] for counts beyond one coarse register.
    #[inline]
    pub fn duration32(self, lines: u32) -> Option<Duration> {
        if self.clock_hz == 0 || self.line_clocks == 0 {
            return None;
        }
        let cycles = u64::from(self.line_clocks) * u64::from(lines);
        let clock = u64::from(self.clock_hz);
        let ns = ((cycles % clock) * 1_000_000_000).div_ceil(clock);
        Some(Duration::from_secs(cycles / clock) + Duration::from_nanos(ns))
    }
    /// Minimum link bits per second for one long packet per active row
    /// plus the frame start and end short packets. Budget blanking,
    /// embedded metadata, other channels and PHY overhead externally.
    #[inline]
    pub fn payload_rate(self, frame: u16) -> Option<u64> {
        self.image_rate(frame, 1)
    }
    pub(super) fn image_rate(self, frame: u16, count: u8) -> Option<u64> {
        if self.clock_hz == 0 || self.line_clocks == 0 || self.height == 0 || frame < self.height {
            return None;
        }
        let lanes = self.link.lanes();
        let long = lanes.packet_bytes(Some(self.word_count()?));
        let bytes = long as u128 * u128::from(self.height) + 2 * lanes.header_bytes() as u128;
        let cycles = u128::from(frame) * u128::from(self.line_clocks);
        u64::try_from((bytes * u128::from(count) * 8 * u128::from(self.clock_hz)).div_ceil(cycles))
            .ok()
    }
    /// Validate the geometry and worst-case primary image bandwidth.
    pub fn validate(self, chip: Chip) -> Result<()> {
        chip.check()?;
        let l = chip.limits();
        let lanes = self.link.lanes();
        let transport = match chip {
            Chip::Ov02b10 | Chip::Gc02m1b => lanes.phy() == Phy::Dphy && lanes.count() == 1,
            Chip::Imx471 | Chip::Ov13b10 => {
                lanes.phy() == Phy::Dphy && matches!(lanes.count(), 2 | 4)
            }
            Chip::Imx858Linear | Chip::S5kgnk => lanes.phy() == Phy::Cphy && lanes.count() == 3,
            Chip::Imx858 | Chip::Isocell(_) => true,
        };
        let format = match chip {
            Chip::Imx858 | Chip::Isocell(_) => {
                matches!(self.depth, Raw::Bits10 | Raw::Bits12 | Raw::Bits14)
            }
            _ => self.depth == Raw::Bits10,
        };
        if !transport
            || !format
            || self.width == 0
            || self.width > l.width
            || self.height > l.height
            || self.minimum_frame > l.frame
            || self.minimum_frame.saturating_sub(l.margin) < l.minimum
            || (chip == Chip::Ov02b10 && self.minimum_frame < 1220)
            || self
                .payload_rate(self.minimum_frame)
                .is_none_or(|r| r > self.link.bits_per_second())
        {
            return Err(Invalid::Mode.into());
        }
        Ok(())
    }
}
