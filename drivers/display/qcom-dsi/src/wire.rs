//! linux: dsi_ctrl_hw_cmn.c and dsi_ctrl_hw_2_2.c.
use crate::{Config, Core, Error, Invalid, Result, Unsupported};
use dsi::{Format, Header, Traffic, link::Lanes};

/// The pattern-generator FIFO includes the command header.
pub const FIFO_BYTES: usize = 64;
/// The hardware read count is sixteen bits and includes header and CRC.
pub const MAX_RX: usize = u16::MAX as usize - 6;

/// One physical pad bit per logical lane nibble.
pub const fn swap(lanes: Lanes) -> u32 {
    let [a, b, c, d] = lanes.pads();
    (1 << a) | (0x10 << b) | (0x100 << c) | (0x1000 << d)
}
/// Embedded mode header in command FIFO order. The last flag is set.
pub const fn embedded(h: Header, bta: bool) -> u32 {
    u32::from_le_bytes([
        h.data[0],
        h.data[1],
        h.id,
        0x80 | ((h.long as u8) << 6) | ((bta as u8) << 5),
    ])
}
/// Maximum-return prefix of a read batch. The following read is the
/// terminating descriptor and is solely responsible for bus turnaround.
/// linux: dsi_set_max_return_size and dsi_ctrl_copy_and_pad_cmd.
pub(crate) const fn read_prefix(id: u8, count: u16) -> u32 {
    let [lo, hi] = count.to_le_bytes();
    u32::from_le_bytes([lo, hi, (id & 0xc0) | dsi::ty::MAX_RETURN, 0])
}

/// Select a line in the vertical front porch for a command. The core
/// counts from VSYNC. The first usable line is one after active data.
/// linux: dsi_configure_command_scheduling.
pub(crate) fn schedule(total: u16, front: u16, offset: u16) -> Result<u32> {
    if front == 0 || front > total {
        return Err(Error::Invalid(Invalid::Timing));
    }
    let line = if offset == 0 || offset >= front {
        1
    } else {
        offset
    };
    Ok((1 << 28) | u32::from(total - front + line))
}

/// Header plus padded long payload, excluding the FIFO's extra alignment word.
pub const fn length(h: Header) -> usize {
    4 + h.payload().next_multiple_of(4)
}
/// A read carries its own prefix. Keep turnarounds on a separate trigger.
pub(crate) const fn can_append(
    pending: usize,
    lp: bool,
    h: Header,
    flags: dsi::Flags,
    read: bool,
) -> bool {
    lp == flags.lp && !flags.ack && !read && length(h) <= FIFO_BYTES.saturating_sub(pending)
}
/// Long read extension. The first reply needs four header bytes.
/// Subsequent reads can use all but two CRC bytes in the 16-byte window.
pub(crate) fn next(done: usize, total: usize) -> usize {
    total.min(done.saturating_add(if done == 0 { 10 } else { 14 }))
}
/// Pairs in the timing and stream registers.
pub(crate) const fn pair(high: u16, low: u16) -> u32 {
    ((high as u32) << 16) | low as u32
}

/// Validated frame register image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Active horizontal edges.
    pub horizontal: u32,
    /// Active vertical edges.
    pub vertical: u32,
    /// Video totals minus one.
    pub total: u32,
    /// Horizontal pulse.
    pub hsync: u32,
    /// Vertical pulse.
    pub vsync: u32,
    /// Video mode and power stops.
    pub video: u32,
    /// Command format.
    pub command: u32,
    /// Bus width and idle time between commands and frames.
    pub command2: u32,
    /// Command stream stride and DCS type.
    pub stream: u32,
    /// Command interface dimensions.
    pub size: u32,
    /// Compression mode.
    pub compress: u32,
    /// Compressed bytes per slice in the command stream.
    pub slice: u32,
}

impl Frame {
    /// linux: set_video_timing, setup_cmd_stream and sde_dsc_populate_dsc_private_params.
    pub fn new(c: Config) -> Result<Self> {
        let link = c.link;
        let width = link
            .active_clocks()
            .map_err(|_| Error::Invalid(Invalid::Link))?;
        if c.clock_post > 63
            || c.clock_pre > 63
            || c.timeouts.command.poll.is_zero()
            || c.timeouts.drain.poll.is_zero()
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let m = link.mode;
        let (vf, cmd) = match link.format {
            Format::Rgb565 => (0, 6),
            Format::Rgb666 => (1, 7),
            Format::Loose666 => (2, 8),
            Format::Rgb888 => (3, 8),
        };
        let traffic = match link.traffic {
            Traffic::Command | Traffic::SyncPulse => 0,
            Traffic::SyncEvent => 1,
            Traffic::Burst => 2,
        };
        let vc = u32::from(link.channel.index());
        let lp = c.blank;
        let video = vc
            | (vf << 4)
            | (traffic << 8)
            | (u32::from(lp.bllp) << 12)
            | (u32::from(lp.end) << 15)
            | (u32::from(lp.sync) << 16)
            | (u32::from(lp.back) << 20)
            | (u32::from(lp.front) << 24)
            | (u32::from(c.pulse) << 28)
            | (u32::from(c.interleave) << 31);
        // linux: widebus_support, six compressed bytes per pixel clock.
        let wide = c.core == Core::V2_10 && link.compression.is_some();
        // Without the wide bus linux sends ten-bit streams as RGB888.
        let deep = link.compression.is_some_and(|c| c.profile.depth() == 10);
        let cmd = if wide && deep { 9 } else { cmd };
        if wide && link.traffic != Traffic::Command {
            return Err(Error::Unsupported(Unsupported::Compression));
        }
        let (bytes, compress, slice) = if let Some(dsc) = link.compression {
            let sw = dsc.geometry.slice_width;
            let slices = u16::from(c.slices);
            let packets = (m.hdisplay / sw).checked_div(slices).unwrap_or(0);
            if !matches!((slices, packets), (1 | 2 | 4, 1 | 2 | 4))
                || m.hdisplay / sw != packets * slices
            {
                return Err(Error::Unsupported(Unsupported::Compression));
            }
            let a = 1 | ((u32::from(m.hdisplay) % 3) << 4) | (u32::from(packets >> 1) << 6);
            let bytes = u32::from(sw) * u32::from(slices);
            let (comp, slice) = if link.traffic == Traffic::Command {
                let shift = if vc == 0 { 0 } else { 16 };
                ((a | 0x3900) << shift, u32::from(sw) << shift)
            } else {
                (a | 0xb00 | (bytes << 16), 0)
            };
            (bytes, comp, slice)
        } else {
            (
                link.row_bytes()
                    .map_err(|_| Error::Invalid(Invalid::Link))?,
                0,
                0,
            )
        };
        if bytes >= u32::from(u16::MAX) && link.traffic == Traffic::Command {
            return Err(Error::Unsupported(Unsupported::Size));
        }
        let columns = if wide { width.div_ceil(2) } else { width };
        let hs = m.htotal - m.hsync_start;
        let vs = m.vtotal - m.vsync_start;
        Ok(Self {
            horizontal: pair(hs + width, hs),
            vertical: pair(vs + m.vdisplay, vs),
            total: pair(m.vtotal - 1, m.htotal - m.hdisplay + width - 1),
            hsync: pair(m.hsync_end - m.hsync_start, 0),
            vsync: pair(m.vsync_end - m.vsync_start, 0),
            video,
            command: cmd,
            command2: 1 << 16 | u32::from(wide) << 20,
            stream: ((bytes + 1) << 16) | (vc << 8) | 0x39,
            size: pair(m.vdisplay, columns),
            compress,
            slice,
        })
    }
}
