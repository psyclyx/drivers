//! Host reset, programming, interrupt ownership and teardown.
mod handoff;
mod sleep;
use crate::{
    Error, Fault, Invalid, Result, Wait, read,
    regs::{
        ACK_ERR_STATUS, CLK_CTRL, CLK_STATUS, CLKOUT_TIMING_CTRL, CMD_MDP_SW_TRIGGER,
        COMMAND_COMPRESSION, COMMAND_COMPRESSION2, COMMAND_MODE_MDP_CTRL, COMMAND_MODE_MDP_CTRL2,
        COMMAND_MODE_MDP_DCS_CMD_CTRL, CPHY_MODE_CTRL, CTRL, DEBUG_CTRL, DLN0_PHY_ERR,
        DMA_SCHEDULE_CTRL, DMA_SCHEDULE_CTRL2, EOT_PACKET_CTRL, ERR_INT_MASK0, FIFO_STATUS,
        HS_TIMER_CTRL, INT_CTRL, LANE_CTRL, LANE_SWAP_CTRL, MISR_VIDEO_CTRL, PHY_SW_RESET,
        SOFT_RESET, STATUS, STREAM_CTRL, STREAM_TOTAL, TIMEOUT_STATUS, TIMING_DB_MODE,
        TIMING_FLUSH, TPG_CTRL, TPG_DMA_FIFO_RESET, TRIG_CTRL, VIDEO_COMPRESSION,
        VIDEO_MODE_ACTIVE_H, VIDEO_MODE_ACTIVE_V, VIDEO_MODE_CTRL, VIDEO_MODE_DATA_CTRL,
        VIDEO_MODE_HSYNC, VIDEO_MODE_TOTAL, VIDEO_MODE_VSYNC, VIDEO_MODE_VSYNC_VPOS,
    },
    update,
    wire::{self, Frame},
};
use core::time::Duration;
use dsi::{Link, Traffic, link::Lanes};
pub use handoff::Revision;
use hw::{
    Barrier, Bound, BusAddr, Diag, DmaBuffer, Fence, Mmio, NopHal, Reg, Sleep,
    dma::HostDma,
    lifecycle::enter,
    time::{ms, us},
    wait,
};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready for handoff.
    Attached,
    /// Quiescing both engines.
    Reset,
    /// Engine clocks may be gated.
    Stopped,
    /// Accepting panel commands.
    Running,
    /// Display source enabled.
    Streaming,
    /// A command is outstanding.
    Busy,
    /// Entering lane retention. Retry suspend after cancellation.
    Suspending,
    /// ULPS held with automatic gating disabled.
    Sleeping,
    /// Powering down the lane blocks under an active ULPS request.
    Clamping,
    /// PHY reset masked while the display domain is off.
    Clamped,
    /// Restoring lane and controller programming under the clamps.
    Restoring,
    /// Leaving ULPS and restoring the previous link gates.
    Waking,
    /// Stop before reusing the engines.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Reset => Reset,
        Stopped => Stopped,
        Running => Running,
        Streaming => Running,
        Busy => Running,
        Suspending => Running,
        Sleeping => Stopped,
        Clamping => Configured,
        Clamped => Stopped,
        Restoring => Configured,
        Waking => Configured,
        Failed => Failed,
    }
}
/// Video intervals sent in low-power mode.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blank {
    /// Horizontal front porch.
    pub front: bool,
    /// Horizontal back porch.
    pub back: bool,
    /// Horizontal sync active.
    pub sync: bool,
    /// Blanking low-power interval.
    pub bllp: bool,
    /// Last blanking interval.
    pub end: bool,
}

/// Host command and reset timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Command-completion timeout and polling interval.
    pub command: Bound,
    /// FIFO drain timeout and polling interval.
    pub drain: Bound,
    /// Soft reset pulse width.
    pub reset: Duration,
    /// Command FIFO reset pulse width.
    pub fifo: Duration,
    /// PHY reset pulse width.
    pub phy: Duration,
    /// Settle after releasing PHY reset.
    pub settle: Duration,
}
impl Timeouts {
    /// linux: dsi_ctrl_hw_cmn.c and dsi_ctrl.c.
    pub const LINUX: Self = Self {
        command: Bound::new(ms(200), us(10)),
        drain: Bound::new(ms(200), us(10)),
        reset: us(1),
        fifo: us(1),
        phy: ms(1),
        settle: us(100),
    };
}
/// Programming differences between controller versions.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Core {
    /// 24-bit pixel bus and lane routing in the host.
    #[default]
    V2_4,
    /// 48-bit bus for compressed command streams, lane routing only in the PHY and a
    /// priority for the command DMA. linux: dsi_catalog_ctrl_setup.
    V2_10,
}
/// Lines after the active area in which a command may start while the panel
/// paces the frames. linux: dsi_configure_command_scheduling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommandWindow {
    /// First line.
    pub line: u16,
    /// How many lines.
    pub lines: u16,
}
/// Settings from the caller's panel and hardware description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Electrical and frame protocol.
    pub link: Link,
    /// Physical lane routing.
    pub pads: Lanes,
    /// Clock pre in byte clocks.
    pub clock_pre: u8,
    /// Clock post in byte clocks.
    pub clock_post: u8,
    /// DSC slices in one packet: 1, 2 or 4.
    pub slices: u8,
    /// Low-power stops.
    pub blank: Blank,
    /// Explicit sync start and end packets.
    pub pulse: bool,
    /// Interleave commands on the last line.
    pub interleave: bool,
    /// External tearing effect input.
    pub external_te: bool,
    /// Do not require received EoT.
    pub ignore_rx_eot: bool,
    /// Check ECC and CRC of received packets. Boot firmware may leave this off.
    pub check_rx: bool,
    /// Enable the v2 PHY isolation control.
    pub isolation: bool,
    /// Controller version.
    pub core: Core,
    /// The display processor starts each command frame, on its own tearing
    /// check. [`Controller::frame`] is not for such a link.
    pub source_paced: bool,
    /// Host polling and pulse lengths.
    pub timeouts: Timeouts,
}

impl Config {
    // Register image and stable v2.4 control fields for live takeover.
    fn host(self) -> [(Reg<u32>, u32, u32); 7] {
        let mdp = if self.link.traffic != Traffic::Command || self.source_paced {
            0
        } else if self.external_te {
            6
        } else {
            4
        };
        [
            (LANE_SWAP_CTRL, wire::swap(self.pads), 0xffff),
            (DMA_SCHEDULE_CTRL, 0, 0x1000_ffff),
            (DMA_SCHEDULE_CTRL2, 0, u32::MAX),
            (
                TRIG_CTRL,
                4 | (mdp << 4) | (u32::from(self.external_te) << 31),
                0x8001_137f,
            ),
            (
                CLKOUT_TIMING_CTRL,
                u32::from(self.clock_pre) | (u32::from(self.clock_post) << 8),
                0x3f3f,
            ),
            (
                EOT_PACKET_CTRL,
                u32::from(self.link.eot) | (u32::from(self.ignore_rx_eot) << 4),
                0x11,
            ),
            (CPHY_MODE_CTRL, 0, 1),
        ]
    }
    // linux: dsi_ctrl_hw_cmn_host_setup, en_crc_check and en_ecc_check.
    fn ctrl(self) -> u32 {
        let check = if self.check_rx { 0x110_0000 } else { 0 };
        check | 0x100 | (((1u32 << self.link.lanes) - 1) << 4)
    }
    /// Unswapped, high-speed blanking, no external TE.
    pub const fn new(link: Link, clock_pre: u8, clock_post: u8) -> Self {
        Self {
            link,
            pads: Lanes::STRAIGHT,
            clock_pre,
            clock_post,
            slices: 1,
            blank: Blank {
                front: false,
                back: false,
                sync: false,
                bllp: false,
                end: false,
            },
            pulse: false,
            interleave: false,
            external_te: false,
            ignore_rx_eot: false,
            check_rx: true,
            isolation: false,
            core: Core::V2_4,
            source_paced: false,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// Completed frames since the previous acknowledgment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq {
    /// Video frame.
    pub video: bool,
    /// MDP command frame.
    pub command: bool,
    /// Per-command-stream flags.
    pub streams: u8,
}

pub(crate) const DONE: u32 = 1;
pub(crate) const BTA: u32 = 1 << 20;
pub(crate) const ERR: u32 = 1 << 24;
const VIDEO_DONE: u32 = 1 << 16;
const FRAMES: u32 = 0x1_5500;
const STATUS_BITS: u32 = 0x5000_0000 | ERR | BTA | FRAMES | DONE;
const FORCE: u32 = 0x20_0b3f;
const CLOCKS: u32 = 0x23f;
const ERR_MASK: u32 = 0x10_3000;

fn video(f: Frame) -> [(Reg<u32>, u32); 9] {
    [
        (VIDEO_COMPRESSION, f.compress),
        (VIDEO_MODE_ACTIVE_H, f.horizontal),
        (VIDEO_MODE_ACTIVE_V, f.vertical),
        (VIDEO_MODE_TOTAL, f.total),
        (VIDEO_MODE_HSYNC, f.hsync),
        (VIDEO_MODE_VSYNC, 0),
        (VIDEO_MODE_VSYNC_VPOS, f.vsync),
        (HS_TIMER_CTRL, 0x3fd08),
        (MISR_VIDEO_CTRL, 0x10100),
    ]
}

/// Host, with an optional device-readable embedded command buffer.
pub struct Controller<M, B = HostDma<[u8; 0]>, F = NopHal> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) buffer: B,
    pub(crate) barrier: F,
    pub(crate) state: State,
    pub(crate) enabled: u32,
    pub(crate) line_offset: u16,
    pub(crate) window: Option<CommandWindow>,
    pub(crate) timing_pending: bool,
    pub(crate) batch: crate::io::Batch,
    saved_clocks: Option<u32>,
    commands_off: bool,
    sleep: Option<sleep::Saved>,
    phy: dsi::Dwell,
    phy_asserted: bool,
    frame: Frame,
}
impl<M: Mmio> Controller<M> {
    /// Attach using only the command FIFO.
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        Self::with_dma(regs, cfg, HostDma::new([], BusAddr(0)), NopHal)
    }
}
impl<M: Mmio, B: DmaBuffer, F: Barrier> Controller<M, B, F> {
    /// Attach with DMA for commands larger than the FIFO. Supply a contiguous
    /// 8-byte aligned mapping below 4 GiB. Keep it live until stop completes.
    pub fn with_dma(regs: M, cfg: Config, buffer: B, barrier: F) -> Result<Self> {
        let frame = Frame::new(cfg)?;
        let a = buffer.bus_addr();
        if !buffer.is_empty()
            && (!a.is_aligned(8)
                || a.0
                    .checked_add(buffer.len() as u64)
                    .is_none_or(|v| v > 1u64 << 32))
        {
            return Err(Error::Invalid(Invalid::Address));
        }
        Ok(Self {
            regs,
            cfg,
            buffer,
            barrier,
            state: State::Attached,
            enabled: 0,
            line_offset: 1,
            window: None,
            timing_pending: false,
            batch: crate::io::Batch::EMPTY,
            saved_clocks: None,
            commands_off: false,
            sleep: None,
            phy: dsi::Dwell::default(),
            phy_asserted: false,
            frame,
        })
    }
    /// Return the supplied windows, command mapping and barrier provider.
    /// Stop the engine before unmapping DMA storage.
    pub fn into_parts(self) -> (M, B, F) {
        (self.regs, self.buffer, self.barrier)
    }

    /// Last observed lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Read VERSION while the host register bank has power.
    pub fn version(&self) -> Result<u32> {
        Ok(self.revision()?.version)
    }
    /// Current display settings.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Change the mode after stopping.
    pub fn configure(&mut self, cfg: Config) -> Result<()> {
        if self.state != State::Stopped {
            return Err(Error::Invalid(Invalid::State));
        }
        self.frame = Frame::new(cfg)?;
        self.cfg = cfg;
        Ok(())
    }
    fn clocks(&self, gates: u32) -> Result<()> {
        self.regs.write(CLK_CTRL, gates);
        let actual = read(&self.regs, CLK_CTRL)? & FORCE;
        if actual != gates & FORCE {
            return Err(Error::Device(Fault::Gates(actual)));
        }
        Ok(())
    }
    fn engines(&self, expected: u32) -> Result<()> {
        let actual = read(&self.regs, CTRL)? & 7;
        if actual != expected {
            return Err(Error::Device(Fault::Engines(actual)));
        }
        Ok(())
    }
    // INT_CTRL interleaves W1C events with static enable bits.
    // linux: dsi_ctrl_hw_cmn_enable_status_interrupts.
    fn mask(&mut self, enabled: u32, clear: u32) -> Result<()> {
        self.regs.write(INT_CTRL, enabled | clear);
        let actual = read(&self.regs, INT_CTRL)? & (STATUS_BITS << 1);
        if actual != enabled {
            return Err(Error::Device(Fault::Interrupts(actual)));
        }
        self.enabled = enabled;
        Ok(())
    }
    /// Cancel any bootloader operation or an interrupted command. Put both
    /// engines into reset before returning ownership of the buffer.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.sleep.is_some() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        self.version()?;
        enter(h, &mut self.state, State::Reset);
        self.release_phy(h).await?;
        self.mask(0, STATUS_BITS)?;
        let m = &self.regs;
        let c = read(m, CTRL)?;
        // Keep the pre-reset value across cancellation of the pulse.
        let clocks = *self.saved_clocks.get_or_insert(read(m, CLK_CTRL)?);
        m.write(CTRL, c & !7);
        self.engines(0)?;
        self.commands_off = false;
        self.clocks(clocks | FORCE)?;
        m.write(SOFT_RESET, 1);
        read(m, CTRL)?;
        hw::wait::delay(h, self.cfg.timeouts.reset).await;
        m.write(SOFT_RESET, 0);
        m.write(PHY_SW_RESET, 0);
        m.write(TPG_CTRL, 0);
        // A cancelled FIFO flush can leave this level asserted.
        m.write(TPG_DMA_FIFO_RESET, 0);
        self.timing_pending = false;
        self.batch = crate::io::Batch::EMPTY;
        self.clocks(clocks)?;
        self.saved_clocks = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Pulse PHY reset with PHY clocks off, before PHY configuration.
    pub async fn reset_phy(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Stopped {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Reset);
        let m = &self.regs;
        self.phy_asserted = true;
        self.phy
            .run(h, self.cfg.timeouts.phy, async || {
                m.write(PHY_SW_RESET, 0x100_0001);
                read(m, CTRL).map(|_| ())
            })
            .await?;
        self.release_phy(h).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    // Preserve both dwells through cancellation of reset_phy or stop.
    // linux: dsi_ctrl_hw_cmn_phy_sw_reset.
    async fn release_phy(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        if !self.phy_asserted {
            self.phy.settle(h).await;
            return Ok(());
        }
        let m = &self.regs;
        let asserted = &mut self.phy_asserted;
        self.phy
            .run(h, self.cfg.timeouts.settle, async || {
                m.write(PHY_SW_RESET, 0);
                read(m, CTRL)?;
                *asserted = false;
                Ok(())
            })
            .await
    }
    fn timing(&self) {
        let m = &self.regs;
        let f = self.frame;
        if self.cfg.link.traffic == Traffic::Command {
            m.write(COMMAND_MODE_MDP_CTRL, f.command);
            m.write(COMMAND_MODE_MDP_CTRL2, f.command2);
            m.write(COMMAND_MODE_MDP_DCS_CMD_CTRL, 0x1_3c2c);
            m.write(COMMAND_COMPRESSION, f.compress);
            m.write(COMMAND_COMPRESSION2, f.slice);
            for i in 0..2 {
                m.write(STREAM_CTRL.at(i, 8), f.stream);
                m.write(STREAM_TOTAL.at(i, 8), f.size);
            }
        } else {
            m.write(VIDEO_MODE_CTRL, f.video);
            m.write(VIDEO_MODE_DATA_CTRL, 0);
            m.write(TIMING_DB_MODE, 0);
            self.video_timing(f);
        }
    }

    fn video_timing(&self, f: Frame) {
        let m = &self.regs;
        for (reg, value) in video(f) {
            m.write(reg, value);
        }
        m.write(TIMING_FLUSH, 1);
    }

    /// Preferred video command line relative to the start of VFP. Zero
    /// and offsets outside the porch fall back to the first line.
    pub fn set_schedule_line(&mut self, offset: u16) {
        self.line_offset = offset;
    }

    /// Where commands start in a command-mode stream. Without a window they go
    /// out at once, also between the lines of a frame. The panel says which of
    /// its command sets need one.
    pub fn set_command_window(&mut self, window: Option<CommandWindow>) {
        self.window = window;
    }

    /// True while waiting for a frame to latch new timing.
    pub const fn timing_pending(&self) -> bool {
        self.timing_pending
    }

    /// Arm a seamless vertical front porch change at fixed clock.
    ///
    /// Derive `link` with [Link::with_vfp_refresh]. Coordinate with the
    /// display source. Drain previous frame notifications before calling.
    /// [Self::take_irq] on a fresh video boundary releases the double
    /// buffer and allows commands and another update. Stop on timeout.
    /// linux: dsi_ctrl_async_timing_update, dsi_ctrl_timing_db_update.
    pub fn mode_set(&mut self, h: &impl Barrier, link: Link) -> Result<()> {
        if self.state != State::Streaming || self.cfg.link.traffic == Traffic::Command {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.timing_pending || self.pending_bytes() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let cfg = Config { link, ..self.cfg };
        let frame = Frame::new(cfg)?;
        let old = self.cfg.link;
        let mut equivalent = link;
        equivalent.mode.vsync_start = old.mode.vsync_start;
        equivalent.mode.vsync_end = old.mode.vsync_end;
        equivalent.mode.vtotal = old.mode.vtotal;
        // The active interval and pulse encode the back porch and sync width.
        if equivalent != old
            || frame.vertical != self.frame.vertical
            || frame.vsync != self.frame.vsync
            || link.mode.vsync_start == link.mode.vdisplay
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let m = &self.regs;
        let status = read(m, INT_CTRL)?;
        if status & ERR != 0 {
            return Err(self.fault(status)?);
        }
        if status & FRAMES != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        m.write(TIMING_DB_MODE, 1);
        h.fence(Fence::Full);
        self.video_timing(frame);
        h.fence(Fence::Full);
        // Retire a boundary that raced programming. Waiting for one more
        // scan is safe even if this update latched immediately.
        m.write(INT_CTRL, self.enabled | VIDEO_DONE);
        self.timing_pending = true;
        self.cfg = cfg;
        self.frame = frame;
        read(m, CTRL)?;
        Ok(())
    }
    /// Enable the host for DCS transactions before starting video.
    pub fn start(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Stopped {
            return Err(Error::Invalid(Invalid::State));
        }
        if let Err(e) = self.start_host(self.cfg.link.continuous) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn start_host(&mut self, continuous: bool) -> Result<()> {
        let m = &self.regs;
        let c = self.cfg;
        let link = c.link;
        read(m, CTRL)?;
        for (reg, value, _) in c.host() {
            if c.core == Core::V2_10 && reg == LANE_SWAP_CTRL {
                continue;
            }
            m.write(reg, value);
        }
        if c.isolation {
            m.write(DEBUG_CTRL, 1 << 28);
        }
        self.clocks(CLOCKS)?;
        let ctrl = c.ctrl();
        m.write(CTRL, ctrl);
        if link.traffic == Traffic::Command {
            let timer = match c.core {
                Core::V2_4 => 0x3_fd08,
                Core::V2_10 => 0x4_9c3c,
            };
            m.write(HS_TIMER_CTRL, timer);
        }
        self.timing();
        update(m, LANE_CTRL, 1 << 28, u32::from(continuous) << 28)?;
        m.write(ERR_INT_MASK0, ERR_MASK);
        self.mask(0, STATUS_BITS)?;
        self.saved_clocks = Some(CLOCKS);
        self.clocks(FORCE)?;
        self.regs.write(CTRL, ctrl | 5);
        self.engines(5)?;
        self.clocks(CLOCKS)?;
        self.saved_clocks = None;
        Ok(())
    }
    /// Gate delivery from the display processor. Stop the source first on disable.
    pub fn stream(&mut self, h: &(impl Diag + ?Sized), on: bool) -> Result<()> {
        if self.pending_bytes() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        if !matches!(self.state, State::Running | State::Streaming) {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.cfg.link.traffic != Traffic::Command {
            let commands = u32::from(self.commands_off) << 2;
            update(
                &self.regs,
                CTRL,
                2 | commands,
                commands | (u32::from(on) << 1),
            )?;
            if let Err(e) = self.engines(if on { 7 } else { 5 }) {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
            self.commands_off = false;
            if !on {
                self.regs.write(DMA_SCHEDULE_CTRL, 0);
                if self.timing_pending {
                    self.timing();
                    self.timing_pending = false;
                }
            }
        }
        enter(
            h,
            &mut self.state,
            if on { State::Streaming } else { State::Running },
        );
        Ok(())
    }
    /// Trigger one command frame after staging the MDP source.
    pub fn frame(&mut self) -> Result<()> {
        if self.pending_bytes() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        if self.state != State::Streaming
            || self.cfg.link.traffic != Traffic::Command
            || self.cfg.source_paced
        {
            return Err(Error::Invalid(Invalid::State));
        }
        read(&self.regs, CTRL)?;
        self.regs.write(CMD_MDP_SW_TRIGGER, 1);
        Ok(())
    }
    /// Wait for the data lanes and command FIFO to drain.
    pub async fn drain<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        if self.pending_bytes() != 0 {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let mut mask = 1 << 12;
        for i in 0..self.cfg.link.lanes {
            mask |= 1 << (16 + 4 * i);
        }
        wait::until(h, Wait::Drain, self.cfg.timeouts.drain, || {
            match read(&self.regs, FIFO_STATUS) {
                Ok(v) if v & mask == mask => Some(Ok(())),
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    /// Arm frame and error interrupts. DMA done remains polled.
    pub fn interrupts(&mut self, on: bool) -> Result<()> {
        if !matches!(self.state, State::Running | State::Streaming) {
            return Err(Error::Invalid(Invalid::State));
        }
        read(&self.regs, INT_CTRL)?;
        self.mask(if on { (FRAMES | ERR) << 1 } else { 0 }, 0)
    }
    /// Consume a frame interrupt or report the first latched error. Leave DMA
    /// completions to the packet path. Serialize with packet submission.
    /// Ignore deferred interrupts once the host is no longer active.
    pub fn take_irq(&mut self) -> Result<Option<Irq>> {
        if !matches!(self.state, State::Running | State::Streaming) {
            return Ok(None);
        }
        let s = read(&self.regs, INT_CTRL)?;
        if s & ERR != 0 {
            return Err(self.fault(s)?);
        }
        if s & FRAMES == 0 {
            return Ok(None);
        }
        self.regs.write(INT_CTRL, self.enabled | (s & FRAMES));
        if self.timing_pending && s & VIDEO_DONE != 0 {
            self.regs.write(TIMING_DB_MODE, 0);
            self.timing_pending = false;
        }
        Ok(Some(Irq {
            video: s & VIDEO_DONE != 0,
            command: s & (1 << 8) != 0,
            streams: (((s >> 10) & 1) | ((s >> 11) & 2) | ((s >> 12) & 4)) as u8,
        }))
    }
    pub(crate) fn fault(&self, status: u32) -> Result<Error> {
        let m = &self.regs;
        let mut first = None;
        for (r, mask, kind) in [
            (ACK_ERR_STATUS, 0x193_ffff, Fault::Ack as fn(u32) -> Fault),
            (TIMEOUT_STATUS, 0x111, Fault::Timeout),
            (DLN0_PHY_ERR, 0x11111, Fault::Lane),
            (FIFO_STATUS, 0xcccc_0480, Fault::Fifo),
        ] {
            let v = read(m, r)? & mask;
            if v != 0 {
                m.write(r, v);
                if r.offset == ACK_ERR_STATUS.offset {
                    m.write(r, 0);
                }
                first.get_or_insert(kind(v));
            }
        }
        if read(m, CLK_STATUS)? & (1 << 16) != 0 {
            m.write(CLK_STATUS, 1 << 16);
            first.get_or_insert(Fault::Clock);
        }
        let v = read(m, STATUS)?;
        if v >> 31 != 0 {
            m.write(STATUS, 1 << 31);
        }
        m.write(INT_CTRL, self.enabled | (status & (ERR | DONE | BTA)));
        Ok(Error::Device(first.unwrap_or(Fault::Status(v))))
    }
}
