//! The control path: link reset, controller initialisation, CORB/RIRB
//! bring-up, codec detection and verb execution with Linux's fallback
//! policy, stream coordination (`SSYNC`, `INTCTL`, the position buffer),
//! shutdown.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `azx_first_init` up to the first write (GCAP, stream counts, 64-bit) |
//! | [`Controller::init_chip`] | `azx_init_chip` → `snd_hdac_bus_init_chip` (`reset_link`, `azx_int_clear`, `init_cmd_io`, `azx_int_enable`, `DPLBASE`) |
//! | [`Controller::reset_link`] | `snd_hdac_bus_reset_link` |
//! | [`Controller::stop_chip`] | `snd_hdac_bus_stop_chip` |
//! | [`Controller::probe_codecs`] | `azx_probe_codecs` (`probe_codec`) |
//! | [`Controller::exec_verb`] | `snd_hdac_bus_exec_verb_unlocked` + `azx_send_cmd` / `azx_get_response` / `azx_rirb_get_response` + `codec_exec_verb`'s bus-reset retry |
//! | [`Controller::handle_irq`] | the controller half of `azx_interrupt` |
//! | [`Controller::prepare_stream`], [`start_streams`](Controller::start_streams), [`stop_streams`](Controller::stop_streams) | `azx_pcm_prepare`, `azx_pcm_trigger` with `snd_hdac_stream_sync_trigger` / `snd_hdac_stream_sync` |
//! | [`Controller::shutdown`] | `__azx_shutdown_chip` |
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Hal::sleep`, bounded by [`Timeouts`].

use core::time::Duration;

use pure_hw::wait::{WaitError, wait_bit, wait_field, wait_for};
use pure_hw::{DmaBuffer, Field, Hal, Mmio, PciConfig, PciId, Register, log};

use crate::cmd::{CommandIo, SendError, immediate};
use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::quirks::{
    self, Board, DriverCaps, DriverType, PositionFix, PositionMethod, PositionPolicy,
};
use crate::regs::{
    self, Corbctl, Corbrp, Dplbase, Gcap, Gctl, Intctl, Intsts, Rirbctl, Rirbsts, Rirbwp, SdCtl,
    SdSts, sd,
};
use crate::stream::{
    BdlOptions, Direction, PeriodGeometry, Stream, StreamInfo, StreamLayout, bdl_pos_adj_bytes,
};
use crate::wire::verb::param;
use crate::wire::{StreamFormat, Verb};

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values. A bound `x` is polled every `x_poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `CORBRP.RST` to read set, then `CORBRP` to read zero
    /// (`azx_clear_corbrp`: 1000 × `udelay(1)`).
    pub corb_rp_reset: Duration,
    /// Poll interval for the above (`udelay(1)`).
    pub corb_rp_reset_poll: Duration,
    /// The CORB and RIRB DMA engines to stop (`hdac_wait_for_cmd_dmas`: 100 ms each).
    pub cmd_dma_stop: Duration,
    /// Poll interval for the above (`udelay(10)`).
    pub cmd_dma_stop_poll: Duration,
    /// `GCTL.CRST` to follow a write, entering and leaving reset
    /// (`snd_hdac_bus_enter/exit_link_reset`: 100 ms).
    pub link_reset: Duration,
    /// Poll interval for the above (`usleep_range(500, 1000)`).
    pub link_reset_poll: Duration,
    /// Settle time in reset "for codec PLL ... per spec Rev 0.9 section
    /// 5.5.1" (`usleep_range(500, 1000)`).
    pub pll_settle: Duration,
    /// Time for codecs to initialise after leaving reset ("Brent Chartrand
    /// said to wait >= 540us", `usleep_range(1000, 1200)`).
    pub codec_init: Duration,
    /// A codec response (`snd_hdac_bus_get_response_rirb`: 1000 ms).
    pub response: Duration,
    /// RIRB poll interval in polling mode (`udelay(10)`).
    pub response_poll: Duration,
    /// RIRB poll interval when not polling (`schedule_timeout(msecs_to_jiffies(2))`),
    /// and the "too slow response" interval (`msleep(2)`) after
    /// [`response_fast_window`](Self::response_fast_window) or always with
    /// `needs_damn_long_delay` (NVIDIA).
    pub response_slow_poll: Duration,
    /// How long polling mode polls fast before switching to the slow
    /// interval (`LOOP_COUNT_MAX` = 3000 iterations of `udelay(10)`).
    pub response_fast_window: Duration,
    /// The immediate command interface to become free, then to deliver
    /// (`azx_single_send_cmd`, `azx_single_wait_for_response`: 50 × `udelay(1)`).
    pub immediate: Duration,
    /// Poll interval for the above (`udelay(1)`).
    pub immediate_poll: Duration,
    /// A stream to enter or leave reset (`snd_hdac_stream_reset`: 300 us).
    pub stream_reset: Duration,
    /// Poll interval for the above (3 us).
    pub stream_reset_poll: Duration,
    /// `SD_FIFOSIZE` to become non-zero (`snd_hdac_stream_setup`: 300 us).
    pub fifo_size: Duration,
    /// Poll interval for the above (3 us).
    pub fifo_size_poll: Duration,
    /// Every synchronised stream's FIFO to become ready on start, or `RUN`
    /// to clear on stop (`snd_hdac_stream_sync`: 5000 × `cpu_relax()`,
    /// bounded here at 5 ms).
    pub stream_sync: Duration,
    /// Poll interval for the above (1 us).
    pub stream_sync_poll: Duration,
    /// A node to reach a requested power state (`snd_hdac_sync_power_state`: 500 ms).
    pub power_state: Duration,
    /// Poll interval for the above (`msleep(1)`).
    pub power_state_poll: Duration,
    /// Delay after a codec rejects a power state (`msleep(20)`).
    pub power_state_error_delay: Duration,
    /// Settle after a path power change (`sync_power_state_change`: `msleep(10)`).
    pub path_power_settle: Duration,
    /// De-pop delay before D3 (`hda_set_power_state`: `msleep(100)`).
    pub depop: Duration,
    /// De-pop delay before D3 on EPSS codecs (`msleep(10)`).
    pub depop_epss: Duration,
    /// Delay before reading the RIRB on Creative X-Fi (`AZX_DCAPS_CTX_WORKAROUND`: `udelay(80)`).
    pub ctx_rirb_delay: Duration,
    /// Delay after `SRST` on a running stream (`bus->dma_stop_delay`, zero on PCI).
    pub dma_stop_delay: Duration,
    /// `ML_LCTL.CPA` to follow `SPA` (`intel_ml_lctl_set_power`: 50 × `udelay(10)`).
    pub link_power: Duration,
    /// Poll interval for the above (`udelay(10)`), also the settle after it (`udelay(100)`).
    pub link_power_poll: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        corb_rp_reset: Duration::from_millis(1),
        corb_rp_reset_poll: Duration::from_micros(1),
        cmd_dma_stop: Duration::from_millis(100),
        cmd_dma_stop_poll: Duration::from_micros(10),
        link_reset: Duration::from_millis(100),
        link_reset_poll: Duration::from_micros(500),
        pll_settle: Duration::from_micros(500),
        codec_init: Duration::from_millis(1),
        response: Duration::from_millis(1000),
        response_poll: Duration::from_micros(10),
        response_slow_poll: Duration::from_millis(2),
        response_fast_window: Duration::from_millis(30),
        immediate: Duration::from_micros(50),
        immediate_poll: Duration::from_micros(1),
        stream_reset: Duration::from_micros(300),
        stream_reset_poll: Duration::from_micros(3),
        fifo_size: Duration::from_micros(300),
        fifo_size_poll: Duration::from_micros(3),
        stream_sync: Duration::from_millis(5),
        stream_sync_poll: Duration::from_micros(1),
        power_state: Duration::from_millis(500),
        power_state_poll: Duration::from_millis(1),
        power_state_error_delay: Duration::from_millis(20),
        path_power_settle: Duration::from_millis(10),
        depop: Duration::from_millis(100),
        depop_epss: Duration::from_millis(10),
        ctx_rirb_delay: Duration::from_micros(80),
        dma_stop_delay: Duration::ZERO,
        link_power: Duration::from_micros(500),
        link_power_poll: Duration::from_micros(10),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Caller-supplied configuration: Linux's module parameters and the
/// decisions `azx_create` / `azx_bus_init` / `azx_first_init` take from
/// the PCI id.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The PCI identity.
    pub pci_id: PciId,
    /// The `azx_ids` row: driver type and `AZX_DCAPS_*` flags.
    pub board: Board,
    /// PCI subsystem id, for the subsystem-keyed quirk lists.
    pub subsystem: Option<PciId>,
    /// `position_fix` module parameter; `None` is `-1` (decide from the chip).
    pub position_fix: Option<PositionFix>,
    /// `bdl_pos_adj` module parameter in frames; `None` is the chip default.
    pub bdl_pos_adj: Option<u32>,
    /// `single_cmd` module parameter: `None` (`-1`) allows the fallback to
    /// single-command mode after a response timeout, `Some(true)` uses it
    /// from the start, `Some(false)` never.
    pub single_cmd: Option<bool>,
    /// Start in polling mode (`bus->polling_mode`); Linux sets it for
    /// Glenfly, Loongson and Zhaoxin HDMI, and switches to it after the
    /// first response timeout.
    pub polling_mode: bool,
    /// Snooping enabled (`azx_snoop`): off sets `SD_CTL.TP` on every
    /// stream. Linux's default is on everywhere but x86 with `SNOOP_OFF`.
    pub snoop: bool,
    /// `align_buffer_size` module parameter; `None` derives from `NO_ALIGN_BUFSIZE`.
    pub align_buffer_size: Option<bool>,
    /// `probe_mask` module parameter; `None` is `-1` (subsystem list, else all).
    pub codec_probe_mask: Option<u16>,
    /// `bus->allow_bus_reset`: reset the bus once on a fatal communication
    /// error before switching to single-command mode (codec drivers set
    /// it; off by default).
    pub allow_bus_reset: bool,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a PCI function: the `azx_ids` row (`None` if
    /// `snd-hda-intel` would not bind this id), no module parameters,
    /// `Timeouts::LINUX`.
    #[must_use]
    pub fn for_pci(pci_id: PciId) -> Option<Self> {
        quirks::board_for(pci_id).map(|board| Self::for_board(pci_id, board))
    }

    /// [`for_pci`](Self::for_pci) with the id and subsystem id read from
    /// configuration space, so the subsystem-keyed lists (`probe_mask`,
    /// `position_fix`) apply; `None` also when the pair is on
    /// `driver_denylist` (`azx_probe`: "Skipping the device on the
    /// denylist").
    #[must_use]
    pub fn for_pci_config<C: PciConfig + ?Sized>(cfg: &C) -> Option<Self> {
        let pci_id = PciId::read_from(cfg);
        let subsystem = PciId::read_subsystem_from(cfg);
        if quirks::is_denylisted(pci_id, subsystem) {
            return None;
        }
        let mut c = Self::for_pci(pci_id)?;
        c.subsystem = Some(subsystem);
        Some(c)
    }

    /// A configuration for an explicit board row.
    #[must_use]
    pub const fn for_board(pci_id: PciId, board: Board) -> Self {
        let polling_mode = matches!(
            board.driver,
            DriverType::GfHdmi | DriverType::Loongson | DriverType::ZhaoxinHdmi
        );
        Self {
            pci_id,
            board,
            subsystem: None,
            position_fix: None,
            bdl_pos_adj: None,
            single_cmd: None,
            polling_mode,
            snoop: !board.caps.contains(DriverCaps::SNOOP_OFF),
            align_buffer_size: None,
            codec_probe_mask: None,
            allow_bus_reset: false,
            timeouts: Timeouts::LINUX,
        }
    }

    /// `check_position_fix` for this configuration.
    #[must_use]
    pub fn position_fix(&self) -> PositionFix {
        quirks::check_position_fix(self.board, self.subsystem, self.position_fix)
    }
    /// `assign_position_fix` for this configuration.
    #[must_use]
    pub fn position_policy(&self) -> PositionPolicy {
        PositionPolicy::assign(self.position_fix(), self.board.caps)
    }
    /// The BDL position adjustment in frames (`chip->bdl_pos_adj`).
    #[must_use]
    pub const fn bdl_pos_adj_frames(&self) -> u32 {
        match self.bdl_pos_adj {
            Some(v) => v,
            None => quirks::default_bdl_pos_adj(self.pci_id, self.board.driver),
        }
    }
    /// `azx_bus_init`: `bus->corbrp_self_clear`.
    #[must_use]
    pub const fn corbrp_self_clear(&self) -> bool {
        self.board.caps.contains(DriverCaps::CORBRP_SELF_CLEAR)
    }
    /// `azx_bus_init`: `bus->align_bdle_4k`.
    #[must_use]
    pub const fn align_bdle_4k(&self) -> bool {
        self.board.caps.contains(DriverCaps::BDLE_4K_BOUNDARY)
    }
    /// `azx_bus_init`: `bus->use_pio_for_commands`.
    #[must_use]
    pub const fn use_pio_for_commands(&self) -> bool {
        self.board.caps.contains(DriverCaps::PIO_COMMANDS)
    }
    /// `azx_create`: "Enable delay in RIRB handling" on NVIDIA.
    #[must_use]
    pub const fn needs_damn_long_delay(&self) -> bool {
        matches!(self.board.driver, DriverType::Nvidia)
    }
    /// `azx_first_init`: `bus->access_sdnctl_in_dword` (Loongson, Hygon 18h M05h).
    #[must_use]
    pub const fn access_sdnctl_in_dword(&self) -> bool {
        matches!(self.board.driver, DriverType::Loongson)
            || (matches!(self.board.driver, DriverType::Hygon) && self.pci_id.device == 0x14a9)
    }
    /// `azx_first_init`: `bus->not_use_interrupts` (Loongson: no RIRB IRQ).
    #[must_use]
    pub const fn not_use_interrupts(&self) -> bool {
        matches!(self.board.driver, DriverType::Loongson)
    }
    /// The 128-byte buffer size alignment (`chip->align_buffer_size`).
    #[must_use]
    pub const fn align_buffer_size(&self) -> bool {
        match self.align_buffer_size {
            Some(v) => v,
            None => !self.board.caps.contains(DriverCaps::NO_ALIGN_BUFSIZE),
        }
    }
    /// `check_probe_mask`: the codec probe mask (bits 0..7), `None` for all.
    #[must_use]
    pub fn codec_probe_mask(&self) -> Option<u16> {
        if let Some(m) = self.codec_probe_mask {
            return Some(m);
        }
        self.subsystem.and_then(quirks::probe_mask_quirk)
    }
    /// The `SSYNC` register for this chip (`AZX_DCAPS_OLD_SSYNC`).
    #[must_use]
    pub const fn ssync_reg(&self) -> pure_hw::Reg<u32> {
        if self.board.caps.contains(DriverCaps::OLD_SSYNC) {
            regs::OLD_SSYNC
        } else {
            regs::SSYNC
        }
    }
}

/// How verbs reach the codecs (`chip->single_cmd` / `bus->use_pio_for_commands`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmdMode {
    /// Through the CORB and RIRB.
    Corb,
    /// Through the immediate command interface (`single_cmd`).
    Single,
}

/// What [`Controller::handle_irq`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrqStatus {
    /// `INTSTS` was zero: not this device's interrupt (shared line).
    NotOurs,
    /// `INTSTS` read all ones: the controller is gone.
    Gone,
    /// Something to do.
    Handled {
        /// Streams whose `INTSTS` bit was set; the owner of each should
        /// call [`Stream::ack_irq`].
        streams: u32,
        /// `RIRBSTS` reported responses (they have been consumed into the
        /// command I/O; unsolicited ones are in [`Controller::take_unsol`]).
        rirb: bool,
        /// `RIRBSTS` reported an overrun (`RIRBOIS`).
        rirb_overrun: bool,
        /// `STATESTS` changed (a codec appeared or woke); the mask.
        statests: u16,
    },
}

/// The HD Audio controller: registers, the command rings, the position
/// buffer and the bring-up state.
///
/// See the [crate docs](crate) for the ownership and concurrency contract.
pub struct Controller<H: Hal> {
    regs: H::Mmio,
    cfg: Config,
    gcap: Gcap,
    version: (u8, u8),
    layout: StreamLayout,
    dma64: bool,
    cmd: CommandIo<H::Dma>,
    posbuf: Option<H::Dma>,
    position: PositionPolicy,
    codec_mask: u16,
    chip_init: bool,
    mode: CmdMode,
    polling: bool,
    probing: bool,
    response_reset: bool,
    in_reset: bool,
    posbuf_enabled: bool,
}

impl<H: Hal> Controller<H> {
    /// Attach: read `GCAP`, `VMIN`/`VMAJ`, derive the stream layout and
    /// 64-bit capability (`azx_first_init` before its first write),
    /// validate the ring page (`rb`, one 4 KiB page, 128-byte aligned) and
    /// the position buffer (`posbuf`, 8 bytes per stream, 128-byte
    /// aligned; `None` forces `LPIB` positions). Writes nothing.
    pub fn new(regs: H::Mmio, rb: H::Dma, posbuf: Option<H::Dma>, cfg: Config) -> Result<Self> {
        let gcap: Gcap = regs.read(regs::GCAP);
        if gcap.is_all_ones() {
            return Err(Error::ControllerGone);
        }
        let vmin: u8 = regs.read(regs::VMIN);
        let vmaj: u8 = regs.read(regs::VMAJ);
        let mut capture = gcap.get(Gcap::ISS) as u8;
        let mut playback = gcap.get(Gcap::OSS) as u8;
        if capture == 0 && playback == 0 {
            // "gcap didn't give any info, switching to old method"
            let (p, c) = quirks::fallback_streams(cfg.board.driver);
            playback = p;
            capture = c;
        }
        if capture == 0 && playback == 0 {
            return Err(Unsupported::NoStreams.into());
        }
        let mut separate_tags = cfg.board.caps.contains(DriverCaps::SEPARATE_STREAM_TAG);
        if u16::from(capture) + u16::from(playback) > 15 && !separate_tags {
            // "number of I/O streams is %d, forcing separate stream tags"
            separate_tags = true;
        }
        let layout = StreamLayout {
            capture_streams: capture,
            playback_streams: playback,
            bidir_streams: gcap.get(Gcap::BSS) as u8,
            separate_tags,
        };
        // "disable 64bit DMA address on some devices"
        let dma64 = gcap.is_set(Gcap::OK64) && !cfg.board.caps.contains(DriverCaps::NO_64BIT);
        let cmd = CommandIo::new(rb)?;
        let mut position = cfg.position_policy();
        if let Some(pb) = &posbuf {
            let need = usize::from(layout.num_streams()) * 8;
            if pb.len() < need {
                return Err(Invalid::BufferTooSmall {
                    need,
                    have: pb.len(),
                }
                .into());
            }
            if !pb.bus_addr().is_aligned(128) {
                return Err(Invalid::BufferMisaligned { align: 128 }.into());
            }
        } else {
            position = PositionPolicy {
                method: [PositionMethod::Lpib; 2],
                delay: [quirks::DelayMethod::None; 2],
            };
        }
        let mode = if cfg.single_cmd == Some(true) || cfg.use_pio_for_commands() {
            CmdMode::Single
        } else {
            CmdMode::Corb
        };
        Ok(Self {
            regs,
            cfg,
            gcap,
            version: (vmaj, vmin),
            layout,
            dma64,
            cmd,
            posbuf,
            position,
            codec_mask: 0,
            chip_init: false,
            mode,
            polling: cfg.polling_mode,
            probing: false,
            response_reset: false,
            in_reset: false,
            posbuf_enabled: false,
        })
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /// The configuration.
    #[inline]
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The capability flags in effect.
    #[inline]
    #[must_use]
    pub const fn quirks(&self) -> DriverCaps {
        self.cfg.board.caps
    }
    /// The wait bounds in use.
    #[inline]
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The register region (BAR0).
    #[inline]
    #[must_use]
    pub const fn mmio(&self) -> &H::Mmio {
        &self.regs
    }
    /// `GCAP` as read at attach.
    #[inline]
    #[must_use]
    pub const fn gcap(&self) -> Gcap {
        self.gcap
    }
    /// `(VMAJ, VMIN)`.
    #[inline]
    #[must_use]
    pub const fn version(&self) -> (u8, u8) {
        self.version
    }
    /// The stream layout.
    #[inline]
    #[must_use]
    pub const fn stream_layout(&self) -> &StreamLayout {
        &self.layout
    }
    /// 64-bit DMA addresses allowed.
    #[inline]
    #[must_use]
    pub const fn dma64(&self) -> bool {
        self.dma64
    }
    /// Codecs detected by the last link reset (`STATESTS`), one bit per address.
    #[inline]
    #[must_use]
    pub const fn codec_mask(&self) -> u16 {
        self.codec_mask
    }
    /// Has `init_chip` completed since the last `stop_chip`?
    #[inline]
    #[must_use]
    pub const fn is_chip_init(&self) -> bool {
        self.chip_init
    }
    /// Current command mode.
    #[inline]
    #[must_use]
    pub const fn cmd_mode(&self) -> CmdMode {
        self.mode
    }
    /// In polling mode (fast RIRB polls)?
    #[inline]
    #[must_use]
    pub const fn polling_mode(&self) -> bool {
        self.polling
    }
    /// The position policy per direction.
    #[inline]
    #[must_use]
    pub const fn position_policy(&self) -> &PositionPolicy {
        &self.position
    }
    /// The command rings.
    #[inline]
    pub fn command_io(&mut self) -> &mut CommandIo<H::Dma> {
        &mut self.cmd
    }
    /// The position buffer, if any.
    #[inline]
    pub fn posbuf(&self) -> Option<&H::Dma> {
        self.posbuf.as_ref()
    }
    /// The position buffer, mutably.
    #[inline]
    pub fn posbuf_mut(&mut self) -> Option<&mut H::Dma> {
        self.posbuf.as_mut()
    }
    /// Does the controller program the position buffer (`bus->use_posbuf`)?
    #[inline]
    #[must_use]
    pub const fn uses_posbuf(&self) -> bool {
        self.posbuf.is_some() && self.position.uses_posbuf()
    }
    /// `WALLCLK`.
    #[inline]
    #[must_use]
    pub fn wallclk(&self) -> u32 {
        self.regs.read(regs::WALLCLK)
    }
    /// `INTSTS`.
    #[inline]
    #[must_use]
    pub fn intsts(&self) -> Intsts {
        self.regs.read(regs::INTSTS)
    }
    /// `STATESTS`.
    #[inline]
    #[must_use]
    pub fn statests(&self) -> u16 {
        self.regs.read(regs::STATESTS)
    }
    /// Take the oldest unsolicited response.
    #[inline]
    pub fn take_unsol(&mut self) -> Option<crate::wire::Response> {
        self.cmd.unsol().pop()
    }

    // ------------------------------------------------------------------
    // PCI configuration space
    // ------------------------------------------------------------------

    /// `azx_init_pci`: the probe-time configuration-space writes, before
    /// [`init_chip`](Self::init_chip). Clears bits 0-2 of `TCSEL` ("TCSEL
    /// == Traffic Class Select Register, which sets PCI express QOS.
    /// Ensuring these bits are 0 clears playback static on some HD Audio
    /// codecs") unless `NO_TCSEL`; then, by the board's snoop type, sets
    /// the ATI SB snoop byte to [`Config::snoop`], sets NVIDIA's three
    /// coherence bytes, or programs the SCH/PCH `DEVC.NOSNOOP` bit to
    /// `!snoop` (writing only when it differs). Touches configuration space
    /// only. Returns whether snooping ends up enabled where that is
    /// readable (Linux logs "SCH snoop: Enabled/Disabled"); `None` for the
    /// other snoop types.
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) -> Option<bool> {
        // update_pci_byte(pci, reg, mask, val)
        let update_byte = |reg: u16, mask: u8, val: u8| {
            let data = pci.read8(reg);
            pci.write8(reg, (data & !mask) | val);
        };
        let caps = self.cfg.board.caps;
        if !caps.contains(DriverCaps::NO_TCSEL) {
            update_byte(regs::PCIREG_TCSEL, regs::PCIREG_TCSEL_MASK, 0);
        }
        let snoop = self.cfg.snoop;
        match caps.snoop_type() {
            quirks::SnoopType::None => None,
            quirks::SnoopType::Ati => {
                update_byte(
                    regs::ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR,
                    regs::ATI_SB450_HDAUDIO_SNOOP_MASK,
                    if snoop {
                        regs::ATI_SB450_HDAUDIO_ENABLE_SNOOP
                    } else {
                        0
                    },
                );
                None
            }
            quirks::SnoopType::Nvidia => {
                update_byte(
                    regs::NVIDIA_HDA_TRANSREG_ADDR,
                    0x0f,
                    regs::NVIDIA_HDA_ENABLE_COHBITS,
                );
                update_byte(
                    regs::NVIDIA_HDA_ISTRM_COH,
                    0x01,
                    regs::NVIDIA_HDA_ENABLE_COHBIT,
                );
                update_byte(
                    regs::NVIDIA_HDA_OSTRM_COH,
                    0x01,
                    regs::NVIDIA_HDA_ENABLE_COHBIT,
                );
                None
            }
            quirks::SnoopType::Sch => {
                let mut devc = pci.read16(regs::INTEL_SCH_HDA_DEVC);
                let nosnoop = devc & regs::INTEL_SCH_HDA_DEVC_NOSNOOP != 0;
                if nosnoop == snoop {
                    devc &= !regs::INTEL_SCH_HDA_DEVC_NOSNOOP;
                    if !snoop {
                        devc |= regs::INTEL_SCH_HDA_DEVC_NOSNOOP;
                    }
                    pci.write16(regs::INTEL_SCH_HDA_DEVC, devc);
                    devc = pci.read16(regs::INTEL_SCH_HDA_DEVC);
                }
                Some(devc & regs::INTEL_SCH_HDA_DEVC_NOSNOOP == 0)
            }
        }
    }

    // ------------------------------------------------------------------
    // Link reset / chip init / stop
    // ------------------------------------------------------------------

    /// `snd_hdac_bus_enter_link_reset`: clear `CRST`, wait for it to read 0.
    pub async fn enter_link_reset(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        self.regs.modify(regs::GCTL, |g| g.without(Gctl::RESET));
        match wait_bit(
            hal,
            &self.regs,
            regs::GCTL_B,
            Field::bit(0),
            false,
            t.link_reset,
            t.link_reset_poll,
        )
        .await
        {
            Ok(_) => Ok(()),
            Err(WaitError::Gone) => Err(Error::ControllerGone),
            Err(WaitError::Timeout(to)) => {
                // Linux only logs nothing here and carries on; the caller
                // learns from `reset_link`'s GCTL check. We report it.
                Err(Error::timed_out(Wait::LinkResetEnter, to))
            }
        }
    }

    /// `snd_hdac_bus_exit_link_reset`: set `CRST`, wait for `GCTL` to read
    /// non-zero.
    pub async fn exit_link_reset(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        if self.cfg.access_sdnctl_in_dword() {
            self.regs.modify(regs::GCTL, |g| g.with(Gctl::RESET, 1));
        } else {
            self.regs.modify(regs::GCTL_B, |g| g | 1);
        }
        let r = wait_for(hal, t.link_reset, t.link_reset_poll, || {
            let g: u8 = self.regs.read(regs::GCTL_B);
            if g == u8::MAX {
                Some(Err(Error::ControllerGone))
            } else {
                (g != 0).then_some(Ok(()))
            }
        })
        .await;
        match r {
            Ok(r) => r,
            Err(to) => Err(Error::timed_out(Wait::LinkResetExit, to)),
        }
    }

    /// `snd_hdac_bus_reset_link(bus, full_reset)`: with `full_reset`, clear
    /// `STATESTS` if the link is up, enter reset, settle, leave reset, wait
    /// for codecs; then check `GCTL` is non-zero and record the codecs
    /// `STATESTS` reports (only if none are known yet, as Linux does).
    pub async fn reset_link(&mut self, hal: &H, full_reset: bool) -> Result<()> {
        let t = self.cfg.timeouts;
        if full_reset {
            // "clear STATESTS if not in reset"
            let g: Gctl = self.regs.read(regs::GCTL);
            if g.is_all_ones() {
                return Err(Error::ControllerGone);
            }
            if g.is_set(Gctl::RESET) {
                self.regs.write(regs::STATESTS, regs::STATESTS_INT_MASK);
            }
            // Linux ignores the enter-reset timeout and goes on to the GCTL check.
            match self.enter_link_reset(hal).await {
                Ok(()) | Err(Error::Timeout { .. }) => {}
                Err(e) => return Err(e),
            }
            hal.sleep(t.pll_settle).await;
            match self.exit_link_reset(hal).await {
                Ok(()) | Err(Error::Timeout { .. }) => {}
                Err(e) => return Err(e),
            }
            hal.sleep(t.codec_init).await;
        }
        // "check to see if controller is ready"
        let g: u8 = self.regs.read(regs::GCTL_B);
        if g == u8::MAX {
            return Err(Error::ControllerGone);
        }
        if g == 0 {
            log!(hal, Debug, "hda: controller not ready!");
            return Err(Error::NotReady);
        }
        // "detect codecs"
        if self.codec_mask == 0 {
            self.codec_mask = self.regs.read(regs::STATESTS) & regs::STATESTS_INT_MASK;
            log!(hal, Debug, "hda: codec_mask = {:#x}", self.codec_mask);
        }
        Ok(())
    }

    /// `azx_int_clear`: clear every stream's status, `STATESTS`,
    /// `RIRBSTS`, `INTSTS`.
    fn int_clear(&self) {
        for i in 0..self.layout.num_streams() {
            let w = pure_hw::Window::new(&self.regs, regs::sd_base(i));
            w.write(sd::STS, SdSts(regs::SD_INT_MASK));
        }
        self.regs.write(regs::STATESTS, regs::STATESTS_INT_MASK);
        self.regs.write(regs::RIRBSTS, Rirbsts(regs::RIRB_INT_MASK));
        self.regs.write(
            regs::INTSTS,
            Intctl(regs::INT_CTRL_EN | regs::INT_ALL_STREAM),
        );
    }

    /// `azx_int_enable`: controller and global interrupt enables.
    fn int_enable(&self) {
        self.regs.modify(regs::INTCTL, |v| {
            v.with(Intctl::CIE, 1).with(Intctl::GIE, 1)
        });
    }

    /// `azx_int_disable`: clear every stream's interrupt enables, then
    /// every bit of `INTCTL`. Assumes the streams are stopped (Linux
    /// `snd_hdac_stop_streams_and_chip`).
    fn int_disable(&self) {
        for i in 0..self.layout.num_streams() {
            let w = pure_hw::Window::new(&self.regs, regs::sd_base(i));
            if self.cfg.access_sdnctl_in_dword() {
                w.modify(sd::CTL, |v| SdCtl(v.0 & !u32::from(regs::SD_INT_MASK)));
            } else {
                w.modify(sd::CTL_B, |v| v & !regs::SD_INT_MASK);
            }
        }
        self.regs.write(regs::INTCTL, Intctl(0));
    }

    /// `azx_clear_corbrp`: wait for `CORBRP.RST` to read set, write 0, wait
    /// for `CORBRP` to read 0. Both timeouts are logged, not fatal.
    async fn clear_corbrp(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        match wait_bit(
            hal,
            &self.regs,
            regs::CORBRP,
            Corbrp::RST,
            true,
            t.corb_rp_reset,
            t.corb_rp_reset_poll,
        )
        .await
        {
            Ok(_) => {}
            Err(WaitError::Gone) => return Err(Error::ControllerGone),
            Err(WaitError::Timeout(_)) => {
                let rp: Corbrp = self.regs.read(regs::CORBRP);
                log!(hal, Error, "hda: CORB reset timeout#1, CORBRP = {}", rp.0);
            }
        }
        self.regs.write(regs::CORBRP, Corbrp(0));
        match wait_field(
            hal,
            &self.regs,
            regs::CORBRP,
            Field::new(0, 16),
            0,
            t.corb_rp_reset,
            t.corb_rp_reset_poll,
        )
        .await
        {
            Ok(_) => {}
            Err(WaitError::Gone) => return Err(Error::ControllerGone),
            Err(WaitError::Timeout(_)) => {
                let rp: Corbrp = self.regs.read(regs::CORBRP);
                log!(hal, Error, "hda: CORB reset timeout#2, CORBRP = {}", rp.0);
            }
        }
        Ok(())
    }

    /// `snd_hdac_bus_init_cmd_io`: program the CORB and RIRB bases, sizes
    /// (256), reset both pointers (with the `CORBRP` reset dance unless the
    /// chip clears it itself), `RINTCNT = 1`, enable both DMA engines (the
    /// RIRB with its interrupt unless `not_use_interrupts`), accept
    /// unsolicited responses. In single-command mode the CORB DMA is left
    /// off (`use_pio_for_commands`).
    pub async fn init_cmd_io(&mut self, hal: &H) -> Result<()> {
        self.cmd.reset();
        let corb = self.cmd.corb_bus_addr().0;
        self.regs.write(regs::CORBLBASE, corb as u32);
        self.regs.write(regs::CORBUBASE, (corb >> 32) as u32);
        self.regs
            .write(regs::CORBSIZE, regs::RingSize(regs::RING_SIZE_256));
        self.regs.write(regs::CORBWP, regs::Corbwp(0));
        self.regs
            .write(regs::CORBRP, Corbrp(0).with(Corbrp::RST, 1));
        if !self.cfg.corbrp_self_clear() {
            self.clear_corbrp(hal).await?;
        }
        if self.mode == CmdMode::Corb {
            self.regs
                .write(regs::CORBCTL, Corbctl(0).with(Corbctl::RUN, 1));
        }
        let rirb = self.cmd.rirb_bus_addr().0;
        self.regs.write(regs::RIRBLBASE, rirb as u32);
        self.regs.write(regs::RIRBUBASE, (rirb >> 32) as u32);
        self.regs
            .write(regs::RIRBSIZE, regs::RingSize(regs::RING_SIZE_256));
        self.regs
            .write(regs::RIRBWP, Rirbwp(0).with(Rirbwp::RST, 1));
        // "set N=1, get RIRB response interrupt for new entry"
        self.regs.write(regs::RINTCNT, 1);
        let mut ctl = Rirbctl(0).with(Rirbctl::DMA_EN, 1);
        if !self.cfg.not_use_interrupts() {
            ctl = ctl.with(Rirbctl::IRQ_EN, 1);
        }
        self.regs.write(regs::RIRBCTL, ctl);
        // "Accept unsolicited responses"
        self.regs.modify(regs::GCTL, |g| g.with(Gctl::UNSOL, 1));
        Ok(())
    }

    /// `snd_hdac_bus_stop_cmd_io`: disable both DMA engines, wait for them
    /// to stop (100 ms each, logged), stop accepting unsolicited responses.
    pub async fn stop_cmd_io(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        self.regs.write(regs::RIRBCTL, Rirbctl(0));
        self.regs.write(regs::CORBCTL, Corbctl(0));
        match wait_bit(
            hal,
            &self.regs,
            regs::RIRBCTL,
            Rirbctl::DMA_EN,
            false,
            t.cmd_dma_stop,
            t.cmd_dma_stop_poll,
        )
        .await
        {
            Ok(_) | Err(WaitError::Timeout(_)) => {}
            Err(WaitError::Gone) => return Err(Error::ControllerGone),
        }
        match wait_bit(
            hal,
            &self.regs,
            regs::CORBCTL,
            Corbctl::RUN,
            false,
            t.cmd_dma_stop,
            t.cmd_dma_stop_poll,
        )
        .await
        {
            Ok(_) | Err(WaitError::Timeout(_)) => {}
            Err(WaitError::Gone) => return Err(Error::ControllerGone),
        }
        self.regs.modify(regs::GCTL, |g| g.without(Gctl::UNSOL));
        Ok(())
    }

    /// `azx_init_chip(chip, full_reset)` = `snd_hdac_bus_init_chip`: reset
    /// the link, clear interrupts, set up the command rings, enable
    /// interrupts, program the position buffer base (without the enable
    /// bit; `setup_stream` sets it), and on Creative X-Fi "correct RINTCNT"
    /// to 0xc0. No-op if already initialised. A controller that detects
    /// no codecs still initialises (Linux: "keep running the rest for the
    /// runtime PM"); read [`codec_mask`](Self::codec_mask) afterwards.
    pub async fn init_chip(&mut self, hal: &H, full_reset: bool) -> Result<()> {
        if self.chip_init {
            return Ok(());
        }
        self.reset_link(hal, full_reset).await?;
        self.int_clear();
        self.init_cmd_io(hal).await?;
        self.int_enable();
        if let Some(pb) = &self.posbuf
            && self.position.uses_posbuf()
        {
            let addr = pb.bus_addr().0;
            self.regs
                .write(regs::DPLBASE, Dplbase::for_addr(addr as u32, false));
            self.regs.write(regs::DPUBASE, (addr >> 32) as u32);
        }
        self.posbuf_enabled = false;
        if self.cfg.board.caps.contains(DriverCaps::CTX_WORKAROUND) {
            self.regs.write(regs::RINTCNT, 0xc0);
        }
        self.chip_init = true;
        log!(
            hal,
            Info,
            "hda: chip initialised (v{}.{}, {} in / {} out streams, 64-bit {}, codecs {:#x}, {:?})",
            self.version.0,
            self.version.1,
            self.layout.capture_streams,
            self.layout.playback_streams,
            self.dma64,
            self.codec_mask,
            self.cfg.board.caps
        );
        Ok(())
    }

    /// `snd_hdac_bus_stop_chip`: disable and clear interrupts, stop the
    /// command rings, clear the position buffer base. No-op if not
    /// initialised. Streams should be stopped first.
    pub async fn stop_chip(&mut self, hal: &H) -> Result<()> {
        if !self.chip_init {
            return Ok(());
        }
        self.int_disable();
        self.int_clear();
        let r = self.stop_cmd_io(hal).await;
        if self.posbuf.is_some() {
            self.regs.write(regs::DPLBASE, Dplbase(0));
            self.regs.write(regs::DPUBASE, 0);
        }
        self.posbuf_enabled = false;
        self.chip_init = false;
        r
    }

    /// `__azx_shutdown_chip`: stop the chip and put the link in reset.
    pub async fn shutdown(&mut self, hal: &H) -> Result<()> {
        self.stop_chip(hal).await?;
        self.enter_link_reset(hal).await
    }

    /// `snd_hda_bus_reset`: stop and re-initialise the chip with a full
    /// link reset. The codecs' state is lost; the caller re-initialises
    /// them (`snd_hda_bus_reset_codecs`).
    pub async fn bus_reset(&mut self, hal: &H) -> Result<()> {
        self.in_reset = true;
        let r = async {
            self.stop_chip(hal).await?;
            self.codec_mask = 0;
            self.init_chip(hal, true).await
        }
        .await;
        self.in_reset = false;
        r
    }

    // ------------------------------------------------------------------
    // Codec probing and verbs
    // ------------------------------------------------------------------

    /// `azx_probe_codecs`: for each codec address in the mask (up to
    /// `azx_max_codecs` slots, filtered by the probe mask), read the vendor
    /// id; a codec that does not answer is dropped from the mask and the
    /// chip is reset ("accessing to a non-existing codec often screws up
    /// the controller chip"). Returns the surviving mask; `NoCodecs` if
    /// none.
    pub async fn probe_codecs(&mut self, hal: &H) -> Result<u16> {
        let max_slots = quirks::max_codecs(self.cfg.board.driver);
        let probe_mask = self.cfg.codec_probe_mask();
        if let Some(m) = probe_mask
            && m & quirks::FORCE_CODEC_MASK != 0
        {
            self.codec_mask = m & 0xff;
            log!(
                hal,
                Info,
                "hda: codec_mask forced to {:#x}",
                self.codec_mask
            );
        }
        let allowed = probe_mask.map_or(0xffff, |m| m & 0xff);
        for c in 0..max_slots {
            if self.codec_mask & (1 << c) & allowed == 0 {
                continue;
            }
            self.probing = true;
            let verb = Verb::get_parameter(c, 0, param::VENDOR_ID)?;
            let r = self.exec_verb(hal, verb).await;
            self.probing = false;
            match r {
                Ok(v) if v != u32::MAX => {
                    log!(hal, Debug, "hda: codec #{} probed OK", c);
                }
                Ok(_) | Err(Error::NoResponse { .. } | Error::Timeout { .. }) => {
                    // "Some BIOSen give you wrong codec addresses that don't exist"
                    log!(hal, Warn, "hda: Codec #{} probe error; disabling it...", c);
                    self.codec_mask &= !(1 << c);
                    if self.codec_mask == 0 {
                        break;
                    }
                    self.stop_chip(hal).await?;
                    self.init_chip(hal, true).await?;
                }
                Err(e) => return Err(e),
            }
        }
        if self.codec_mask & allowed == 0 {
            log!(hal, Error, "hda: no codecs initialized");
            return Err(Error::NoCodecs);
        }
        Ok(self.codec_mask & allowed)
    }

    /// Poll the RIRB once: acknowledge `RIRBSTS` (as `azx_interrupt` does
    /// before `snd_hdac_bus_update_rirb`, so the controller keeps producing
    /// after `RINTCNT` responses) and consume new entries. `false` if the
    /// controller is gone.
    fn poll_rirb(&mut self, hal: &H) -> bool {
        let sts: Rirbsts = self.regs.read(regs::RIRBSTS);
        if sts.0 == u8::MAX {
            return false;
        }
        if sts.0 & regs::RIRB_INT_MASK != 0 {
            self.regs.write(regs::RIRBSTS, Rirbsts(regs::RIRB_INT_MASK));
        }
        self.cmd.update_rirb(hal, &self.regs).is_some()
    }

    /// `snd_hdac_bus_get_response_rirb`: poll until codec `cad` has no
    /// verb outstanding, fast (10 us) in polling mode for the first 30 ms
    /// then every 2 ms ("too slow response"), every 2 ms otherwise, for
    /// at most one second.
    async fn get_response_rirb(&mut self, hal: &H, cad: u8) -> Result<u32> {
        let t = self.cfg.timeouts;
        let slow = !self.polling || self.cfg.needs_damn_long_delay();
        let deadline = hal.now() + t.response;
        let fast_until = hal.now() + t.response_fast_window;
        let mut warned = false;
        loop {
            if !self.poll_rirb(hal) {
                return Err(Error::ControllerGone);
            }
            if let Some(r) = self.cmd.response(cad) {
                return Ok(r);
            }
            let now = hal.now();
            if now >= deadline {
                return Err(Error::timed_out(
                    Wait::Response { cad },
                    pure_hw::Timeout { after: t.response },
                ));
            }
            let interval = if slow || now >= fast_until {
                if !slow && !warned {
                    log!(
                        hal,
                        Debug,
                        "hda: too slow response, last cmd={:#010x}",
                        self.cmd.last_cmd(cad)
                    );
                    warned = true;
                }
                t.response_slow_poll
            } else {
                t.response_poll
            };
            hal.sleep(interval).await;
        }
    }

    /// `azx_rirb_get_response`: the RIRB wait with Linux's escalation. On
    /// a timeout: switch to polling mode and retry once; while probing,
    /// fail (a non-existent codec slot); if single-command fallback is
    /// forbidden, fail; if a bus reset is allowed and not yet tried, ask
    /// the caller for one (`Err(BusResetNeeded)`); else switch to
    /// single-command mode, stop the rings and fail with `NoResponse`.
    async fn rirb_get_response(
        &mut self,
        hal: &H,
        cad: u8,
    ) -> core::result::Result<u32, Escalation> {
        loop {
            match self.get_response_rirb(hal, cad).await {
                Ok(r) => return Ok(r),
                Err(Error::Timeout { .. }) => {}
                Err(e) => return Err(Escalation::Fail(e)),
            }
            let last = self.cmd.last_cmd(cad);
            if !self.polling {
                log!(
                    hal,
                    Warn,
                    "hda: azx_get_response timeout, switching to polling mode: last cmd={:#010x}",
                    last
                );
                self.polling = true;
                continue;
            }
            if self.probing {
                return Err(Escalation::Fail(Error::NoResponse {
                    cad,
                    last_cmd: last,
                }));
            }
            if self.cfg.single_cmd == Some(false) {
                return Err(Escalation::Fail(Error::NoResponse {
                    cad,
                    last_cmd: last,
                }));
            }
            if self.cfg.allow_bus_reset && !self.response_reset && !self.in_reset {
                self.response_reset = true;
                log!(
                    hal,
                    Error,
                    "hda: No response from codec, resetting bus: last cmd={:#010x}",
                    last
                );
                return Err(Escalation::BusReset);
            }
            log!(
                hal,
                Error,
                "hda: azx_get_response timeout, switching to single_cmd mode: last cmd={:#010x}",
                last
            );
            self.mode = CmdMode::Single;
            self.response_reset = false;
            if let Err(e) = self.stop_cmd_io(hal).await {
                return Err(Escalation::Fail(e));
            }
            return Err(Escalation::Fail(Error::NoResponse {
                cad,
                last_cmd: last,
            }));
        }
    }

    /// `azx_single_send_cmd` + `azx_single_wait_for_response`: the
    /// immediate command interface, 50 us to become free, 50 us to answer.
    async fn single_cmd(&mut self, hal: &H, verb: Verb) -> Result<u32> {
        let t = self.cfg.timeouts;
        let cad = verb.cad();
        // "wait until the interface is free" (IRS.ICB clear)
        match wait_bit(
            hal,
            &self.regs,
            regs::IRS,
            regs::Irs::BUSY,
            false,
            t.immediate,
            t.immediate_poll,
        )
        .await
        {
            Ok(_) => {}
            Err(WaitError::Gone) => return Err(Error::ControllerGone),
            Err(WaitError::Timeout(_)) => {
                let irs: regs::Irs = self.regs.read(regs::IRS);
                log!(
                    hal,
                    Debug,
                    "hda: send_cmd timeout: IRS={:#x}, val={:#x}",
                    irs.0,
                    verb.0
                );
                return Err(Error::NoResponse {
                    cad,
                    last_cmd: verb.0,
                });
            }
        }
        immediate::start(&self.regs, verb);
        // "wait until the response is ready" (IRS.IRV set), then read IR
        match wait_bit(
            hal,
            &self.regs,
            regs::IRS,
            regs::Irs::VALID,
            true,
            t.immediate,
            t.immediate_poll,
        )
        .await
        {
            Ok(_) => {
                let v: u32 = self.regs.read(regs::IR);
                self.cmd.set_response(cad, v);
                Ok(v)
            }
            Err(WaitError::Gone) => Err(Error::ControllerGone),
            Err(WaitError::Timeout(_)) => {
                let irs: regs::Irs = self.regs.read(regs::IRS);
                log!(hal, Debug, "hda: get_response timeout: IRS={:#x}", irs.0);
                self.cmd.set_response(cad, u32::MAX);
                Err(Error::NoResponse {
                    cad,
                    last_cmd: verb.0,
                })
            }
        }
    }

    /// Send `verb` and wait for its response (`snd_hdac_bus_exec_verb_unlocked`
    /// with `sync_write`, as `azx_bus_init` sets it): through the CORB
    /// (draining responses and retrying when it is full) or the immediate
    /// interface in single-command mode, with the fallbacks of
    /// `azx_rirb_get_response` and the one bus reset of `codec_exec_verb`
    /// when [`Config::allow_bus_reset`]. After a timeout the outstanding
    /// count for the codec is reset (`snd_hdac_bus_reset_response_counter`).
    pub async fn exec_verb(&mut self, hal: &H, verb: Verb) -> Result<u32> {
        if verb == Verb::INVALID {
            return Err(Invalid::Verb.into());
        }
        let cad = verb.cad();
        loop {
            if self.mode == CmdMode::Single {
                return self.single_cmd(hal, verb).await;
            }
            // send, draining the RIRB while the CORB is full
            let r = loop {
                match self.cmd.send(hal, &self.regs, verb) {
                    Ok(()) => break Ok(()),
                    Err(SendError::Gone) => break Err(Escalation::Fail(Error::ControllerGone)),
                    Err(SendError::Full) => {
                        // "process pending verbs"
                        if let Err(e) = self.rirb_get_response(hal, cad).await {
                            self.cmd.reset_response_counter(cad);
                            break Err(e);
                        }
                    }
                }
            };
            let r = match r {
                Ok(()) => self.rirb_get_response(hal, cad).await,
                Err(e) => Err(e),
            };
            match r {
                Ok(v) => {
                    self.response_reset = false;
                    return Ok(v);
                }
                Err(Escalation::Fail(e)) => {
                    self.cmd.reset_response_counter(cad);
                    return Err(e);
                }
                Err(Escalation::BusReset) => {
                    self.cmd.reset_response_counter(cad);
                    // codec_exec_verb: "resetting BUS due to fatal communication error", then again
                    self.bus_reset(hal).await?;
                }
            }
        }
    }

    /// Read parameter `param` of node `nid` on codec `cad`
    /// (`snd_hdac_read_parm`).
    pub async fn read_parm(&mut self, hal: &H, cad: u8, nid: u8, param: u8) -> Result<u32> {
        self.exec_verb(hal, Verb::get_parameter(cad, nid, param)?)
            .await
    }
    /// Send `verb` with `payload` to `nid` and return the response
    /// (`snd_hdac_codec_read`).
    pub async fn codec_read(
        &mut self,
        hal: &H,
        cad: u8,
        nid: u8,
        verb: u16,
        payload: u16,
    ) -> Result<u32> {
        self.exec_verb(hal, Verb::new(cad, nid, verb, payload)?)
            .await
    }
    /// Send `verb` with `payload` to `nid`, discarding the response
    /// (`snd_hdac_codec_write`; with `sync_write` Linux waits too).
    pub async fn codec_write(
        &mut self,
        hal: &H,
        cad: u8,
        nid: u8,
        verb: u16,
        payload: u16,
    ) -> Result<()> {
        self.codec_read(hal, cad, nid, verb, payload)
            .await
            .map(|_| ())
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// The controller half of `azx_interrupt`: read `INTSTS` (zero: not
    /// ours; all ones: gone), acknowledge and consume `RIRBSTS` responses,
    /// read-and-clear `STATESTS`, and report which streams have status to
    /// acknowledge (their owners call [`Stream::ack_irq`]). Linux loops up
    /// to ten times while anything was active; a caller doing the same
    /// calls this again while it returns `Handled`.
    pub fn handle_irq(&mut self, hal: &H) -> IrqStatus {
        let sts: Intsts = self.regs.read(regs::INTSTS);
        if sts.0 == 0 {
            return IrqStatus::NotOurs;
        }
        if sts.is_all_ones() {
            return IrqStatus::Gone;
        }
        let streams = sts.get(Intsts::STREAMS);
        let mut rirb = false;
        let mut rirb_overrun = false;
        let mut statests = 0;
        if sts.is_set(Intsts::CIE) {
            let r: Rirbsts = self.regs.read(regs::RIRBSTS);
            if r.0 & regs::RIRB_INT_MASK != 0 {
                // "Clearing the interrupt status here ensures that no
                // interrupt gets masked after the RIRB wp is read"
                self.regs.write(regs::RIRBSTS, Rirbsts(regs::RIRB_INT_MASK));
                rirb_overrun = r.is_set(Rirbsts::OVERRUN);
                if r.is_set(Rirbsts::IRQ) {
                    rirb = true;
                    // CTX_WORKAROUND's udelay(80) before update_rirb cannot
                    // be issued from a sync path; see the README.
                    let _ = self.cmd.update_rirb(hal, &self.regs);
                }
            }
            statests = self.regs.read(regs::STATESTS) & regs::STATESTS_INT_MASK;
            if statests != 0 {
                self.regs.write(regs::STATESTS, statests);
            }
        }
        IrqStatus::Handled {
            streams,
            rirb,
            rirb_overrun,
            statests,
        }
    }

    /// Enable or disable stream `index`'s interrupt in `INTCTL`
    /// (`snd_hdac_stream_start` / `snd_hdac_stream_stop`: "enable SIE").
    pub fn set_stream_irq(&self, index: u8, enable: bool) {
        self.regs.modify(regs::INTCTL, |v| {
            let bit = 1u32 << index;
            Intctl(if enable { v.0 | bit } else { v.0 & !bit })
        });
    }

    // ------------------------------------------------------------------
    // Streams
    // ------------------------------------------------------------------

    /// The [`StreamInfo`] for descriptor `index`: tag by the layout,
    /// direction, this controller's position policy for that direction.
    pub fn stream_info(&self, index: u8) -> Result<StreamInfo> {
        if !self.layout.contains(index) {
            return Err(Invalid::StreamIndex(index).into());
        }
        let direction = self.layout.direction(index);
        Ok(StreamInfo {
            index,
            tag: self.layout.tag(index),
            direction,
            position: self.position.method[direction.index()],
            delay: self.position.delay[direction.index()],
            sdnctl_dword: self.cfg.access_sdnctl_in_dword(),
            traffic_priority: !self.cfg.snoop,
            dma_stop_delay: self.cfg.timeouts.dma_stop_delay,
        })
    }

    /// A [`Stream`] over descriptor `index` through a separate BAR handle
    /// (so the stream's owner need not borrow the controller), with `bdl`
    /// as its descriptor memory.
    pub fn stream<M2: Mmio, D2: DmaBuffer>(
        &self,
        bar: M2,
        index: u8,
        bdl: D2,
    ) -> Result<Stream<M2, D2>> {
        Stream::new(bar, self.stream_info(index)?, bdl)
    }

    /// The `n`th free-by-convention descriptor of `dir` (Linux
    /// `snd_hdac_stream_assign` hands out the first unused one of the
    /// direction; the caller tracks which it has given out).
    #[must_use]
    pub fn stream_index(&self, dir: Direction, n: u8) -> Option<u8> {
        self.layout.index_of(dir, n)
    }

    /// The BDL options for a stream at `format` with `period_bytes`:
    /// the chip's `bdl_pos_adj` scaled to the rate (`snd_hdac_stream_setup_bdle`),
    /// the 4 KiB boundary rule.
    #[must_use]
    pub fn bdl_options(
        &self,
        format: StreamFormat,
        period_bytes: u32,
        no_period_wakeup: bool,
    ) -> BdlOptions {
        let frame_bytes = format.frame_bytes().unwrap_or(4);
        BdlOptions {
            pos_adj_bytes: if no_period_wakeup {
                0
            } else {
                bdl_pos_adj_bytes(
                    self.cfg.bdl_pos_adj_frames(),
                    format.rate(),
                    frame_bytes,
                    period_bytes,
                )
            },
            align_4k: self.cfg.align_bdle_4k(),
            no_period_wakeup,
        }
    }

    /// `snd_hdac_stream_reset` for `s`, zeroing its position buffer entry.
    pub async fn reset_stream<M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        s: &mut Stream<M2, D2>,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        s.reset(hal, self.posbuf.as_mut(), &t).await
    }

    /// `snd_hdac_stream_setup` for `s`, then enable the position buffer
    /// (`DPLBASE.ENABLE`) if this controller uses it and it is not yet on.
    pub async fn setup_stream<M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        s: &mut Stream<M2, D2>,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        s.setup(hal, &t).await?;
        if let Some(pb) = &self.posbuf
            && self.position.uses_posbuf()
        {
            let cur: Dplbase = self.regs.read(regs::DPLBASE);
            if !cur.is_set(Dplbase::ENABLE) {
                self.regs.write(
                    regs::DPLBASE,
                    Dplbase::for_addr(pb.bus_addr().0 as u32, true),
                );
            }
            self.posbuf_enabled = true;
        }
        Ok(())
    }

    /// `azx_pcm_prepare`'s controller work: reset the stream, lay out the
    /// BDL for `segments`/`geometry`/`format` with this chip's BDL options,
    /// and set the descriptor up. The codec side
    /// ([`crate::codec::init::setup_stream`]) follows.
    pub async fn prepare_stream<M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        s: &mut Stream<M2, D2>,
        segments: &[pure_hw::Segment],
        geometry: PeriodGeometry,
        format: StreamFormat,
        no_period_wakeup: bool,
    ) -> Result<u16> {
        self.reset_stream(hal, s).await?;
        let opts = self.bdl_options(format, geometry.period_bytes, no_period_wakeup);
        let frags = s.set_params(segments, geometry, format, opts)?;
        self.setup_stream(hal, s).await?;
        Ok(frags)
    }

    /// `azx_pcm_trigger(START)` for a group of streams: set their `SSYNC`
    /// bits, enable their `INTCTL` bits and `RUN` each (recording
    /// `WALLCLK`), wait for every FIFO to report ready
    /// (`snd_hdac_stream_sync`), clear the `SSYNC` bits. A single stream
    /// is a group of one.
    pub async fn start_streams<M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        streams: &mut [&mut Stream<M2, D2>],
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let ssync = self.cfg.ssync_reg();
        let sbits = streams.iter().fold(0u32, |m, s| m | s.int_mask());
        // "first, set SYNC bits of corresponding streams"
        self.regs.modify(ssync, |v| v | sbits);
        let wallclk = self.wallclk();
        for s in streams.iter_mut() {
            self.set_stream_irq(s.index(), true);
            s.mark_started();
            s.start_sd(wallclk);
        }
        // "check FIFO gets ready"
        let r = wait_for(hal, t.stream_sync, t.stream_sync_poll, || {
            streams
                .iter()
                .all(|s| s.status().is_set(SdSts::FIFORDY))
                .then_some(())
        })
        .await;
        // "reset SYNC bits"
        self.regs.modify(ssync, |v| v & !sbits);
        if r.is_err() {
            log!(
                hal,
                Warn,
                "hda: streams {:#x} did not report FIFO ready",
                sbits
            );
        }
        Ok(())
    }

    /// `azx_pcm_trigger(STOP)` for a group of streams: set `SSYNC`, clear
    /// `RUN` and the interrupt enables on each, disable their `INTCTL`
    /// bits, wait for every `RUN` bit to read clear (resetting any stream
    /// that does not stop in time, as `snd_hdac_stream_sync` does on its
    /// last iteration), clear `SSYNC`.
    pub async fn stop_streams<M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        streams: &mut [&mut Stream<M2, D2>],
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let ssync = self.cfg.ssync_reg();
        let sbits = streams.iter().fold(0u32, |m, s| m | s.int_mask());
        self.regs.modify(ssync, |v| v | sbits);
        for s in streams.iter_mut() {
            s.stop_sd();
            self.set_stream_irq(s.index(), false);
        }
        let r = wait_for(hal, t.stream_sync, t.stream_sync_poll, || {
            streams
                .iter()
                .all(|s| !s.ctl().is_set(SdCtl::RUN))
                .then_some(())
        })
        .await;
        if r.is_err() {
            // "Perform stream reset if DMA RUN bit not cleared within given timeout"
            for s in streams.iter_mut() {
                if s.ctl().is_set(SdCtl::RUN) {
                    s.reset(hal, self.posbuf.as_mut(), &t).await?;
                }
            }
        }
        self.regs.modify(ssync, |v| v & !sbits);
        Ok(())
    }

    /// Does this chip use the BDL position adjustment (which makes
    /// `azx_position_ok` return `Retry` rather than `TooEarly`)?
    #[must_use]
    pub const fn bdl_pos_adj_active(&self) -> bool {
        self.cfg.bdl_pos_adj_frames() != 0
    }

    /// Give the ring page and position buffer back.
    pub fn into_buffers(self) -> (H::Dma, Option<H::Dma>) {
        (self.cmd.into_buffer(), self.posbuf)
    }
}

/// Internal: what `rirb_get_response` wants the caller of `exec_verb` to do.
enum Escalation {
    Fail(Error),
    BusReset,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_defaults() {
        let cfg = Config::for_pci(PciId::new(0x8086, 0x2668)).unwrap();
        assert_eq!(cfg.board.driver, DriverType::Ich);
        assert_eq!(cfg.position_fix(), PositionFix::Auto);
        assert_eq!(cfg.bdl_pos_adj_frames(), 1);
        assert!(!cfg.polling_mode);
        assert!(cfg.snoop);
        assert!(!cfg.align_buffer_size());
        assert_eq!(cfg.ssync_reg(), regs::OLD_SSYNC);
        assert!(!cfg.corbrp_self_clear());
        assert!(!cfg.use_pio_for_commands());
        assert_eq!(cfg.codec_probe_mask(), None);
        assert_eq!(cfg.timeouts, Timeouts::LINUX);
        let skl = Config::for_pci(PciId::new(0x8086, 0xa170)).unwrap();
        assert_eq!(skl.ssync_reg(), regs::SSYNC);
        assert_eq!(skl.position_fix(), PositionFix::Skl);
        assert_eq!(skl.bdl_pos_adj_frames(), 32);
        let lnl = Config::for_pci(PciId::new(0x8086, 0xa828)).unwrap();
        assert!(lnl.use_pio_for_commands());
        let nv = Config::for_pci(PciId::new(0x10de, 0x0be3)).unwrap();
        assert!(nv.needs_damn_long_delay());
        assert!(nv.corbrp_self_clear());
        let loong = Config::for_pci(PciId::new(0x0014, 0x7a07)).unwrap();
        assert!(loong.polling_mode && loong.not_use_interrupts() && loong.access_sdnctl_in_dword());
        let hygon = Config::for_pci(PciId::new(0x1d94, 0x14a9)).unwrap();
        assert!(hygon.access_sdnctl_in_dword());
        let cthda = Config::for_pci(PciId::new(0x1102, 0x0010)).unwrap();
        assert!(!cthda.snoop && cthda.align_bdle_4k());
        assert!(Config::for_pci(PciId::new(0x1b36, 0x0010)).is_none());
        let mut with_sub = cfg;
        with_sub.subsystem = Some(PciId::new(0x1043, 0x1262));
        assert_eq!(with_sub.codec_probe_mask(), Some(0x103));
    }

    #[test]
    fn timeouts_are_linux() {
        let t = Timeouts::LINUX;
        assert_eq!(t.response, Duration::from_secs(1));
        assert_eq!(t.link_reset, Duration::from_millis(100));
        assert_eq!(t.corb_rp_reset, Duration::from_millis(1));
        assert_eq!(t.immediate, Duration::from_micros(50));
        assert_eq!(t.stream_reset, Duration::from_micros(300));
        assert_eq!(t.power_state, Duration::from_millis(500));
        assert_eq!(Timeouts::default(), t);
    }
}
