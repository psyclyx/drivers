//! The control path: [`Config`] (Linux's table row, IPC version, timeouts,
//! retries), the lifecycle [`State`], and [`Controller`]: probe
//! (`hda_dsp_probe()`), boot (`snd_sof_run_firmware()` over
//! `hda_dsp_cl_boot_firmware()`), the IPC channel's sync steps and
//! `async` wrapper, D0i3, crash decode, power down.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `hda_dsp_probe_early()` (no I/O) |
//! | [`Controller::init_pci`] | `hda_dsp_probe()`'s `PCI_TCSEL` write |
//! | [`Controller::probe`] | `hda_init()` (`hda_dsp_ctrl_get_caps()`), `hda_dsp_stream_init()`, `hda_dsp_ctrl_init_chip()`, `hda_dsp_ctrl_ppcap_enable()` |
//! | [`Controller::boot`] | `snd_sof_run_firmware()`: `pre_fw_run`, `run` (`hda_dsp_cl_boot_firmware[_iccmax]()`), the `FW_READY` wait, `post_fw_run`, IPC4 `sof_ipc4_query_fw_configuration()` |
//! | [`Controller::boot`] on Skylake | `hda_dsp_cl_boot_firmware_skl()`: `cl_dsp_init_skl()`, `cl_copy_fw_skl()` |
//! | [`Controller::boot_imr`] | `hda_dsp_boot_imr()` |
//! | [`Controller::load_library`] | `sof_ipc4_load_library()`'s load step, `hda_dsp_ipc4_load_library()` |
//! | [`Controller::submit`] / [`poll`](Controller::poll) | `*_send_msg()` / the IPC IRQ threads |
//! | [`Controller::ipc`] | `sof_ipc_tx_message()` (`ipc3_tx_msg_unlocked()`, `ipc4_tx_msg_unlocked()`) |
//! | [`Controller::set_d0i3`] | `hda_dsp_set_D0_state()` |
//! | [`Controller::crash_report`] | `hda_dsp_dump()` / `hda_dsp_get_registers()` |
//! | [`Controller::power_down`] | `hda_dsp_remove()`'s DSP half, `hda_dsp_ctrl_stop_chip()` |

use core::time::Duration;
use hw::pci::PciKey;

use hw::bytes::ByteSource;
use hw::time::{ms, s, us};
use hw::wait::{self, Bound};
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, PciConfig, Reg, Sleep, Window, lifecycle, log};

use crate::cldma;
use crate::dsp::{self, delay, update32};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::ipc::{Channel, Inbound, Mailbox, MmioBytes, Panic, Request};
use crate::loader::{self, CodeLoader, HostStream, StreamCaps};
use crate::quirks::{self, Board, Boot, ChipInfo, IPC_BUSY, IpcType};
use crate::regs::{
    self, D0i3c, Gcap, Gctl, Intctl, Ppctl, SD_INT_MASK, SOF_HDA_GCAP, SOF_HDA_GCTL,
    SOF_HDA_INTCTL, SOF_HDA_INTSTS, SOF_HDA_LLCH, SOF_HDA_WAKESTS, cap, cfg as pcicfg, pp,
};
use crate::wire::bdl;
use crate::wire::fsr::{self, Fsr, RomError, RomState};
use crate::wire::image::{Image, ImageKind, Ipc4Image, MOD_LIB_ID_SHIFT};
use crate::wire::ipc3::{self, Boxes, CmdHdr, FwReady, WindowElem};
use crate::wire::ipc4::{self, FwConfig, Header, StatusClass};
use crate::wire::oops::{self, PanicInfo, XtensaOops};

/// Every bounded wait and fixed delay, with Linux's values (`hda.h`,
/// `mtl.h`, `core.c`). Waits Linux makes on an interrupt (`FW_READY`, IPC
/// replies) poll here; `poll` is how long a sleep may last between looks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `HDA_DSP_CTRL_RESET_TIMEOUT` (100 ms), polled every 500 µs.
    pub link_reset: Bound,
    /// `hda_dsp_ctrl_init_chip()`: `usleep_range(500, 1000)` in reset.
    pub link_reset_hold: Duration,
    /// `usleep_range(1000, 1200)` after leaving reset.
    pub link_reset_settle: Duration,
    /// `HDA_DSP_RESET_TIMEOUT_US` (50 ms) at `HDA_DSP_REG_POLL_INTERVAL_US`:
    /// core power up, reset, the ACE subsystem and interrupt enables.
    pub core: Bound,
    /// `HDA_DSP_PD_TIMEOUT` (50 ms): a core powering down.
    pub core_down: Bound,
    /// `usleep_range(1000, 1010)`: "unstable CPA read" after an ACE `SPA`.
    pub spa_settle: Duration,
    /// `HDA_DSP_INIT_TIMEOUT_US` (500 ms): the ROM's purge acknowledgement.
    pub rom_ack: Bound,
    /// The poll interval of the ROM init wait (its limit is the chip's
    /// `rom_init_timeout`: [`Timeouts::rom_init`]).
    pub rom_init_poll: Duration,
    /// `HDA_DSP_BASEFW_TIMEOUT_US` (3 s): `FW_ENTERED` after the download.
    pub fw_entered: Bound,
    /// `HDA_SKL_WAIT_TIMEOUT` (500 ms): the Skylake code-loader DMA taking
    /// a full buffer (`ADSPIS.CL_DMA`).
    pub cl_dma: Bound,
    /// `cl_skl_cldma_stream_run()`: 300 reads 3 µs apart for the Skylake
    /// code-loader `RUN` bit.
    pub cl_dma_run: Bound,
    /// `HDA_DSP_STREAM_RUN_TIMEOUT` (300 µs): `SD_CTL.RUN` to follow.
    pub stream_run: Bound,
    /// `HDA_DSP_STREAM_RESET_TIMEOUT` (300 reads): `SD_CTL.SRST`.
    pub stream_reset: Bound,
    /// `udelay(3)` before checking the stream left reset.
    pub stream_reset_exit: Duration,
    /// `TIMEOUT_DEFAULT_BOOT_MS` (2 s): `FW_READY` after the download.
    pub fw_ready: Bound,
    /// `TIMEOUT_DEFAULT_IPC_MS` (500 ms): an IPC reply.
    pub ipc: Bound,
    /// `HDA_DSP_REG_POLL_RETRY_COUNT` (50) tries `usleep_range(10, 15)`
    /// apart: `D0I3C.CIP` to clear.
    pub d0i3: Bound,
    /// `usleep_range(30, 40)` after writing `D0I3C.I3`.
    pub d0i3_settle: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        link_reset: Bound::new(ms(100), us(500)),
        link_reset_hold: us(500),
        link_reset_settle: ms(1),
        core: Bound::new(ms(50), us(500)),
        core_down: Bound::new(ms(50), us(500)),
        spa_settle: ms(1),
        rom_ack: Bound::new(ms(500), us(500)),
        rom_init_poll: us(500),
        fw_entered: Bound::new(s(3), us(500)),
        cl_dma: Bound::new(ms(500), us(100)),
        cl_dma_run: Bound::new(us(900), us(3)),
        stream_run: Bound::new(us(300), us(500)),
        stream_reset: Bound::new(us(300), us(1)),
        stream_reset_exit: us(3),
        fw_ready: Bound::new(ms(2000), us(500)),
        ipc: Bound::new(ms(500), us(100)),
        d0i3: Bound::new(us(750), us(10)),
        d0i3_settle: us(30),
    };

    /// The ROM init wait: the chip's `rom_init_timeout` (ms) at
    /// [`rom_init_poll`](Self::rom_init_poll).
    #[must_use]
    pub const fn rom_init(&self, chip: &ChipInfo) -> Bound {
        Bound::new(ms(chip.rom_init_timeout_ms as u64), self.rom_init_poll)
    }
}

/// One more than the highest IPC4 library id: a module id carries its
/// library in bits 15:12 (`SOF_IPC4_MOD_LIB_ID_SHIFT`).
pub const MAX_LIBRARIES: u32 = 1 << (16 - MOD_LIB_ID_SHIFT);

/// Every retry count, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `HDA_FW_BOOT_ATTEMPTS` (3): ROM init attempts per boot.
    pub boot_attempts: u8,
    /// `hda_dsp_cl_boot_firmware_skl()`: "retry enabling core and ROM
    /// load" once (2 attempts).
    pub skl_init_attempts: u8,
}

impl Retries {
    /// Linux's values.
    pub const LINUX: Self = Self {
        boot_attempts: 3,
        skl_init_attempts: 2,
    };
}

/// The configuration a [`Controller`] is attached with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What the function is.
    pub key: PciKey,
    /// Its `struct sof_dev_desc` row.
    pub board: Board,
    /// The IPC version to speak (`ipc_default`, or the caller's choice
    /// among `ipc_supported_mask`).
    pub ipc: IpcType,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// Enable the device's interrupts (`INTCTL`, `PPCTL.PIE`, the IPC
    /// enables). Off, everything still works by polling.
    pub interrupts: bool,
}

impl Config {
    /// Linux's defaults for a device in the `pci-*.c` tables; `None` when
    /// no table binds it or its class says the DSP is disabled.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        Some(Self::with_board(key, quirks::board_for(key)?))
    }

    /// Linux's defaults for `board`.
    #[must_use]
    pub const fn with_board(key: PciKey, board: Board) -> Self {
        Self {
            key,
            board,
            ipc: board.ipc_default,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            interrupts: true,
        }
    }

    /// The same, speaking `ipc`.
    #[must_use]
    pub const fn with_ipc(self, ipc: IpcType) -> Self {
        Self { ipc, ..self }
    }
}

/// The firmware's lifecycle (`enum sof_fw_state` plus the host side).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing touched.
    New,
    /// The HD Audio side is up and the DSP's processing pipe enabled; no
    /// firmware (`SOF_FW_BOOT_NOT_STARTED`).
    Probed,
    /// Cores, ROM and code loader at work (`SOF_FW_BOOT_IN_PROGRESS`).
    Booting,
    /// `FW_READY` received and post-boot done (`SOF_FW_BOOT_COMPLETE`).
    Running,
    /// The firmware panicked (`SOF_FW_CRASHED`).
    Crashed,
    /// Powered down by [`Controller::power_down`].
    Off,
    /// A boot or probe failed (`SOF_FW_BOOT_FAILED`), or the device left.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Probed => Handoff,
        Booting => Reset,
        Running => Running,
        Crashed => Failed,
        Off => Stopped,
        Failed => Failed,
    }
}

/// The capability structures the linked list of BAR 0 holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Caps {
    /// `SOF_HDA_PP_CAP_ID`: the processing pipe (the DSP).
    pub pp: Option<u16>,
    /// `SOF_HDA_SPIB_CAP_ID`.
    pub spib: Option<u16>,
    /// `SOF_HDA_DRSM_CAP_ID`.
    pub drsm: Option<u16>,
    /// `SOF_HDA_GTS_CAP_ID`.
    pub gts: Option<u16>,
    /// `SOF_HDA_ML_CAP_ID`.
    pub ml: Option<u16>,
}

/// What the booted firmware said.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Firmware {
    /// IPC3: the `FW_READY` message.
    pub ready: Option<FwReady>,
    /// IPC3: the mailbox layout from its windows.
    pub boxes: Boxes,
    /// IPC4: `FW_CONFIG`.
    pub config: Option<FwConfig>,
    /// IPC4: `FW_READY` said the libraries were restored from IMR.
    pub lib_restored: bool,
}

/// What the driver learns from the device at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// The capability list.
    pub caps: Caps,
    /// `GCAP.ISS`.
    pub num_capture: u8,
    /// `GCAP.OSS`.
    pub num_playback: u8,
    /// `hda->l1_disabled`: a stream forbade DMI L1 (cAVS).
    pub l1_disabled: bool,
    /// The code-loader stream's FIFO size (`fifo_size`).
    pub fifo_size: u16,
    /// ROM init attempts the last boot took.
    pub boot_attempts: u8,
    /// `sdev->enabled_cores_mask`.
    pub cores: u8,
    /// The image's IPC3 manifest asked for LPRO (`clk_config_lpro`).
    pub lpro: bool,
    /// `hdev->imrboot_supported`.
    pub imr_supported: bool,
    /// The DSP is in D0i3 (`SOF_HDA_DSP_PM_D0I3`).
    pub d0i3: bool,
    /// What the firmware said at boot.
    pub fw: Firmware,
    /// The last boot was from IMR (`hda->booted_from_imr`).
    pub booted_from_imr: bool,
    /// IPC4 libraries the running firmware holds, bit `id` for library
    /// `id` (Linux's `fw_lib_xa` keys); kept across an IMR boot whose
    /// `FW_READY` says they were restored.
    pub libraries: u16,
    /// The crash the doorbell reported, if any.
    pub crash: Option<Panic>,
}

/// What Linux does after an error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Report it; the device stays usable (an IPC error or timeout:
    /// `snd_sof_handle_fw_exception()` dumps and returns).
    None,
    /// The firmware crashed: power down and boot again (what the next
    /// runtime resume does after `SOF_FW_CRASHED`).
    Reboot,
    /// Give up on the device (a failed boot or probe).
    Disable,
}

/// The pure decision behind Linux's error paths.
#[must_use]
#[allow(clippy::match_same_arms)] // one row per Linux path
pub const fn escalation(e: &Error) -> Escalation {
    match e {
        Error::Gone | Error::Invalid(_) => Escalation::None,
        Error::Unsupported(_) => Escalation::Disable,
        Error::Timeout {
            waiting_for: Wait::Reply | Wait::TxBusy | Wait::D0i3,
            ..
        } => Escalation::None,
        Error::Timeout { .. } => Escalation::Disable,
        Error::Device(Fault::Panic(_) | Fault::Exception) => Escalation::Reboot,
        Error::Device(
            Fault::Ipc3Reply(_)
            | Fault::Ipc4Reply(_)
            | Fault::EmptyReply
            | Fault::ReplyTooLarge { .. }
            | Fault::BadMessage { .. }
            | Fault::D0i3Mismatch { .. },
        ) => Escalation::None,
        Error::Device(_) => Escalation::Disable,
    }
}

/// What a crashed DSP left behind (`hda_dsp_dump()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrashReport {
    /// The ROM/firmware status line.
    pub rom: RomState,
    /// IPC3: the Xtensa register dump (when its size is sane).
    pub oops: Option<XtensaOops>,
    /// IPC3: file and line.
    pub panic: Option<PanicInfo>,
    /// IPC3: the stack words after the panic info.
    pub stack: [u32; oops::STACK_WORDS],
    /// IPC4: `hda_dsp_dump_ext_rom_status()`'s eight words.
    pub ext_rom_status: [u32; 8],
}

/// The interrupt side: `hda_dsp_interrupt_handler()` plus the IPC check.
/// `Clone`, no `hal`.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    hda: M,
    dsp: M,
    ace: bool,
}

/// What [`IrqHandle::take_irq`] read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `INTSTS` as read.
    pub intsts: u32,
    /// The DSP's IPC status bit (`ADSPIS.IPC` / `IRQSTS.IPC`).
    pub ipc: bool,
}

impl Irq {
    /// Not ours (`IRQ_NONE`: `INTSTS.GIS` clear).
    #[must_use]
    pub const fn is_none(&self) -> bool {
        self.intsts & regs::INT_GLOBAL_EN == 0
    }
    /// `INTSTS` read all ones: the device is gone.
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        self.intsts == u32::MAX
    }
    /// Stream interrupt bits.
    #[must_use]
    pub const fn streams(&self) -> u32 {
        self.intsts & regs::INT_ALL_STREAM
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// `hda_dsp_interrupt_handler()`: if `INTSTS.GIS`, mask `GIE` and say
    /// whether the IPC needs a [`Controller::poll`]. The owner calls
    /// [`Controller::on_irq`], which re-enables `GIE`.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let intsts = self.hda.read(SOF_HDA_INTSTS).0;
        if intsts == u32::MAX || intsts & regs::INT_GLOBAL_EN == 0 {
            return Irq { intsts, ipc: false };
        }
        let ctl = self.hda.read(SOF_HDA_INTCTL);
        self.hda.write(SOF_HDA_INTCTL, ctl.with(Intctl::GIE, 0));
        let ipc = if self.ace {
            let ptr = self.dsp.read(regs::MTL_HFINTIPPTR) & regs::HFINTIPPTR_PTR_MASK;
            let st = self.dsp.read32(ptr as usize + regs::MTL_DSP_IRQSTS);
            st != u32::MAX && st & regs::MTL_DSP_IRQSTS_IPC != 0
        } else {
            let st = self.dsp.read(regs::HDA_DSP_REG_ADSPIS).0;
            st != u32::MAX && st & regs::Adspi::IPC.mask() != 0
        };
        Irq { intsts, ipc }
    }
}

/// One audio DSP function: both register blocks, the configuration, the
/// lifecycle state, what was detected, and the IPC channel. The DMA
/// memory of the code loader is a separate value ([`CodeLoader`]) lent to
/// [`boot`](Self::boot).
#[derive(Debug)]
pub struct Controller<M> {
    hda: M,
    dsp: M,
    cfg: Config,
    state: State,
    detected: Detected,
    channel: Channel,
}

/// The notification sink type of [`Controller::ipc`] callers that want
/// none: drops everything.
pub fn ignore_inbound(_: Inbound, _: &[u8]) {}

fn pci_update<C: PciConfig + ?Sized>(pci: &C, at: u16, mask: u32, value: u32) {
    let old = pci.read32(at);
    let new = (old & !mask) | (value & mask);
    if new != old {
        pci.write32(at, new);
    }
}

impl<M: Mmio> Controller<M> {
    /// Attach to BAR 0 (`hda`) and BAR 4 (`dsp`). Touches nothing.
    pub const fn new(hda: M, dsp: M, cfg: Config) -> Self {
        Self {
            channel: Channel::new(cfg.board.chip.ipc, cfg.ipc, cfg.board.chip.mailbox_uplink()),
            hda,
            dsp,
            cfg,
            state: State::New,
            detected: Detected {
                caps: Caps {
                    pp: None,
                    spib: None,
                    drsm: None,
                    gts: None,
                    ml: None,
                },
                num_capture: 0,
                num_playback: 0,
                l1_disabled: false,
                fifo_size: 0,
                boot_attempts: 0,
                cores: 0,
                lpro: false,
                imr_supported: false,
                d0i3: false,
                fw: Firmware {
                    ready: None,
                    boxes: Boxes {
                        dsp_box: (0, 0),
                        host_box: (0, 0),
                        stream_box: (0, 0),
                        debug_box: (0, 0),
                        exception: 0,
                    },
                    config: None,
                    lib_restored: false,
                },
                booted_from_imr: false,
                libraries: 0,
                crash: None,
            },
        }
    }

    /// BAR 0.
    pub const fn hda(&self) -> &M {
        &self.hda
    }
    /// BAR 4.
    pub const fn dsp(&self) -> &M {
        &self.dsp
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The chip row.
    pub const fn chip(&self) -> &'static ChipInfo {
        self.cfg.board.chip
    }
    /// The lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What was learnt at run time.
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The IPC channel (mailboxes, outstanding request).
    pub const fn channel(&self) -> &Channel {
        &self.channel
    }

    /// The interrupt side, for the IRQ context.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            hda: self.hda.clone(),
            dsp: self.dsp.clone(),
            ace: self.chip().ip.is_ace(),
        }
    }

    /// Apply what the IRQ context read: re-enable `GIE`
    /// (`hda_dsp_interrupt_thread()`'s last step); `true` when
    /// [`poll`](Self::poll) has work.
    pub fn on_irq(&mut self, irq: Irq) -> bool {
        if irq.is_gone() || irq.is_none() {
            return false;
        }
        if self.cfg.interrupts {
            let v = self.hda.read(SOF_HDA_INTCTL);
            self.hda.write(SOF_HDA_INTCTL, v.with(Intctl::GIE, 1));
        }
        irq.ipc
    }

    /// The escalation for `e` ([`escalation`]).
    pub const fn escalation(&self, e: &Error) -> Escalation {
        escalation(e)
    }

    // ------------------------------------------------------------------
    // Configuration space and probe
    // ------------------------------------------------------------------

    /// `hda_dsp_probe()`: "clear TCSEL to clear playback on some HD Audio
    /// codecs".
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) {
        pci_update(pci, pcicfg::PCI_TCSEL, pcicfg::PCI_TCSEL_MASK, 0);
    }

    /// `hda_dsp_ctrl_link_reset()`.
    async fn link_reset<H: Sleep + Diag + ?Sized>(&self, hal: &H, reset: bool) -> Result<()> {
        let (want, what) = if reset {
            (false, Wait::LinkReset)
        } else {
            (true, Wait::LinkReady)
        };
        update32(
            &self.hda,
            Reg::new(SOF_HDA_GCTL.offset),
            Gctl::CRST.mask(),
            if want { Gctl::CRST.mask() } else { 0 },
        )?;
        wait::bit(
            hal,
            what,
            &self.hda,
            SOF_HDA_GCTL,
            Gctl::CRST,
            want,
            self.cfg.timeouts.link_reset,
        )
        .await?;
        Ok(())
    }

    /// `hda_dsp_ctrl_get_caps()`: a reset cycle ("one reset cycle is
    /// necessary before reading capabilities"), then the linked list from
    /// `LLCH`, at most `SOF_HDA_MAX_CAPS + 2` entries.
    async fn get_caps<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.link_reset(hal, true).await?;
        self.link_reset(hal, false).await?;
        let llch = self.hda.read(SOF_HDA_LLCH);
        if llch == u32::MAX {
            return Err(Error::Gone);
        }
        let mut offset = llch & cap::NEXT_MASK;
        let mut caps = Caps::default();
        let mut count = 0;
        while offset != 0 && count <= cap::MAX_CAPS + 1 {
            let c = self.hda.read32(offset as usize);
            if c == u32::MAX {
                // "Invalid capability reg read"
                break;
            }
            let at = Some(offset as u16);
            match (c & cap::ID_MASK) >> cap::ID_SHIFT {
                cap::PP => caps.pp = at,
                cap::SPIB => caps.spib = at,
                cap::DRSM => caps.drsm = at,
                cap::GTS => caps.gts = at,
                cap::ML => caps.ml = at,
                _ => {}
            }
            offset = c & cap::NEXT_MASK;
            count += 1;
        }
        self.detected.caps = caps;
        Ok(())
    }

    /// The probe: `hda_init()`'s capability walk, `hda_dsp_stream_init()`'s
    /// stream count, `hda_dsp_ctrl_init_chip()` (with the misc clock
    /// gating it brackets itself with, in configuration space), and the
    /// processing pipe enable. Codec detection, CORB/RIRB, SoundWire and
    /// the position buffer are not this crate's.
    pub async fn probe<H, C>(&mut self, hal: &H, pci: &C) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        C: PciConfig + ?Sized,
    {
        let r = self
            .probe_inner(hal, pci)
            .await
            .map_err(|e| self.gone_or(e));
        let to = if r.is_ok() {
            State::Probed
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn probe_inner<H, C>(&mut self, hal: &H, pci: &C) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        C: PciConfig + ?Sized,
    {
        if !self.cfg.board.supports(self.cfg.ipc) {
            return Err(Unsupported::Ipc.into());
        }
        self.get_caps(hal).await?;
        // hda_dsp_stream_init()
        let gcap = self.hda.read(SOF_HDA_GCAP);
        if gcap.is_all_ones() {
            return Err(Error::Gone);
        }
        let capture = gcap.get(Gcap::ISS) as u8;
        let playback = gcap.get(Gcap::OSS) as u8;
        if capture >= 16 || playback >= 16 {
            return Err(Unsupported::TooManyStreams.into());
        }
        self.detected.num_capture = capture;
        self.detected.num_playback = playback;
        // hda_dsp_ctrl_init_chip()
        pci_update(pci, pcicfg::PCI_CGCTL, pcicfg::PCI_CGCTL_MISCBDCGE, 0);
        let r = self.init_chip(hal).await;
        pci_update(
            pci,
            pcicfg::PCI_CGCTL,
            pcicfg::PCI_CGCTL_MISCBDCGE,
            pcicfg::PCI_CGCTL_MISCBDCGE,
        );
        r?;
        let Some(pp_at) = self.detected.caps.pp else {
            return Err(Unsupported::NoDsp.into());
        };
        // hda_dsp_ctrl_ppcap_enable(), hda_dsp_ctrl_ppcap_int_enable()
        let ppctl = Reg::<u32>::new(pp_at as usize + pp::PPCTL.offset);
        update32(
            &self.hda,
            ppctl,
            Ppctl::GPROCEN.mask(),
            Ppctl::GPROCEN.mask(),
        )?;
        if self.cfg.interrupts {
            update32(&self.hda, ppctl, Ppctl::PIE.mask(), Ppctl::PIE.mask())?;
        }
        self.channel.reset(self.chip().mailbox_uplink());
        Ok(())
    }

    /// `hda_dsp_ctrl_init_chip()` between its clock-gating brackets.
    async fn init_chip<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let t = &self.cfg.timeouts;
        let gctl = self.hda.read(SOF_HDA_GCTL);
        if gctl.is_all_ones() {
            return Err(Error::Gone);
        }
        // "clear WAKE_STS if not in reset"
        if gctl.is_set(Gctl::CRST) {
            self.hda.write(SOF_HDA_WAKESTS, regs::WAKESTS_INT_MASK);
        }
        self.link_reset(hal, true).await?;
        delay(hal, t.link_reset_hold).await;
        self.link_reset(hal, false).await?;
        delay(hal, t.link_reset_settle).await;
        // "Accept unsolicited responses"
        update32(
            &self.hda,
            Reg::new(SOF_HDA_GCTL.offset),
            Gctl::UNSOL.mask(),
            Gctl::UNSOL.mask(),
        )?;
        // "clear stream status"
        for i in 0..self.streams() {
            self.hda
                .write8(regs::sd_base(i) + regs::sd::STS.offset, SD_INT_MASK);
        }
        // "clear interrupt status register"
        self.hda.write(
            SOF_HDA_INTSTS,
            Intctl(regs::INT_CTRL_EN | regs::INT_ALL_STREAM),
        );
        if self.cfg.interrupts {
            let both = regs::INT_CTRL_EN | regs::INT_GLOBAL_EN;
            update32(&self.hda, Reg::new(SOF_HDA_INTCTL.offset), both, both)?;
        }
        Ok(())
    }

    fn streams(&self) -> u8 {
        self.detected.num_capture + self.detected.num_playback
    }

    // ------------------------------------------------------------------
    // Boot
    // ------------------------------------------------------------------

    /// `snd_sof_run_firmware()` on an HD Audio DSP: power the DSP into a
    /// clean state (`pre_fw_run`), copy `image`'s payload into `loader`
    /// and run the code loader (`hda_dsp_cl_boot_firmware[_iccmax]()`:
    /// up to `retries.boot_attempts` ROM inits, the download, the stream
    /// cleanup), wait for `FW_READY` and read what it says, then
    /// `post_fw_run` and, for IPC4, the firmware configuration. A boot
    /// from [`State::Crashed`] or [`State::Off`] is the recovery for
    /// [`Escalation::Reboot`].
    pub async fn boot<H, C, D>(
        &mut self,
        hal: &H,
        pci: &C,
        loader: &mut CodeLoader<D>,
        image: &Image<'_>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
        D: DmaBuffer,
    {
        if matches!(self.state, State::New | State::Failed) {
            return Err(Invalid::NotProbed.into());
        }
        let want = match self.cfg.ipc {
            IpcType::Ipc3 => ImageKind::Ipc3,
            IpcType::Ipc4 => ImageKind::Ipc4,
        };
        if image.kind != want {
            return Err(Invalid::ImageKind.into());
        }
        if self.chip().iccmax && !loader.has_iccmax() {
            return Err(Invalid::BufferTooSmall {
                need: loader::ICCMAX_BYTES,
                have: 0,
            }
            .into());
        }
        if image.payload.len() < 2 || image.payload.len() > u32::MAX as usize {
            return Err(Invalid::EmptyPayload.into());
        }
        self.detected.lpro = image.lpro;
        self.start_boot(hal);
        let r = self.boot_loaded(hal, pci, loader, image.payload).await;
        self.finish_boot(hal, r)
    }

    /// `hda_dsp_boot_imr()`: restart a firmware that persisted in IMR
    /// (`cl_init` with `imr_boot`, no download). Only after a first boot
    /// on a firmware that allows it ([`Detected::imr_supported`]).
    pub async fn boot_imr<H, C>(&mut self, hal: &H, pci: &C) -> Result<()>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
    {
        if !matches!(self.state, State::Off | State::Crashed) || !self.detected.imr_supported {
            return Err(Unsupported::ImrBoot.into());
        }
        let libraries = self.detected.libraries;
        self.start_boot(hal);
        let r = self.boot_from_imr(hal, pci).await;
        if r.is_ok() && self.detected.fw.lib_restored {
            self.detected.libraries = libraries;
        }
        self.finish_boot(hal, r)
    }

    fn start_boot<H: Diag + ?Sized>(&mut self, hal: &H) {
        lifecycle::enter(hal, &mut self.state, State::Booting);
        self.channel.reset(self.chip().mailbox_uplink());
        self.detected.crash = None;
        self.detected.d0i3 = false;
        self.detected.fw = Firmware::default();
        self.detected.libraries = 0;
        self.detected.booted_from_imr = false;
    }

    fn finish_boot<H: Diag + ?Sized>(&mut self, hal: &H, r: Result<()>) -> Result<()> {
        let r = r.map_err(|e| self.gone_or(e));
        let to = match r {
            Ok(()) => State::Running,
            Err(Error::Device(Fault::Panic(_) | Fault::Exception)) => State::Crashed,
            Err(_) => State::Failed,
        };
        if self.state != to {
            lifecycle::enter(hal, &mut self.state, to);
        }
        r
    }

    async fn boot_loaded<H, C, D>(
        &mut self,
        hal: &H,
        pci: &C,
        loader: &mut CodeLoader<D>,
        payload: &[u8],
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
        D: DmaBuffer,
    {
        self.pre_fw_run(hal, pci).await?;
        if matches!(self.chip().boot, Boot::SklClDma) {
            self.skl_run(hal, loader, payload).await?;
        } else {
            self.run(hal, loader, payload).await?;
        }
        self.after_run(hal, pci).await
    }

    async fn boot_from_imr<H, C>(&mut self, hal: &H, pci: &C) -> Result<()>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
    {
        self.pre_fw_run(hal, pci).await?;
        self.detected.boot_attempts = 1;
        self.detected.booted_from_imr = true;
        self.cl_init(hal, 0, true).await?;
        self.after_run(hal, pci).await
    }

    /// The boot after the download: `FW_READY`, `post_fw_run`, and the
    /// IPC4 post-boot query.
    async fn after_run<H, C>(&mut self, hal: &H, pci: &C) -> Result<()>
    where
        H: Hal + ?Sized,
        C: PciConfig + ?Sized,
    {
        self.wait_fw_ready(hal).await?;
        self.post_fw_run(hal, pci).await?;
        self.channel.booted = true;
        // The state is Running from here for the IPC wrapper.
        lifecycle::enter(hal, &mut self.state, State::Running);
        if matches!(self.cfg.ipc, IpcType::Ipc4) {
            self.query_fw_config(hal).await?;
        }
        Ok(())
    }

    /// `hda_dsp_pre_fw_run()` / `mtl_dsp_pre_fw_run()`.
    async fn pre_fw_run<H, C>(&mut self, hal: &H, pci: &C) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        C: PciConfig + ?Sized,
    {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        match chip.boot {
            Boot::Cavs | Boot::SklClDma => {
                // "Power down DSP if left enabled to ensure a clean boot state."
                if dsp::is_enabled(&self.dsp, chip.host_managed_cores_mask)? {
                    let r = dsp::reset_power_down(
                        hal,
                        &self.dsp,
                        chip,
                        chip.host_managed_cores_mask,
                        &t,
                    )
                    .await;
                    hw::ignore(hal, Wait::CorePowerDown(chip.host_managed_cores_mask), r);
                }
                self.clock_power_gating(pci, false)?;
            }
            Boot::Ace { pwrctl, pwrsts } => {
                if dsp::ace_subsystem_on(&self.dsp)? {
                    let r = dsp::ace_power_down(hal, &self.dsp, &t).await;
                    hw::ignore(hal, Wait::Subsystem, r);
                }
                dsp::ace_power_up(hal, &self.dsp, pwrctl, pwrsts, &t).await?;
            }
        }
        self.detected.cores = 0;
        Ok(())
    }

    /// `hda_dsp_ctrl_clock_power_gating()`: DSP clock gating
    /// (`PCI_CGCTL`), DMI L1 (`EM2`, re-enabled only if no stream forbade
    /// it), DSP power gating (`PCI_PGCTL`).
    fn clock_power_gating<C: PciConfig + ?Sized>(&self, pci: &C, enable: bool) -> Result<()> {
        pci_update(
            pci,
            pcicfg::PCI_CGCTL,
            pcicfg::PCI_CGCTL_ADSPDCGE,
            if enable {
                pcicfg::PCI_CGCTL_ADSPDCGE
            } else {
                0
            },
        );
        if !enable || !self.detected.l1_disabled {
            update32(
                &self.hda,
                Reg::new(regs::HDA_VS_INTEL_EM2.offset),
                regs::Em2::L1SEN.mask(),
                if enable { regs::Em2::L1SEN.mask() } else { 0 },
            )?;
        }
        pci_update(
            pci,
            pcicfg::PCI_PGCTL,
            pcicfg::PCI_PGCTL_ADSPPGD,
            if enable { 0 } else { pcicfg::PCI_PGCTL_ADSPPGD },
        );
        Ok(())
    }

    /// `hda_dsp_cl_boot_firmware[_iccmax]()`: prepare the streams, init the
    /// ROM (up to `boot_attempts` times), download, clean up (always; the
    /// first error wins), and on failure disable the DSP
    /// (`hda_dsp_ctrl_ppcap_enable(false)`).
    async fn run<H, D>(&mut self, hal: &H, loader: &mut CodeLoader<D>, payload: &[u8]) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let chip = self.chip();
        if self.detected.num_playback == 0 {
            return Err(Invalid::NoStream.into());
        }
        let caps = StreamCaps {
            pp: self.detected.caps.pp,
            spib: self.detected.caps.spib,
        };
        let cl = HostStream::first_playback(self.detected.num_capture);
        let ic = HostStream::first_capture();
        let iccmax = chip.iccmax && self.detected.num_capture > 0;
        // The memory first: the payload (`memcpy(cl_dmab.area, ..)`) and the
        // BDLs, handed to the device and fenced before any register below
        // can start a DMA.
        loader.load(payload)?;
        let plan = loader.write_bdl()?;
        let ic_plan = if iccmax {
            loader.write_iccmax_bdl().transpose()?
        } else {
            None
        };
        hal.fence(Fence::DmaWrite);
        let mut gb = None;
        if let (Some(p), Some(addr)) = (ic_plan, loader.iccmax_bdl_addr()) {
            if !chip.ip.is_ace() {
                loader::forbid_l1(&self.hda)?;
                self.detected.l1_disabled = true;
            }
            gb = Some(loader::iccmax_start(&self.hda, caps, ic, &p, addr)?);
        }
        if !chip.ip.is_ace() {
            loader::forbid_l1(&self.hda)?;
            self.detected.l1_disabled = true;
        }
        let size = loader.loaded() as u32;
        let r = self
            .download(hal, caps, cl, &plan, loader.bdl_addr(), size)
            .await;
        let c = loader::cleanup(&self.hda, caps, cl, false);
        let c = c.and_then(|()| match gb {
            Some(g) => {
                let c = loader::cleanup(&self.hda, caps, ic, true);
                loader::iccmax_restore(&self.hda, g);
                c
            }
            None => Ok(()),
        });
        let r = r.and(c);
        if r.is_err()
            && let Some(pp_at) = caps.pp
        {
            hw::ignore(
                hal,
                Wait::RomInit,
                update32(
                    &self.hda,
                    Reg::new(pp_at as usize + pp::PPCTL.offset),
                    Ppctl::GPROCEN.mask(),
                    0,
                ),
            );
        }
        r
    }

    /// `hda_dsp_cl_boot_firmware_skl()`: the one-entry BDL over the
    /// code-loader buffer, up to `retries.skl_init_attempts`
    /// `cl_dsp_init_skl()`s, the download a buffer at a time
    /// (`cl_copy_fw_skl()`), the `FW_ENTERED` wait, then the stream
    /// stopped and cleaned up whatever happened (the first error wins). A
    /// failed copy also powers the init core down.
    async fn skl_run<H, D>(
        &mut self,
        hal: &H,
        loader: &mut CodeLoader<D>,
        payload: &[u8],
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        let bufsize = loader.write_skl_bdl()?;
        // The BDL is the device's before any register can start the DMA.
        hal.fence(Fence::DmaWrite);
        // "retry enabling core and ROM load. seemed to help"
        let attempts = self.cfg.retries.skl_init_attempts.max(1);
        let mut last = Ok(());
        for i in 1..=attempts {
            self.detected.boot_attempts = i;
            last = self.skl_cl_init(hal, loader.bdl_addr(), bufsize).await;
            if last.is_ok() || matches!(last, Err(Error::Gone)) {
                break;
            }
            log!(
                hal,
                Debug,
                "core enable/ROM load failed: {}/{}",
                i,
                attempts
            );
        }
        last?;
        let copied = self.skl_copy(hal, loader, payload, bufsize).await;
        let entered = match copied {
            Ok(()) => wait::field(
                hal,
                Wait::FwEntered,
                &self.dsp,
                chip.rom_status_reg,
                fsr::STATE,
                fsr::STATE_FW_ENTERED,
                t.fw_entered,
            )
            .await
            .map(|_| ())
            .map_err(Error::from),
            Err(e) => {
                // "power down DSP"
                let m = chip.init_core_mask;
                let r = dsp::reset_power_down(hal, &self.dsp, chip, m, &t).await;
                hw::ignore(hal, Wait::CorePowerDown(m), r);
                Err(e)
            }
        };
        // cl_skl_cldma_stream_run(false), cl_cleanup_skl(): both void.
        let r = cldma::stream_run(hal, &self.dsp, false, t.cl_dma_run).await;
        hw::ignore(hal, Wait::StreamRun, r);
        let r = cldma::cleanup(hal, &self.dsp, &t).await;
        hw::ignore(hal, Wait::StreamRun, r);
        entered?;
        self.detected.cores |= chip.init_core_mask;
        Ok(())
    }

    /// `cl_dsp_init_skl()`: the init core (re)started, the code-loader DMA
    /// set up, the IPC interrupts, and the ROM at `INIT_DONE`. On failure
    /// the DMA is cleaned up and the core powered down.
    async fn skl_cl_init<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        bdl_addr: u64,
        bufsize: u32,
    ) -> Result<()> {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        let res = self.skl_cl_init_steps(hal, bdl_addr, bufsize).await;
        if res.is_err() && !matches!(res, Err(Error::Gone)) {
            let cleaned = cldma::cleanup(hal, &self.dsp, &t).await;
            hw::ignore(hal, Wait::StreamRun, cleaned);
            let core = chip.init_core_mask;
            let down = dsp::reset_power_down(hal, &self.dsp, chip, core, &t).await;
            hw::ignore(hal, Wait::CorePowerDown(core), down);
        }
        res
    }

    async fn skl_cl_init_steps<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        bdl_addr: u64,
        bufsize: u32,
    ) -> Result<()> {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        let m = chip.init_core_mask;
        // "check if the init_core is already enabled, if yes, reset and make
        // it run, if not, powerdown and enable it again."
        if dsp::is_enabled(&self.dsp, m)? {
            dsp::stall_reset(hal, &self.dsp, m, &t).await?;
            dsp::run(hal, &self.dsp, m, &t).await?;
        } else {
            dsp::reset_power_down(hal, &self.dsp, chip, m, &t).await?;
            dsp::enable(hal, &self.dsp, chip, m, &t).await?;
        }
        // cl_stream_prepare_skl(): one fragment
        cldma::setup(hal, &self.dsp, bdl_addr, bufsize, 1, &t).await?;
        if self.cfg.interrupts {
            // "enable the interrupt", "enable IPC DONE/BUSY interrupt"
            let ipc = regs::Adspi::IPC.mask();
            update32(
                &self.dsp,
                Reg::new(regs::HDA_DSP_REG_ADSPIC.offset),
                ipc,
                ipc,
            )?;
            let ctl = Reg::<u32>::new(chip.ipc.ctl().offset);
            let done = regs::Hipcctl::DONE.mask();
            let busy = regs::Hipcctl::BUSY.mask();
            update32(&self.dsp, ctl, done, done)?;
            update32(&self.dsp, ctl, busy, busy)?;
        }
        // "polling the ROM init status information."
        self.rom_state(hal, false).await
    }

    /// `cl_copy_fw_skl()` / `cl_skl_cldma_copy_to_buf()`: each fill copied
    /// into the buffer, fenced and handed to the DMA; every fill but the
    /// last waits for the DMA to take it.
    async fn skl_copy<H, D>(
        &self,
        hal: &H,
        loader: &mut CodeLoader<D>,
        payload: &[u8],
        bufsize: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let t = self.cfg.timeouts;
        let total = u32::try_from(payload.len()).map_err(|_| Invalid::EmptyPayload)?;
        let mut done = 0;
        while let Some(c) = bdl::skl_chunk(total, done, bufsize) {
            loader.fill(&payload[c.offset as usize..][..c.len as usize])?;
            hal.fence(Fence::DmaWrite);
            cldma::hand_over(hal, &self.dsp, c.len, c.last, &t).await?;
            if c.last {
                break;
            }
            cldma::wait_buffer(hal, &self.dsp, t.cl_dma).await?;
            done += c.len;
        }
        Ok(())
    }

    /// `hda_cl_prepare()`'s programming, the ROM init attempts, and
    /// `hda_cl_copy_fw()`.
    async fn download<H>(
        &mut self,
        hal: &H,
        caps: StreamCaps,
        cl: HostStream,
        plan: &crate::wire::bdl::ClPlan,
        bdl_addr: u64,
        size: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
    {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        let prepared = loader::hw_params(
            hal,
            &self.hda,
            caps,
            cl,
            plan,
            bdl_addr,
            size,
            chip.quirks,
            &t,
        )
        .await?;
        self.detected.fifo_size = prepared.fifo_size;
        loader::spib_config(&self.hda, caps, cl, Some(size))?;
        // "try ROM init a few times before giving up"
        let mut last = Ok(());
        let attempts = self.cfg.retries.boot_attempts.max(1);
        for i in 1..=attempts {
            self.detected.boot_attempts = i;
            last = self.cl_init(hal, cl.tag, false).await;
            if last.is_ok() || matches!(last, Err(Error::Gone)) {
                break;
            }
            log!(hal, Debug, "boot iteration failed: {}/{}", i, attempts);
        }
        last?;
        // hda_cl_copy_fw()
        loader::start(&self.hda, cl)?;
        let entered = wait::field(
            hal,
            Wait::FwEntered,
            &self.dsp,
            chip.rom_status_reg,
            fsr::STATE,
            fsr::STATE_FW_ENTERED,
            t.fw_entered,
        )
        .await;
        let stopped = loader::stop(hal, &self.hda, cl, &t).await;
        entered?;
        stopped
    }

    /// `cl_dsp_init()` (cAVS) / `mtl_dsp_cl_init()` (ACE): the purge
    /// request to the ROM, the cores up, the ROM's acknowledgement, the
    /// interrupts, and the ROM init state (`FW_ENTERED` for an IMR boot).
    /// On failure the cores go down again.
    async fn cl_init<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        stream_tag: u8,
        imr: bool,
    ) -> Result<()> {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        let r = match chip.boot {
            Boot::Cavs => self.cavs_cl_init(hal, stream_tag, imr).await,
            Boot::Ace { .. } => self.ace_cl_init(hal, stream_tag, imr).await,
            Boot::SklClDma => return Err(Unsupported::ImrBoot.into()),
        };
        if r.is_err() && !matches!(r, Err(Error::Gone)) {
            if chip.ip.is_ace() {
                let a = dsp::ace_interrupts(hal, &self.dsp, false, &t).await;
                hw::ignore(hal, Wait::IrqEnable, a);
                let b = dsp::ace_primary_down(hal, &self.dsp, &t).await;
                hw::ignore(hal, Wait::PrimaryCore, b);
            } else {
                let m = chip.host_managed_cores_mask;
                let b = dsp::reset_power_down(hal, &self.dsp, chip, m, &t).await;
                hw::ignore(hal, Wait::CorePowerDown(m), b);
            }
        }
        r
    }

    async fn cavs_cl_init<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        stream_tag: u8,
        imr: bool,
    ) -> Result<()> {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        // step 1: power up corex
        dsp::power_up(hal, &self.dsp, chip.host_managed_cores_mask, &t).await?;
        // hda_ssp_set_cbp_cfp()
        for i in 0..chip.ssp_count {
            update32(
                &self.dsp,
                chip.ssp_ssc1(i),
                regs::SSP_SET_CBP_CFP,
                regs::SSP_SET_CBP_CFP,
            )?;
        }
        // step 2: Send ROM_CONTROL command
        self.dsp
            .write(chip.ipc.req(), crate::ipc::rom_purge(stream_tag, imr));
        // step 3: unset core 0 reset state & unstall/run core 0
        dsp::run(hal, &self.dsp, chip.init_core_mask, &t).await?;
        // step 4: wait for IPC DONE bit from ROM
        self.rom_ack(hal).await?;
        // step 5: power down cores that are no longer needed
        dsp::reset_power_down(
            hal,
            &self.dsp,
            chip,
            chip.host_managed_cores_mask & !chip.init_core_mask,
            &t,
        )
        .await?;
        // step 6: enable IPC interrupts
        if self.cfg.interrupts {
            dsp::cavs_ipc_interrupts(&self.dsp, chip, true)?;
        }
        // step 7: wait for ROM init (or firmware entered, for IMR)
        self.rom_state(hal, imr).await?;
        self.detected.cores |= chip.init_core_mask;
        Ok(())
    }

    async fn ace_cl_init<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        stream_tag: u8,
        imr: bool,
    ) -> Result<()> {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        // step 1: purge FW request
        self.dsp
            .write(chip.ipc.req(), crate::ipc::rom_purge(stream_tag, imr));
        // step 2: power up primary core
        dsp::ace_primary_up(hal, &self.dsp, &t).await?;
        // step 3: wait for IPC DONE bit from ROM
        self.rom_ack(hal).await?;
        // step 4: enable interrupts
        if self.cfg.interrupts {
            dsp::ace_interrupts(hal, &self.dsp, true, &t).await?;
            dsp::ace_ipc_interrupts(&self.dsp, chip, true)?;
        }
        // step 7
        self.rom_state(hal, imr).await?;
        self.detected.cores = 1;
        Ok(())
    }

    /// Wait for the ROM's `DONE` on `ipc_ack`, then clear it ("set DONE
    /// bit to clear the reply IPC message").
    async fn rom_ack<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let chip = self.chip();
        let done = chip.ipc.ack_done();
        let ack = wait::until(hal, Wait::RomAck, self.cfg.timeouts.rom_ack, || match self
            .dsp
            .read(chip.ipc.ack())
        {
            u32::MAX => Some(Err(Error::Gone)),
            v if v & done == done => Some(Ok(v)),
            _ => None,
        })
        .await??;
        self.dsp.write(chip.ipc.ack(), ack | done);
        Ok(())
    }

    /// The `rom_status_reg` wait at the end of `cl_init`.
    async fn rom_state<H: Sleep + Diag + ?Sized>(&self, hal: &H, imr: bool) -> Result<()> {
        let chip = self.chip();
        let target = if imr {
            fsr::STATE_FW_ENTERED
        } else {
            fsr::STATE_INIT_DONE
        };
        wait::field(
            hal,
            Wait::RomInit,
            &self.dsp,
            chip.rom_status_reg,
            fsr::STATE,
            target,
            self.cfg.timeouts.rom_init(chip),
        )
        .await?;
        Ok(())
    }

    /// The boot wait for `FW_READY`, then `ipc3_fw_ready()` (version,
    /// ABI, the extended data and its windows) or `ipc4_fw_ready()` plus
    /// `sof_ipc4_init()`'s fixed windows.
    async fn wait_fw_ready<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let bound = self.cfg.timeouts.fw_ready;
        let Self { dsp, channel, .. } = self;
        let mut buf = [0u8; 64];
        let lib_restored = wait::until(hal, Wait::FwReady, bound, || {
            loop {
                match channel.poll(dsp, &mut buf) {
                    Ok(None) => return None,
                    Ok(Some(Inbound::FwReady { lib_restored })) => return Some(Ok(lib_restored)),
                    Ok(Some(Inbound::Panic(p))) => return Some(Err(p)),
                    Err(Error::Gone) => {
                        return Some(Err(Panic {
                            code: None,
                            oops_offset: None,
                        }));
                    }
                    // Notifications before FW_READY: nobody to tell; a
                    // malformed message was consumed.
                    Ok(Some(_)) | Err(_) => {}
                }
            }
        })
        .await?;
        let lib_restored = match lib_restored {
            Ok(l) => l,
            Err(p) => {
                if self.dsp.read(self.chip().ipc.target()) == u32::MAX {
                    return Err(Error::Gone);
                }
                self.detected.crash = Some(p);
                return Err(panic_error(p));
            }
        };
        let chip = self.chip();
        match self.cfg.ipc {
            IpcType::Ipc3 => self.ipc3_fw_ready()?,
            IpcType::Ipc4 => {
                self.detected.fw.lib_restored = lib_restored;
                self.channel.dsp_box = Mailbox {
                    offset: chip.mailbox_uplink(),
                    size: ipc4::MSG_MAX_SIZE as u32,
                };
                self.channel.host_box = Mailbox {
                    offset: chip.window(1),
                    size: ipc4::MSG_MAX_SIZE as u32,
                };
            }
        }
        Ok(())
    }

    /// `ipc3_fw_ready()` + `ipc3_fw_parse_ext_data()` + `ipc3_get_windows()`.
    fn ipc3_fw_ready(&mut self) -> Result<()> {
        let chip = self.chip();
        let at = chip.mailbox_uplink() as usize;
        let mb = MmioBytes::new(&self.dsp, at, 0x1000);
        let ready = FwReady::read(&mb, 0);
        if ready.hdr.size == u32::MAX {
            return Err(Error::Gone);
        }
        if !ready.version.abi.compatible_with(ipc3::ABI_VERSION) {
            return Err(Fault::Abi(ready.version.abi).into());
        }
        // The extended data: headers with cmd FW_READY, back to back.
        let mut off = FwReady::SIZE;
        let mut windows = [None; ipc3::MAX_WINDOWS];
        for _ in 0..8 {
            let hdr = CmdHdr::read(&mb, off);
            if hdr.cmd != ipc3::glb::FW_READY
                || (hdr.size as usize) < ipc3::ext::HDR_SIZE
                || off + hdr.size as usize > 0x1000
            {
                break;
            }
            if mb.u32_at(off + 8) == ipc3::ext::WINDOW {
                let n = mb.u32_at(off + 12);
                if n as usize > ipc3::MAX_WINDOWS {
                    return Err(Fault::Windows(ipc3::WindowError::TooMany(n)).into());
                }
                for (i, w) in windows.iter_mut().enumerate().take(n as usize) {
                    *w = Some(WindowElem::read(&mb, off + 16 + i * WindowElem::SIZE));
                }
            }
            off += hdr.size as usize;
        }
        let boxes = Boxes::from_windows(windows.iter().flatten().copied(), |id| chip.window_of(id))
            .map_err(|e| Error::Device(Fault::Windows(e)))?;
        self.channel.dsp_box = Mailbox {
            offset: boxes.dsp_box.0,
            size: boxes.dsp_box.1,
        };
        self.channel.host_box = Mailbox {
            offset: boxes.host_box.0,
            size: boxes.host_box.1,
        };
        self.detected.fw.ready = Some(ready);
        self.detected.fw.boxes = boxes;
        Ok(())
    }

    /// `hda_dsp_post_fw_run()` / `icl_dsp_post_fw_run()` /
    /// `mtl_dsp_post_fw_run()`: whether IMR boot is usable, ICL's HPRO
    /// core, and clock and power gating back on (cAVS).
    async fn post_fw_run<H, C>(&mut self, hal: &H, pci: &C) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        C: PciConfig + ?Sized,
    {
        let chip = self.chip();
        let t = self.cfg.timeouts;
        let persistent = self
            .detected
            .fw
            .ready
            .is_some_and(|r| r.flags & ipc3::info::D3_PERSISTENT != 0);
        if chip.ip.is_ace() {
            self.detected.imr_supported = true;
        } else if matches!(chip.boot, Boot::SklClDma) {
            // `hda_dsp_cl_boot_firmware_skl()` never boots from IMR.
            self.detected.imr_supported = false;
            self.clock_power_gating(pci, true)?;
        } else {
            self.detected.imr_supported =
                persistent || (matches!(self.cfg.ipc, IpcType::Ipc4) && chip.hpro_core.is_none());
            if let Some(core) = chip.hpro_core {
                // "power up core 3 and keep it in stall if HPRO is enabled"
                if !self.detected.lpro {
                    dsp::enable(hal, &self.dsp, chip, 1 << core, &t).await?;
                    self.detected.cores |= 1 << core;
                    dsp::stall(&self.dsp, 1 << core)?;
                }
            }
            self.clock_power_gating(pci, true)?;
        }
        Ok(())
    }

    /// `sof_ipc4_query_fw_configuration()`.
    async fn query_fw_config<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let mut buf = [0u8; 256];
        let n = self
            .ipc_raw(
                hal,
                Request::Ipc4 {
                    header: Header::fw_config(buf.len() as u32),
                    payload: &[],
                },
                &mut buf,
                &mut ignore_inbound,
            )
            .await?;
        self.detected.fw.config = Some(FwConfig::parse(&buf[..n]));
        Ok(())
    }

    // ------------------------------------------------------------------
    // IPC4 libraries
    // ------------------------------------------------------------------

    /// The library ids the firmware takes: `1..max_libraries()`
    /// (`MAX_LIBS_COUNT` from `FW_CONFIG`, 0 read as 1; at most
    /// [`MAX_LIBRARIES`] as the id is four bits of a module id).
    pub fn max_libraries(&self) -> u32 {
        self.detected
            .fw
            .config
            .and_then(|c| c.max_libs)
            .map_or(MAX_LIBRARIES, |m| m.clamp(1, MAX_LIBRARIES))
    }

    /// `sof_ipc4_load_library()`'s load step, `hda_dsp_ipc4_load_library()`:
    /// copy `lib`'s payload (parsed with its id by
    /// [`Ipc4Image::parse`](crate::wire::image::Ipc4Image::parse)) into
    /// `loader`, program the code-loader host stream, send
    /// `LOAD_LIBRARY_PREPARE` with the stream's DMA id (a firmware that
    /// does not know it answers "unsupported" and the load is single-step;
    /// otherwise wait for the firmware to set the stream's FIFO up), start
    /// the stream, send `LOAD_LIBRARY` with the DMA and library ids, stop
    /// the stream and clean it up whatever happened (the first error wins).
    ///
    /// A library the firmware already holds ([`Detected::libraries`]: loaded
    /// since the last boot, or restored with an IMR boot) is not sent again
    /// (Linux's `reload && booted_from_imr && libraries_restored` skip).
    pub async fn load_library<H, D>(
        &mut self,
        hal: &H,
        loader: &mut CodeLoader<D>,
        lib: &Ipc4Image<'_>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        if !matches!(self.cfg.ipc, IpcType::Ipc4) {
            return Err(Invalid::WrongIpc.into());
        }
        if matches!(self.chip().boot, Boot::SklClDma) {
            return Err(Unsupported::Library.into());
        }
        let (id, max) = (lib.lib_id, self.max_libraries());
        if id == 0 || id >= max {
            return Err(Invalid::LibraryId { id, max }.into());
        }
        if self.state != State::Running || self.detected.crash.is_some() {
            return Err(Invalid::NotRunning.into());
        }
        if self.detected.libraries & (1 << id) != 0 {
            return Ok(());
        }
        if self.detected.d0i3 {
            self.set_d0i3(hal, false).await?;
        }
        let r = self
            .load_library_inner(hal, loader, lib.payload(), id as u8)
            .await;
        let r = r.map_err(|e| self.gone_or(e));
        if r.is_ok() {
            self.detected.libraries |= 1 << id;
        }
        r
    }

    async fn load_library_inner<H, D>(
        &mut self,
        hal: &H,
        loader: &mut CodeLoader<D>,
        payload: &[u8],
        id: u8,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        if self.detected.num_playback == 0 {
            return Err(Invalid::NoStream.into());
        }
        let caps = StreamCaps {
            pp: self.detected.caps.pp,
            spib: self.detected.caps.spib,
        };
        let cl = HostStream::first_playback(self.detected.num_capture);
        // `memcpy(hda->cl_dmab.area, ..)` and the BDL, fenced before the
        // stream programming.
        loader.load(payload)?;
        let plan = loader.write_bdl()?;
        hal.fence(Fence::DmaWrite);
        if !self.chip().ip.is_ace() {
            loader::forbid_l1(&self.hda)?;
            self.detected.l1_disabled = true;
        }
        let size = loader.loaded() as u32;
        let r = self
            .library_stream(hal, caps, cl, &plan, loader.bdl_addr(), size, id)
            .await;
        // hda_cl_cleanup()
        let c = loader::cleanup(&self.hda, caps, cl, false);
        r.and(c)
    }

    /// `hda_cl_prepare()`, the two messages around `hda_cl_trigger()`.
    #[allow(clippy::too_many_arguments)]
    async fn library_stream<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        caps: StreamCaps,
        cl: HostStream,
        plan: &crate::wire::bdl::ClPlan,
        bdl_addr: u64,
        size: u32,
        id: u8,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let chip = self.chip();
        let prepared = loader::hw_params(
            hal,
            &self.hda,
            caps,
            cl,
            plan,
            bdl_addr,
            size,
            chip.quirks,
            &t,
        )
        .await?;
        self.detected.fifo_size = prepared.fifo_size;
        loader::spib_config(&self.hda, caps, cl, Some(size))?;
        // "msg.primary = hext_stream->hstream.stream_tag - 1"
        let dma_id = cl.tag - 1;
        let prepare = Request::Ipc4 {
            header: Header::load_library_prepare(dma_id),
            payload: &[],
        };
        match self
            .ipc_raw(hal, prepare, &mut [], &mut ignore_inbound)
            .await
        {
            Ok(_) => {
                // "Make sure that the FIFOS value is not 0 in SDxFIFOS"; a
                // timeout is only warned about.
                let w = Window::new(&self.hda, cl.sd());
                let r = wait::until(hal, Wait::LibraryFifo, t.fw_entered, || {
                    match w.read(regs::sd::FIFOSIZE) {
                        u16::MAX => Some(Err(Error::Gone)),
                        0 => None,
                        _ => Some(Ok(())),
                    }
                })
                .await;
                match r {
                    Ok(Err(e)) => return Err(e),
                    r => hw::ignore(hal, Wait::LibraryFifo, r),
                }
            }
            // -EOPNOTSUPP: "use single step library loading"
            Err(Error::Device(Fault::Ipc4Reply(s))) if s.class() == StatusClass::Unsupported => {}
            Err(e) => return Err(e),
        }
        loader::start(&self.hda, cl)?;
        let load = Request::Ipc4 {
            header: Header::load_library(dma_id, id),
            payload: &[],
        };
        let r = self
            .ipc_raw(hal, load, &mut [], &mut ignore_inbound)
            .await
            .map(|_| ());
        // "Stop the DMA channel"
        let s = loader::stop(hal, &self.hda, cl, &t).await;
        r.and(s)
    }

    // ------------------------------------------------------------------
    // IPC
    // ------------------------------------------------------------------

    /// Sync: put `req` in the host box and ring the doorbell, expecting
    /// up to `expect` reply payload bytes. `Ok(false)`: the doorbell is
    /// still busy; [`poll`](Self::poll) and try again.
    pub fn submit(&mut self, req: Request<'_>, expect: usize) -> Result<bool> {
        if self.state != State::Running || self.detected.crash.is_some() {
            return Err(Invalid::NotRunning.into());
        }
        self.channel.submit(&self.dsp, req, expect)
    }

    /// Sync: one step of the IPC IRQ thread; payloads land in `buf`. A
    /// [`Inbound::Panic`] is recorded ([`Detected::crash`]); the next
    /// control call moves the state to [`State::Crashed`].
    pub fn poll(&mut self, buf: &mut [u8]) -> Result<Option<Inbound>> {
        let r = self.channel.poll(&self.dsp, buf)?;
        if let Some(Inbound::Panic(p)) = r {
            self.detected.crash = Some(p);
            self.channel.abandon();
        }
        Ok(r)
    }

    /// `sof_ipc_tx_message()`: leave D0i3 if needed, send `req`, and wait
    /// for its reply under `timeouts.ipc`; the reply payload (up to
    /// `reply.len()` bytes) lands in `reply` and its length is returned.
    /// Notifications read meanwhile go to `deliver` with their payload.
    pub async fn ipc<H>(
        &mut self,
        hal: &H,
        req: Request<'_>,
        reply: &mut [u8],
        deliver: &mut impl FnMut(Inbound, &[u8]),
    ) -> Result<usize>
    where
        H: Sleep + Diag + ?Sized,
    {
        if self.detected.d0i3 {
            self.set_d0i3(hal, false).await?;
        }
        self.ipc_raw(hal, req, reply, deliver).await
    }

    /// `ipc_tx_msg_unlocked()` without the power-state step (the PM
    /// messages are sent this way, `no_pm`).
    async fn ipc_raw<H>(
        &mut self,
        hal: &H,
        req: Request<'_>,
        reply: &mut [u8],
        deliver: &mut impl FnMut(Inbound, &[u8]),
    ) -> Result<usize>
    where
        H: Sleep + Diag + ?Sized,
    {
        if self.detected.crash.is_some() && self.state != State::Crashed {
            lifecycle::enter(hal, &mut self.state, State::Crashed);
        }
        if self.state != State::Running {
            return Err(Invalid::NotRunning.into());
        }
        let t = self.cfg.timeouts;
        let expect = reply.len();
        let mut crash = None;
        let Self { dsp, channel, .. } = self;
        // Linux delays a message while the doorbell is busy until the
        // DONE interrupt; here: poll and retry under the IPC bound.
        let sent = wait::until(hal, Wait::TxBusy, t.ipc, || {
            match channel.submit(dsp, req, expect) {
                Ok(true) => return Some(Ok(())),
                Ok(false) => {}
                Err(e) => return Some(Err(e)),
            }
            loop {
                match channel.poll(dsp, reply) {
                    Ok(None) => return None,
                    Ok(Some(Inbound::Panic(p))) => {
                        crash = Some(p);
                        return Some(Err(Error::Device(panic_fault(p))));
                    }
                    Ok(Some(ev)) => deliver(ev, inbound_bytes(ev, reply)),
                    Err(e) => return Some(Err(e)),
                }
            }
        })
        .await;
        let r = match sent {
            Ok(Ok(())) => {
                wait::until(hal, Wait::Reply, t.ipc, || {
                    loop {
                        match channel.poll(dsp, reply) {
                            Ok(None) => return None,
                            Ok(Some(Inbound::Reply(r))) => return Some(Ok(r)),
                            Ok(Some(Inbound::Panic(p))) => {
                                crash = Some(p);
                                return Some(Err(Error::Device(panic_fault(p))));
                            }
                            Ok(Some(ev)) => deliver(ev, inbound_bytes(ev, reply)),
                            Err(e) => return Some(Err(e)),
                        }
                    }
                })
                .await
            }
            Ok(Err(e)) => Ok(Err(e)),
            Err(w) => Err(w),
        };
        let r = match r {
            Ok(Ok(reply)) => reply.result(),
            Ok(Err(e)) => Err(e),
            Err(w) => {
                self.channel.abandon();
                Err(w.into())
            }
        };
        let r = r.map_err(|e| self.gone_or(e));
        if let Err(Error::Device(Fault::Panic(_) | Fault::Exception)) = r {
            self.channel.abandon();
            self.detected.crash = crash.or(self.detected.crash).or(Some(Panic {
                code: None,
                oops_offset: None,
            }));
            lifecycle::enter(hal, &mut self.state, State::Crashed);
        }
        r
    }

    // ------------------------------------------------------------------
    // D0i3
    // ------------------------------------------------------------------

    /// `hda_dsp_update_d0i3c_register()`: wait for `CIP` clear, set `I3`
    /// to `on`, settle, wait for `CIP` again, check.
    async fn update_d0i3c<H: Sleep + Diag + ?Sized>(&self, hal: &H, on: bool) -> Result<()> {
        let Some(reg) = self.chip().d0i3 else {
            return Err(Unsupported::D0i3.into());
        };
        let t = &self.cfg.timeouts;
        wait::bit(hal, Wait::D0i3, &self.hda, reg, D0i3c::CIP, false, t.d0i3).await?;
        let old = self.hda.read(reg);
        let new = old.with(D0i3c::I3, u8::from(on));
        if new != old {
            self.hda.write(reg, new);
        }
        delay(hal, t.d0i3_settle).await;
        wait::bit(hal, Wait::D0i3, &self.hda, reg, D0i3c::CIP, false, t.d0i3).await?;
        let v = self.hda.read(reg);
        if v.is_set(D0i3c::I3) != on {
            return Err(Fault::D0i3Mismatch { d0i3c: v.0 }.into());
        }
        Ok(())
    }

    /// `hda_dsp_set_D0_state()`: `D0I3C`, then the `PM_GATE` message
    /// (IPC3; compact on cAVS 1.8+) or `MOD_SET_D0IX` (IPC4) with Linux's
    /// flags; if the message fails the register is reverted.
    pub async fn set_d0i3<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, on: bool) -> Result<()> {
        let r = self.set_d0i3_inner(hal, on).await;
        r.map_err(|e| self.gone_or(e))
    }

    async fn set_d0i3_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, on: bool) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::NotRunning.into());
        }
        if self.detected.d0i3 == on {
            return Ok(());
        }
        // "Trace DMA need to be disabled when the DSP enters D0I3" (no
        // trace here); "prevent power gating in D0I0".
        let flags = if on {
            ipc3::pm_flags::NO_DMA_TRACE
        } else {
            ipc3::pm_flags::PPG
        };
        self.update_d0i3c(hal, on).await?;
        let gate = ipc3::pm_gate(flags);
        let req = match self.cfg.ipc {
            IpcType::Ipc3 => Request::Ipc3(&gate),
            IpcType::Ipc4 => Request::Ipc4 {
                header: Header::set_d0ix(flags),
                payload: &[],
            },
        };
        let r = self.ipc_raw(hal, req, &mut [], &mut ignore_inbound).await;
        if let Err(e) = r {
            // "fallback to the previous register value"
            let back = self.update_d0i3c(hal, !on).await;
            hw::ignore(hal, Wait::D0i3, back);
            return Err(e);
        }
        self.detected.d0i3 = on;
        Ok(())
    }

    // ------------------------------------------------------------------
    // Crash decode, power down
    // ------------------------------------------------------------------

    /// `hda_dsp_get_state()`: the ROM status register and its error code.
    pub fn rom_status(&self) -> RomState {
        let chip = self.chip();
        RomState {
            fsr: Fsr(self.dsp.read(chip.rom_status_reg)),
            error: RomError(self.dsp.read(chip.rom_error_reg())),
            family: chip.ip.rom_family(),
        }
    }

    /// `hda_dsp_dump()`: the ROM state, and for IPC3 the oops, panic info
    /// and stack from the exception window (`dsp_oops_offset`, or the
    /// panic message's offset when the firmware never said); for IPC4 the
    /// extended ROM status.
    pub fn crash_report(&self) -> CrashReport {
        let chip = self.chip();
        let mut r = CrashReport {
            rom: self.rom_status(),
            oops: None,
            panic: None,
            stack: [0; oops::STACK_WORDS],
            ext_rom_status: [0; 8],
        };
        for (i, w) in r.ext_rom_status.iter_mut().enumerate() {
            *w = self.dsp.read32(chip.rom_status_reg.offset + 4 * i);
        }
        if !matches!(self.cfg.ipc, IpcType::Ipc3) {
            return r;
        }
        let at = match self.detected.fw.boxes.exception {
            0 => self.detected.crash.and_then(|p| p.oops_offset),
            x => Some(x),
        };
        let Some(at) = at else {
            return r;
        };
        let mb = MmioBytes::new(&self.dsp, at as usize, 0x1000);
        let o = XtensaOops::read(&mb, 0);
        if o.arch == u32::MAX {
            return r;
        }
        r.oops = Some(o);
        if o.is_sane() {
            let p = o.totalsize as usize;
            r.panic = Some(PanicInfo::read(&mb, p));
            for (i, w) in r.stack.iter_mut().enumerate() {
                *w = mb.u32_at(p + oops::PANIC_INFO_SIZE + 4 * i);
            }
        }
        r
    }

    /// `hda_dsp_remove()`'s DSP half and `hda_dsp_ctrl_stop_chip()`: IPC
    /// and processing-pipe interrupts off, the DSP powered down (errors
    /// ignored: "the DSP will be disabled anyway"), the processing pipe
    /// off, stream and controller interrupts off and cleared.
    pub async fn power_down<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if matches!(self.state, State::New) {
            return Err(Invalid::NotProbed.into());
        }
        let chip = self.chip();
        let t = self.cfg.timeouts;
        if chip.ip.is_ace() {
            hw::ignore(
                hal,
                Wait::IrqEnable,
                dsp::ace_ipc_interrupts(&self.dsp, chip, false),
            );
            let r = dsp::ace_interrupts(hal, &self.dsp, false, &t).await;
            hw::ignore(hal, Wait::IrqEnable, r);
        } else {
            let r = dsp::cavs_ipc_interrupts(&self.dsp, chip, false);
            hw::ignore(hal, Wait::IrqEnable, r);
        }
        let pp_ctl = self
            .detected
            .caps
            .pp
            .map(|a| Reg::<u32>::new(a as usize + pp::PPCTL.offset));
        if let Some(r) = pp_ctl {
            hw::ignore(
                hal,
                Wait::IrqEnable,
                update32(&self.hda, r, Ppctl::PIE.mask(), 0),
            );
        }
        let both = regs::INT_CTRL_EN | regs::INT_GLOBAL_EN;
        update32(&self.hda, Reg::new(SOF_HDA_INTCTL.offset), both, 0)?;
        let r = if chip.ip.is_ace() {
            dsp::ace_power_down(hal, &self.dsp, &t).await
        } else {
            let m = chip.host_managed_cores_mask;
            dsp::reset_power_down(hal, &self.dsp, chip, m, &t).await
        };
        hw::ignore(hal, Wait::CorePowerDown(chip.host_managed_cores_mask), r);
        if let Some(r) = pp_ctl {
            update32(&self.hda, r, Ppctl::GPROCEN.mask(), 0)?;
        }
        // hda_dsp_ctrl_stop_chip()
        for i in 0..self.streams() {
            let ctl = Reg::<u32>::new(regs::sd_base(i));
            update32(&self.hda, ctl, SD_INT_MASK as u32, 0)?;
        }
        update32(
            &self.hda,
            Reg::new(SOF_HDA_INTCTL.offset),
            regs::INT_ALL_STREAM,
            0,
        )?;
        for i in 0..self.streams() {
            self.hda
                .write8(regs::sd_base(i) + regs::sd::STS.offset, SD_INT_MASK);
        }
        self.hda.write(SOF_HDA_WAKESTS, regs::WAKESTS_INT_MASK);
        self.hda.write(
            SOF_HDA_INTSTS,
            Intctl(regs::INT_CTRL_EN | regs::INT_ALL_STREAM),
        );
        self.detected.cores = 0;
        self.detected.d0i3 = false;
        self.channel.reset(chip.mailbox_uplink());
        lifecycle::enter(hal, &mut self.state, State::Off);
        Ok(())
    }

    /// An error seen while the device is gone is [`Error::Gone`]: a value
    /// read from a departed device (all ones in a mailbox, a status) can
    /// look like any fault, so a failure re-checks presence on `GCAP`.
    fn gone_or(&self, e: Error) -> Error {
        if matches!(e, Error::Gone) || self.hda.read(SOF_HDA_GCAP).is_all_ones() {
            Error::Gone
        } else {
            e
        }
    }

    /// Is the host doorbell busy (a message the firmware has not taken)?
    pub fn tx_busy(&self) -> Result<bool> {
        let v = self.dsp.read(self.chip().ipc.req());
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(v & IPC_BUSY != 0)
    }
}

/// The error a crash report becomes.
const fn panic_fault(p: Panic) -> Fault {
    match p.code {
        Some(c) => Fault::Panic(c),
        None => Fault::Exception,
    }
}

const fn panic_error(p: Panic) -> Error {
    Error::Device(panic_fault(p))
}

/// The bytes of `buf` an inbound event filled.
fn inbound_bytes(ev: Inbound, buf: &[u8]) -> &[u8] {
    let n = match ev {
        Inbound::Notification(
            crate::ipc::Notification::Ipc3 { len, .. } | crate::ipc::Notification::Ipc4 { len, .. },
        )
        | Inbound::Reply(
            crate::ipc::Reply::Ipc3 { len, .. } | crate::ipc::Reply::Ipc4 { len, .. },
        ) => len,
        Inbound::Panic(_) | Inbound::FwReady { .. } => 0,
    };
    &buf[..n.min(buf.len())]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ipc3::PanicCode;

    #[test]
    fn escalations() {
        use hw::error::Timeout;
        let t = |w| Error::Timeout {
            waiting_for: w,
            timeout: Timeout::new(ms(1)),
        };
        assert_eq!(escalation(&t(Wait::Reply)), Escalation::None);
        assert_eq!(escalation(&t(Wait::FwReady)), Escalation::Disable);
        assert_eq!(
            escalation(&Fault::Panic(PanicCode::Stack).into()),
            Escalation::Reboot
        );
        assert_eq!(escalation(&Fault::Exception.into()), Escalation::Reboot);
        assert_eq!(escalation(&Fault::Ipc3Reply(-22).into()), Escalation::None);
        assert_eq!(escalation(&Error::Gone), Escalation::None);
        assert_eq!(
            escalation(&Unsupported::Library.into()),
            Escalation::Disable
        );
    }

    #[test]
    fn rom_init_bound_is_the_chips() {
        let b = Timeouts::LINUX.rom_init(&crate::quirks::APL);
        assert_eq!(b.limit, ms(150));
        assert_eq!(Timeouts::LINUX.rom_init(&crate::quirks::MTL).limit, ms(300));
    }
}
