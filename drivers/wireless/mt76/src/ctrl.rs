//! The control path: [`Config`] (the chip row, timeouts, retry counts,
//! ring geometry), the lifecycle [`State`], and [`Controller`]: power
//! ownership, the WiFi subsystem reset, WFDMA bring-up and reset, the MCU
//! command channel (sync [`submit_mcu`](Controller::submit_mcu) /
//! [`poll_mcu`](Controller::poll_mcu) and the [`mcu`](Controller::mcu)
//! wrapper), ROM patch and RAM firmware download, recovery, and the
//! interrupt split ([`IrqHandle`]).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `mt7921_pci_probe()` up to `mt76_mmio_init()` (no I/O) |
//! | [`Controller::init_pci`] | `pcim_enable_device()`, `PCI_COMMAND_MEMORY`, `pci_set_master()` |
//! | [`Controller::power_on`] | `mt792xe_mcu_fw_pmctrl()`, `__mt792xe_mcu_drv_pmctrl()`, the chip id, `mt792x_wfsys_reset()`, the interrupt gates |
//! | [`Controller::dma_init`] | `mt7921_dma_init()`: `mt792x_dma_disable(force)`, the queues, `mt792x_dma_enable()` |
//! | [`Controller::mcu_init`] | `mt7921e_mcu_init()`: `mt7921e_driver_own()`, L0s, `mt792x_load_firmware()` |
//! | [`Controller::load_patch`] / [`load_ram`](Controller::load_ram) | `mt76_connac2_load_patch()` / `mt76_connac2_load_ram()` |
//! | [`Controller::submit_mcu`] / [`poll_mcu`](Controller::poll_mcu) / [`mcu`](Controller::mcu) | `mt76_mcu_skb_send_and_get_msg()`, `mt76_connac2_mcu_fill_message()`, `mt7921_mcu_rx_event()`, `mt7921_mcu_parse_response()` |
//! | [`Controller::reset`] / [`recover`](Controller::recover) | `mt7921e_mac_reset()` / `mt7921_mac_reset_work()` |
//! | [`Controller::reinit_if_needed`] | `mt792x_wpdma_reinit_cond()` |
//! | [`Controller::stop`] | `mt7921e_unregister_device()`'s hardware half |
//! | [`IrqHandle::take_irq`] / [`Controller::on_irq`] | `mt792x_irq_handler()` + `mt792x_irq_tasklet()` |

use core::time::Duration;

use hw::pci::{PciConfig, PciKey};
use hw::time::{ms, us};
use hw::wait::{self, Bound, Waited};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, Reg, Sleep, lifecycle, log};

use crate::chip::{Caps, Chip, Family};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::queue::{Event, EventRing, McuRing, RxRing, TxRing};
use crate::quirks;
use crate::regs::{
    self, ConnOnMisc, GloCfg, Lpctl, McuCmd, TopLpcr, WfdmaRst, WfsysRst, chip as chipaddr,
};
use crate::remap::Route;
use crate::wire::fw::{self, Download, Patch, Ram};
use crate::wire::mcu::{self, Answer, Class, Cmd, Rxd};

/// `MT_RX_BUF_SIZE`: the largest MCU event the channel copies out.
pub const EVENT_BUF: usize = 2048;

/// Every bounded wait and fixed delay, with Linux's values
/// (`mt792x_core.c`, `mt792x_dma.c`, `mt7921/pci_mcu.c`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `mt792xe_mcu_fw_pmctrl()`: `OWN_SYNC` set, 50 ms polled every
    /// 1 ms (`mt76_poll_msec_tick(.., 50, 1)`), per try.
    pub fw_own: Bound,
    /// `__mt792xe_mcu_drv_pmctrl()`: `OWN_SYNC` clear, 50 ms / 1 ms, per try.
    pub drv_own: Bound,
    /// `usleep_range(2000, 3000)` after `HOST_CLR_OWN` when ASPM is on.
    pub aspm_settle: Duration,
    /// `mt7921e_driver_own()`: `FW_OWN` clear, 500 ms polled every 10 ms.
    pub driver_own: Bound,
    /// `mt792x_wfsys_reset_default()`: `msleep(50)` with `SW_RST_B` low.
    pub wfsys_hold: Duration,
    /// `WFSYS_SW_INIT_DONE`, 500 ms / 10 ms.
    pub wfsys_init: Bound,
    /// `mt792x_dma_disable()`: both busy bits clear, 100 ms / 1 ms.
    pub dma_idle: Bound,
    /// `mt792x_load_firmware()`: `FW_PWR_ON`, 1 s / 10 ms (Linux warns).
    pub mcu_power_on: Bound,
    /// `FW_N9_RDY`, 1.5 s / 10 ms.
    pub n9_ready: Bound,
    /// An MCU response: the chip row's `mcu.timeout` (3 s for MT7921),
    /// polled every 100 µs (Linux sleeps on a wait queue).
    pub mcu: Bound,
    /// Room on an MCU ring. Linux fails a message that finds its ring
    /// full (`-ENOMEM`); here the sender waits this long first.
    pub mcu_ring: Bound,
    /// How often an MCU wait reads a register to notice a device that
    /// left the bus (the event rings are memory: a removed device simply
    /// stops answering). Not Linux's: it learns this from the AER path.
    pub presence: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        fw_own: Bound::new(ms(50), ms(1)),
        drv_own: Bound::new(ms(50), ms(1)),
        aspm_settle: ms(2),
        driver_own: Bound::new(ms(500), ms(10)),
        wfsys_hold: ms(50),
        wfsys_init: Bound::new(ms(500), ms(10)),
        dma_idle: Bound::new(ms(100), ms(1)),
        mcu_power_on: Bound::new(ms(1000), ms(10)),
        n9_ready: Bound::new(ms(1500), ms(10)),
        mcu: Bound::new(ms(3000), us(100)),
        mcu_ring: Bound::new(ms(100), us(100)),
        presence: ms(10),
    };
}

/// Every retry count, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `MT792x_DRV_OWN_RETRY_COUNT` (10): ownership handshake tries.
    pub own: u32,
    /// `mcu_ops->max_retry`: resends of a command whose response timed
    /// out (0 for MT7921, 1 for MT7915).
    pub mcu: u32,
    /// `mt7921_mac_reset_work()`: chip resets before "chip reset failed"
    /// (10).
    pub reset: u32,
}

impl Retries {
    /// The Linux values (MT7921).
    pub const LINUX: Self = Self {
        own: 10,
        mcu: 0,
        reset: 10,
    };
}

/// Who runs Linux's escalation ladder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// [`Controller::recover`] retries the reset up to `retries.reset`
    /// times, as `mt7921_mac_reset_work()` does.
    Linux,
    /// One reset per call; the caller decides what comes next.
    Manual,
}

/// The MCU rings' sizes and slots: the caller's buffers must hold them
/// ([`McuBuffers`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// `MT_MCUQ_WM` descriptors (`MT7921_TX_MCU_RING_SIZE`, 256).
    pub wm: u32,
    /// Bytes per WM staging slot: the largest command, descriptor
    /// included.
    pub wm_slot: usize,
    /// `MT_MCUQ_FWDL` descriptors (`MT7921_TX_FWDL_RING_SIZE`, 128).
    pub fwdl: u32,
    /// Bytes per download slot: the scatter chunk (4096 on PCIe).
    pub fwdl_slot: usize,
    /// `MT_RXQ_MCU` descriptors (`MT7921_RX_MCU_RING_SIZE`, 8).
    pub events: u32,
    /// `MT_RXQ_MCU_WA` descriptors (`MT7921_RX_MCU_WA_RING_SIZE`, 512).
    pub wa_events: u32,
    /// Bytes per event buffer (`MT_RX_BUF_SIZE`, 2048).
    pub event_buf: usize,
}

impl Geometry {
    /// Linux's sizes for `chip`, with 2 KiB command slots.
    #[must_use]
    pub const fn for_chip(chip: &Chip) -> Self {
        Self {
            wm: chip.layout.mcu_wm.size,
            wm_slot: 2048,
            fwdl: chip.layout.fwdl.size,
            fwdl_slot: fw::SCATTER_CHUNK,
            events: chip.layout.rx_mcu.size,
            wa_events: match chip.layout.rx_mcu_wa {
                Some(r) => r.size,
                None => 0,
            },
            event_buf: chip.layout.rx_buf as usize,
        }
    }
    /// Bytes each buffer of [`McuBuffers`] must hold, in field order.
    #[must_use]
    pub const fn sizes(&self) -> [usize; 8] {
        let d = crate::wire::DESC_SIZE;
        [
            self.wm as usize * d,
            self.wm as usize * self.wm_slot,
            self.fwdl as usize * d,
            self.fwdl as usize * self.fwdl_slot,
            self.events as usize * d,
            self.events as usize * self.event_buf,
            self.wa_events as usize * d,
            self.wa_events as usize * self.event_buf,
        ]
    }
}

/// The configuration a [`Controller`] is attached with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// What the function is.
    pub key: PciKey,
    /// The row the PCI table bound (refined at
    /// [`power_on`](Controller::power_on) into
    /// [`Detected::chip`]).
    pub chip: &'static Chip,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// Who runs the reset ladder.
    pub recovery: Recovery,
    /// Enable the device's interrupts (`MT_WFDMA0_HOST_INT_ENA`). Off, the
    /// caller polls ([`Controller::poll_mcu`], the data rings).
    pub interrupts: bool,
    /// ASPM is enabled on the link (`dev->aspm_supported`): the driver
    /// ownership handshake settles first.
    pub aspm: bool,
    /// The MCU rings.
    pub geometry: Geometry,
}

impl Config {
    /// Linux's defaults for a device in `mt7921_pci_device_table` or
    /// `mt7915_pci_device_table`; `None` when neither binds it. Callers
    /// write `Config::for_pci(PciKey::read_from(&cfg))`.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        quirks::board_for(key).map(|chip| Self::with_chip(key, chip))
    }

    /// Linux's defaults for `chip`.
    #[must_use]
    pub const fn with_chip(key: PciKey, chip: &'static Chip) -> Self {
        let mut timeouts = Timeouts::LINUX;
        timeouts.mcu = Bound::new(chip.mcu_timeout, us(100));
        let mut retries = Retries::LINUX;
        retries.mcu = chip.mcu_retries;
        Self {
            key,
            chip,
            timeouts,
            retries,
            recovery: Recovery::Linux,
            interrupts: true,
            aspm: false,
            geometry: Geometry::for_chip(chip),
        }
    }
}

/// The caller's memory for the MCU channel, one buffer per region (sizes
/// from [`Geometry::sizes`]). Descriptor rings 16-byte aligned and below
/// 4 GiB.
#[derive(Debug)]
pub struct McuBuffers<D> {
    /// `MT_MCUQ_WM` descriptors.
    pub wm_ring: D,
    /// Its staging slots.
    pub wm_msgs: D,
    /// `MT_MCUQ_FWDL` descriptors.
    pub fwdl_ring: D,
    /// Its staging slots.
    pub fwdl_msgs: D,
    /// `MT_RXQ_MCU` descriptors.
    pub event_ring: D,
    /// Its event buffers.
    pub event_bufs: D,
    /// `MT_RXQ_MCU_WA` descriptors and buffers (every chip of the family
    /// but MT7902).
    pub wa_events: Option<(D, D)>,
}

/// `enum mt76_state` as the transport goes through it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing touched.
    New,
    /// The driver owns the device and the WiFi subsystem was reset
    /// ([`Controller::power_on`]).
    Owned,
    /// The rings are programmed and the WFDMA runs; the MCU answers in
    /// its ROM ([`Controller::dma_init`]).
    DmaReady,
    /// `MT76_STATE_MCU_RUNNING`: the RAM firmware runs.
    Running,
    /// `MT76_RESET`: a reset is under way.
    Resetting,
    /// Stopped ([`Controller::stop`]).
    Stopped,
    /// A step failed or the device left the bus.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        Owned => Handoff,
        DmaReady => Configured,
        Running => Running,
        Resetting => Reset,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// The ROM patch as the download found it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PatchInfo {
    /// `hw_sw_ver` ("HW/SW Version").
    pub hw_sw_ver: u32,
    /// `build_date` ("Build Time").
    pub build_date: [u8; 16],
}

/// The RAM code as the download found it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RamInfo {
    /// `fw_ver` ("WM Firmware Version").
    pub fw_ver: [u8; 10],
    /// `build_date`.
    pub build_date: [u8; 15],
}

/// What the driver learns from the device at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// The row the chip id register named (`mt76_chip()`): an MT7920 or
    /// MT7902 can be told apart only this way.
    pub chip: &'static Chip,
    /// `mdev->rev`: chip id in 31:16, `MT_HW_REV` in 7:0.
    pub rev: u32,
    /// The patch downloaded; `None` when the ROM reported it already
    /// applied (`PATCH_IS_DL`) or before the download.
    pub patch: Option<PatchInfo>,
    /// The RAM code downloaded.
    pub ram: Option<RamInfo>,
    /// `dev->fw_assert`: the firmware sent a core dump since the last
    /// reset.
    pub fw_assert: bool,
}

/// The firmware files, as the caller's bytes (`request_firmware()` is
/// the caller's).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Firmware<'a> {
    /// The ROM patch ([`Chip::patch`]).
    pub patch: &'a [u8],
    /// The WM RAM code ([`Chip::ram_wm`]).
    pub ram: &'a [u8],
}

/// A command waiting for its answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pending {
    /// The command.
    pub cmd: Cmd,
    /// Its sequence.
    pub seq: u8,
}

/// What [`Controller::poll_mcu`] read from an MCU event ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inbound<'a> {
    /// The answer to the pending command, with the value
    /// `mcu_parse_response` returns, and the whole event.
    Response {
        /// The command it answers.
        cmd: Cmd,
        /// The parsed value.
        value: u32,
        /// The event header.
        rxd: Rxd,
        /// The event, header included.
        event: &'a [u8],
    },
    /// An event that looks like a response but answers nothing pending
    /// (a late answer, a command sent without waiting): Linux drops it.
    Stray {
        /// The header.
        rxd: Rxd,
        /// The event.
        event: &'a [u8],
    },
    /// An unsolicited event (the MAC layer's: scan done, beacon loss, ..).
    Unsolicited {
        /// The header.
        rxd: Rxd,
        /// The event.
        event: &'a [u8],
    },
    /// A core dump fragment: the firmware asserted
    /// ([`Detected::fw_assert`] is set). Feed it to a
    /// [`Coredump`](crate::wire::coredump::Coredump), then
    /// [`Controller::reset`].
    Coredump(&'a [u8]),
    /// A non-event packet on an event ring (transmit-free notification,
    /// transmit status): the MAC layer's.
    Packet(&'a [u8]),
    /// An event shorter than its header, or one the engine dropped or
    /// split: discarded, with its length.
    Malformed(usize),
}

/// What [`Controller::poll_one`] took, before it is lent out.
#[derive(Debug, Clone, Copy)]
enum Polled {
    Response {
        cmd: Cmd,
        value: u32,
        rxd: Rxd,
        len: usize,
    },
    Stray {
        rxd: Rxd,
        len: usize,
    },
    Unsolicited {
        rxd: Rxd,
        len: usize,
    },
    Coredump {
        len: usize,
    },
    Packet {
        len: usize,
    },
    Malformed {
        len: usize,
    },
}

/// What Linux does next after an error (`mt792x_reset()` and its
/// callers; `mt7915_reset()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing: the error concerns the call alone (a refused command, a
    /// bad argument) or the device is gone.
    None,
    /// The WFDMA lost its configuration: [`Controller::reinit_if_needed`].
    Reinit,
    /// `mt792x_reset()`: [`Controller::reset`] (WPDMA reset and firmware
    /// reload).
    Reset,
    /// MT7915 L1 system error recovery (`MT_MCU_CMD_STOP_DMA` ..): the
    /// handshake is not implemented here; the caller resets or gives up.
    Ser {
        /// `MT_MCU_CMD` as read.
        mcu_cmd: u32,
    },
    /// MT7915 firmware watchdog: `mt7915_mac_full_reset()`.
    FullRestart,
}

/// The pure decision behind Linux's error paths for `e` on `chip`.
#[must_use]
pub const fn escalation(e: &Error, chip: &Chip) -> Escalation {
    match e {
        Error::Gone
        | Error::Invalid(_)
        | Error::Unsupported(_)
        | Error::Device(Fault::Mcu { .. } | Fault::BadEvent { .. }) => Escalation::None,
        Error::Device(Fault::NeedReinit) => Escalation::Reinit,
        Error::Device(Fault::Ser { mcu_cmd }) => Escalation::Ser { mcu_cmd: *mcu_cmd },
        Error::Device(Fault::Watchdog { .. }) => Escalation::FullRestart,
        Error::Timeout {
            waiting_for: Wait::Response(_),
            ..
        } if matches!(chip.family, Family::Mt7915) => Escalation::FullRestart,
        Error::Timeout { .. } | Error::Device(_) => Escalation::Reset,
    }
}

// ---------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------

/// The interrupt side: masks, reads and acknowledges the interrupt
/// status (and `MT_MCU_CMD`). `Clone`, no `hal`.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    enable: Reg<u32>,
    status: Reg<u32>,
    mcu_cmd: Reg<McuCmd>,
    mask: u32,
}

/// What [`IrqHandle::take_irq`] read and acknowledged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// The status bits taken (within the enabled mask).
    pub status: u32,
    /// `MT_MCU_CMD` when `MT_INT_MCU_CMD` was among them, else 0.
    pub mcu_cmd: u32,
    /// The status register read all ones.
    pub gone: bool,
}

impl Irq {
    /// No interrupt of ours (`IRQ_NONE`).
    #[must_use]
    pub const fn is_none(&self) -> bool {
        self.status == 0 && !self.gone
    }
}

impl<M: Mmio> IrqHandle<M> {
    /// `mt792x_irq_handler()` + the read/acknowledge half of
    /// `mt792x_irq_tasklet()`: mask every source, read the status, write
    /// back what was set, and read and acknowledge `MT_MCU_CMD` if it
    /// fired. The sources stay masked until [`rearm`](Self::rearm).
    #[inline]
    pub fn take_irq(&self) -> Irq {
        self.regs.write(self.enable, 0);
        let s = self.regs.read(self.status);
        if s == u32::MAX {
            return Irq {
                status: 0,
                mcu_cmd: 0,
                gone: true,
            };
        }
        let s = s & self.mask;
        self.regs.write(self.status, s);
        let mut mcu_cmd = 0;
        if s & regs::int::MCU_CMD != 0 {
            let v = self.regs.read(self.mcu_cmd);
            self.regs.write(self.mcu_cmd, v);
            mcu_cmd = v.0;
        }
        Irq {
            status: s,
            mcu_cmd,
            gone: false,
        }
    }

    /// Unmask every source again (`mt76_connac_irq_enable()` of each poll
    /// completion, collapsed): call after draining the rings the
    /// interrupt named.
    #[inline]
    pub fn rearm(&self) {
        self.regs.write(self.enable, self.mask);
    }
}

/// What an interrupt asks of the owner ([`Controller::on_irq`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Work {
    /// Poll the data receive ring (`MT_RXQ_MAIN`; also on
    /// `MT_MCU_CMD_WAKE_RX_PCIE`).
    pub rx_data: bool,
    /// Poll the MCU event rings ([`Controller::poll_mcu`]).
    pub rx_events: bool,
    /// Reclaim the data transmit ring.
    pub tx_done: bool,
    /// An `MT_MCU_CMD` fault (MT7915-family chips).
    pub fault: Option<Fault>,
    /// The device is gone.
    pub gone: bool,
}

// ---------------------------------------------------------------------
// The controller
// ---------------------------------------------------------------------

/// The MCU channel: both command rings, both event rings, the sequence
/// counter, the command in flight and the event buffer it lends out.
#[derive(Debug)]
struct Channel<D> {
    wm: McuRing<D>,
    fwdl: McuRing<D>,
    events: EventRing<D>,
    wa_events: Option<EventRing<D>>,
    /// Extra buffers a chip without an MCU WA ring was given back.
    spare: Option<(D, D)>,
    /// `mcu.msg_seq`.
    counter: u32,
    pending: Option<Pending>,
    scratch: [u8; EVENT_BUF],
}

/// One MT7921-family function: the register handle, configuration,
/// lifecycle state, what was detected, and the MCU channel. The data
/// rings are separate values ([`TxRing`], [`RxRing`]) the data context
/// owns; bring-up and reset borrow them.
#[derive(Debug)]
pub struct Controller<M, D> {
    regs: M,
    cfg: Config,
    state: State,
    detected: Detected,
    ch: Channel<D>,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: keep the register handle, build the MCU rings over `bufs`
    /// (checking their geometry against `cfg.geometry`). Touches nothing.
    /// MT7915-family rows are refused (`Unsupported::BringUp`): their
    /// two-WFDMA bring-up is not implemented.
    pub fn new(regs: M, bufs: McuBuffers<D>, cfg: Config) -> Result<Self> {
        let chip = cfg.chip;
        if chip.family != Family::Mt792x || chip.remap.is_none() {
            return Err(Unsupported::BringUp { chip: chip.name }.into());
        }
        let g = cfg.geometry;
        let l = chip.layout;
        let wm = McuRing::new(bufs.wm_ring, bufs.wm_msgs, l.mcu_wm.regs(), g.wm, g.wm_slot)?;
        let fwdl = McuRing::new(
            bufs.fwdl_ring,
            bufs.fwdl_msgs,
            l.fwdl.regs(),
            g.fwdl,
            g.fwdl_slot,
        )?;
        let events = EventRing::new(
            bufs.event_ring,
            bufs.event_bufs,
            l.rx_mcu.regs(),
            g.events,
            g.event_buf,
        )?;
        let (wa_events, spare) = match (l.rx_mcu_wa, bufs.wa_events) {
            (Some(spec), Some((r, b))) => (
                Some(EventRing::new(r, b, spec.regs(), g.wa_events, g.event_buf)?),
                None,
            ),
            (Some(_), None) => return Err(Invalid::NoQueue.into()),
            (None, extra) => (None, extra),
        };
        Ok(Self {
            regs,
            cfg,
            state: State::New,
            detected: Detected {
                chip,
                rev: 0,
                patch: None,
                ram: None,
                fw_assert: false,
            },
            ch: Channel {
                wm,
                fwdl,
                events,
                wa_events,
                spare,
                counter: 0,
                pending: None,
                scratch: [0; EVENT_BUF],
            },
        })
    }

    /// The register handle.
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What was learnt at run time.
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The command in flight.
    pub const fn pending(&self) -> Option<Pending> {
        self.ch.pending
    }
    /// The pure escalation for `e` on this chip ([`escalation`]).
    pub const fn escalation(&self, e: &Error) -> Escalation {
        escalation(e, self.detected.chip)
    }

    /// Give the MCU buffers back.
    pub fn into_buffers(self) -> McuBuffers<D> {
        let (wm_ring, wm_msgs) = self.ch.wm.into_buffers();
        let (fwdl_ring, fwdl_msgs) = self.ch.fwdl.into_buffers();
        let (event_ring, event_bufs) = self.ch.events.into_buffers();
        let wa_events = match self.ch.wa_events {
            Some(r) => Some(r.into_buffers()),
            None => self.ch.spare,
        };
        McuBuffers {
            wm_ring,
            wm_msgs,
            fwdl_ring,
            fwdl_msgs,
            event_ring,
            event_bufs,
            wa_events,
        }
    }

    /// The interrupt side, for the IRQ context.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        let irq = self.detected.chip.irq;
        IrqHandle {
            regs: self.regs.clone(),
            enable: Reg::new(irq.enable),
            status: Reg::new(irq.status),
            mcu_cmd: Reg::new(irq.mcu_cmd),
            mask: irq.all(),
        }
    }

    /// `mt792x_irq_tasklet()`'s dispatch: which rings to poll, and for a
    /// chip whose `MT_MCU_CMD` reports firmware faults
    /// ([`Caps::MCU_CMD_SER`]), the fault (`mt7915_irq_tasklet()`).
    pub const fn on_irq(&self, irq: Irq) -> Work {
        let map = self.detected.chip.irq;
        let s = irq.status;
        let cmd = McuCmd(irq.mcu_cmd);
        let fault = if self.detected.chip.caps.contains(Caps::MCU_CMD_SER) {
            if irq.mcu_cmd & regs::MT_MCU_CMD_WDT_MASK != 0 {
                Some(Fault::Watchdog {
                    mcu_cmd: irq.mcu_cmd,
                })
            } else if irq.mcu_cmd & regs::MT_MCU_CMD_ERROR_MASK != 0 {
                Some(Fault::Ser {
                    mcu_cmd: irq.mcu_cmd,
                })
            } else {
                None
            }
        } else {
            None
        };
        Work {
            rx_data: s & map.rx_data != 0 || cmd.is_set(McuCmd::WAKE_RX_PCIE),
            rx_events: s & (map.rx_wm | map.rx_wm2) != 0,
            tx_done: s & map.tx_all != 0,
            fault,
            gone: irq.gone,
        }
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// `pcim_enable_device()` + "`PCI_COMMAND_MEMORY`" + `pci_set_master()`:
    /// memory decoding and bus mastering on.
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) {
        const PCI_COMMAND: u16 = 0x04;
        const MEMORY: u16 = 1 << 1;
        const MASTER: u16 = 1 << 2;
        let cmd = pci.read16(PCI_COMMAND);
        if cmd & (MEMORY | MASTER) != MEMORY | MASTER {
            pci.write16(PCI_COMMAND, cmd | MEMORY | MASTER);
        }
    }

    // ------------------------------------------------------------------
    // Chip-space access
    // ------------------------------------------------------------------

    /// `mt7921_reg_map_l1()`: point the L1 window at `addr` and return
    /// the window register for it; a fixed-map address is returned as is.
    fn chip_reg<T>(&self, addr: u32) -> Reg<T> {
        // Rows only exist for families with a remap.
        let Some(remap) = self.detected.chip.remap else {
            return Reg::new(0);
        };
        match crate::remap::route(&remap, addr) {
            Route::Bar(o) => Reg::new(o as usize),
            Route::L1 { base, offset } => {
                let r: Reg<u32> = Reg::new(remap.l1_reg as usize);
                let v = self.regs.read(r);
                self.regs.write(r, (v & !0xffff) | u32::from(base));
                // "use read to push write"
                let _ = self.regs.read(r);
                Reg::new(remap.l1_window as usize + usize::from(offset))
            }
            // "Access currently unsupported address": Linux uses offset 0.
            Route::Unmapped => Reg::new(0),
        }
    }

    fn chip_read(&self, addr: u32) -> Result<u32> {
        let r: Reg<u32> = self.chip_reg(addr);
        match self.regs.read(r) {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }

    fn present(&self) -> Result<()> {
        if self.regs.read(regs::MT_WFDMA0_GLO_CFG).is_all_ones() {
            Err(Error::Gone)
        } else {
            Ok(())
        }
    }

    // ------------------------------------------------------------------
    // Ownership and reset
    // ------------------------------------------------------------------

    /// `mt792xe_mcu_fw_pmctrl()`: hand the device to the firmware.
    async fn fw_own<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        for _ in 0..self.cfg.retries.own.max(1) {
            self.regs.write(
                regs::MT_CONN_ON_LPCTL,
                Lpctl(0).with(Lpctl::HOST_SET_OWN, 1),
            );
            match wait::bit(
                hal,
                Wait::FwOwn,
                &self.regs,
                regs::MT_CONN_ON_LPCTL,
                Lpctl::HOST_OWN_SYNC,
                true,
                t.fw_own,
            )
            .await
            {
                Ok(_) => return Ok(()),
                Err(Waited::Gone { .. }) => return Err(Error::Gone),
                Err(Waited::TimedOut { .. }) => {}
            }
        }
        log!(hal, Error, "firmware own failed");
        Err(Fault::Ownership.into())
    }

    /// `__mt792xe_mcu_drv_pmctrl()`: take the device back.
    async fn drv_own<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        for _ in 0..self.cfg.retries.own.max(1) {
            self.regs.write(
                regs::MT_CONN_ON_LPCTL,
                Lpctl(0).with(Lpctl::HOST_CLR_OWN, 1),
            );
            if self.cfg.aspm {
                hal.sleep(t.aspm_settle).await;
            }
            match wait::bit(
                hal,
                Wait::DrvOwn,
                &self.regs,
                regs::MT_CONN_ON_LPCTL,
                Lpctl::HOST_OWN_SYNC,
                false,
                t.drv_own,
            )
            .await
            {
                Ok(_) => return Ok(()),
                Err(Waited::Gone { .. }) => return Err(Error::Gone),
                Err(Waited::TimedOut { .. }) => {}
            }
        }
        log!(hal, Error, "driver own failed");
        Err(Fault::Ownership.into())
    }

    /// `mt7921e_driver_own()`: `MT_TOP_LPCR_HOST_BAND0` driver ownership.
    async fn driver_own<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let r: Reg<TopLpcr> = self.chip_reg(chipaddr::MT_TOP_LPCR_HOST_BAND0);
        self.regs.write(r, TopLpcr(0).with(TopLpcr::DRV_OWN, 1));
        wait::bit(
            hal,
            Wait::DriverOwn,
            &self.regs,
            r,
            TopLpcr::FW_OWN,
            false,
            self.cfg.timeouts.driver_own,
        )
        .await?;
        Ok(())
    }

    /// `mt792x_wfsys_reset_default()`: hold the WiFi subsystem in reset
    /// for 50 ms, release it, and wait for `WFSYS_SW_INIT_DONE`.
    async fn wfsys_reset<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let addr = self.detected.chip.wfsys_rst;
        let r: Reg<WfsysRst> = self.chip_reg(addr);
        let v = self.regs.read(r);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        self.regs.write(r, v.with(WfsysRst::SW_RST_B, 0));
        hal.sleep(t.wfsys_hold).await;
        let r: Reg<WfsysRst> = self.chip_reg(addr);
        let v = self.regs.read(r);
        self.regs.write(r, v.with(WfsysRst::SW_RST_B, 1));
        wait::bit(
            hal,
            Wait::WfsysInit,
            &self.regs,
            r,
            WfsysRst::SW_INIT_DONE,
            true,
            t.wfsys_init,
        )
        .await?;
        Ok(())
    }

    /// `mt7921_pci_probe()` from the ownership handshake to the interrupt
    /// gates: firmware own, driver own, the chip id (refining the row:
    /// MT7920 behind `MT_HW_BOUND`, MT7902), the WiFi subsystem reset,
    /// `HOST_INT_ENA = 0`, `PCIE_MAC_INT_ENABLE = 0xff`.
    pub async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<&'static Chip> {
        let r = self.power_on_inner(hal).await;
        self.settle(hal, &r, State::Owned);
        r
    }

    async fn power_on_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<&'static Chip> {
        if !matches!(self.state, State::New | State::Stopped | State::Failed) {
            return Err(Invalid::State.into());
        }
        self.fw_own(hal).await?;
        self.drv_own(hal).await?;
        let id = self.chip_read(chipaddr::MT_HW_CHIPID)?;
        let bound = if id as u16 == 0x7961 {
            self.chip_read(chipaddr::MT_HW_BOUND)?
        } else {
            0
        };
        let chip = self.cfg.chip.identify(id, bound);
        let rev = self.chip_read(chipaddr::MT_HW_REV)?;
        self.detected.chip = chip;
        self.detected.rev = (u32::from(id as u16) << 16) | (rev & 0xff);
        log!(
            hal,
            Info,
            "ASIC revision: {:04x} ({})",
            self.detected.rev,
            chip.name
        );
        self.wfsys_reset(hal).await?;
        self.regs.write(Reg::<u32>::new(chip.irq.enable), 0);
        self.regs.write(regs::MT_PCIE_MAC_INT_ENABLE, 0xff);
        Ok(chip)
    }

    /// Enter `ok` on success, `Failed` on error (`Gone` too).
    /// A call refused for its arguments or the current state
    /// (`Error::Invalid`) leaves the state as it was.
    fn settle<T, H: Diag + ?Sized>(&mut self, hal: &H, r: &Result<T>, ok: State) {
        let to = match r {
            Ok(_) => ok,
            Err(Error::Invalid(_)) => return,
            Err(_) => State::Failed,
        };
        lifecycle::enter(hal, &mut self.state, to);
    }

    // ------------------------------------------------------------------
    // WFDMA
    // ------------------------------------------------------------------

    /// `mt792x_dma_disable()`: stop both engines and wait for them to go
    /// idle, bypass the DMA scheduler, and with `force` pulse the logic
    /// reset.
    async fn dma_disable<H: Sleep + Diag + ?Sized>(&self, hal: &H, force: bool) -> Result<()> {
        let glo = self.regs.read(regs::MT_WFDMA0_GLO_CFG);
        if glo.is_all_ones() {
            return Err(Error::Gone);
        }
        self.regs.write(
            regs::MT_WFDMA0_GLO_CFG,
            GloCfg(glo.0 & !GloCfg::DISABLE_CLEAR.0),
        );
        let mmio = &self.regs;
        wait::until(hal, Wait::DmaIdle, self.cfg.timeouts.dma_idle, || {
            let now = mmio.read(regs::MT_WFDMA0_GLO_CFG);
            if now.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            (now.0 & GloCfg::BUSY.0 == 0).then_some(Ok(()))
        })
        .await??;
        let ext0 = self.regs.read(regs::MT_WFDMA0_GLO_CFG_EXT0);
        self.regs.write(
            regs::MT_WFDMA0_GLO_CFG_EXT0,
            ext0 & !regs::MT_WFDMA0_GLO_CFG_EXT0_CSR_TX_DMASHDL_EN,
        );
        let shdl = self.regs.read(regs::MT_DMASHDL_SW_CONTROL);
        self.regs.write(
            regs::MT_DMASHDL_SW_CONTROL,
            shdl | regs::MT_DMASHDL_DMASHDL_BYPASS,
        );
        if force {
            let both = WfdmaRst(0)
                .with(WfdmaRst::DMASHDL_ALL_RST, 1)
                .with(WfdmaRst::LOGIC_RST, 1);
            let rst = self.regs.read(regs::MT_WFDMA0_RST);
            self.regs
                .write(regs::MT_WFDMA0_RST, WfdmaRst(rst.0 & !both.0));
            let rst = self.regs.read(regs::MT_WFDMA0_RST);
            self.regs
                .write(regs::MT_WFDMA0_RST, WfdmaRst(rst.0 | both.0));
        }
        Ok(())
    }

    /// `mt792x_dma_enable()`: prefetch, zero the transmit DMA indices, no
    /// delayed interrupts, the global configuration, both engines on,
    /// `MT_WFDMA_NEED_REINIT`, and the interrupt sources.
    fn dma_enable(&self) {
        let chip = self.detected.chip;
        for &(reg, v) in chip.prefetch {
            self.regs.write(Reg::<u32>::new(reg), v);
        }
        self.regs.write(regs::MT_WFDMA0_RST_DTX_PTR, !0);
        if chip.caps.contains(Caps::RST_DRX_PTR) {
            self.regs.write(regs::MT_WFDMA0_RST_DRX_PTR, !0);
        }
        self.regs.write(regs::MT_WFDMA0_PRI_DLY_INT_CFG0, 0);
        self.regs.modify(regs::MT_WFDMA0_GLO_CFG, |g| {
            GloCfg(g.0 | GloCfg::ENABLE_CONFIG.0)
        });
        self.regs
            .modify(regs::MT_WFDMA0_GLO_CFG, |g| GloCfg(g.0 | GloCfg::ENABLES.0));
        self.regs
            .modify(regs::MT_WFDMA_DUMMY_CR, |v| v | regs::MT_WFDMA_NEED_REINIT);
        if self.cfg.interrupts {
            self.regs
                .write(Reg::<u32>::new(chip.irq.enable), chip.irq.all());
        }
        self.regs.modify(regs::MT_MCU2HOST_SW_INT_ENA, |v| {
            v.with(McuCmd::WAKE_RX_PCIE, 1)
        });
    }

    /// Check a data ring the caller built against the chip's layout.
    fn check_rings<M2: Mmio, D2: DmaBuffer>(
        &self,
        tx: &TxRing<M2, D2>,
        rx: &RxRing<M2, D2>,
    ) -> Result<()> {
        let l = self.detected.chip.layout;
        if tx.ring_regs() != l.tx_data.regs() || rx.ring_regs() != l.rx_data.regs() {
            return Err(Invalid::NoQueue.into());
        }
        Ok(())
    }

    /// Program every ring (`mt76_dma_queue_reset()` for each) and offer
    /// the event buffers.
    fn program_rings<B: Barrier + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        b: &B,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
    ) -> Result<()> {
        tx.program(b)?;
        self.ch.wm.program(b, &self.regs)?;
        self.ch.fwdl.program(b, &self.regs)?;
        self.ch.events.reset(b, &self.regs)?;
        if let Some(w) = &mut self.ch.wa_events {
            w.reset(b, &self.regs)?;
        }
        rx.reset(b)?;
        Ok(())
    }

    /// `mt7921_dma_init()`: stop the engines (with the logic reset),
    /// program every ring (the data rings `tx`/`rx` are the caller's,
    /// checked against the chip's layout), offer the event buffers,
    /// `MT_WFDMA0_TX_RING0_EXT_CTRL`, and start the engines. Every buffer
    /// the caller had posted on `rx` is its own again: post anew.
    pub async fn dma_init<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
    ) -> Result<()> {
        let r = self.dma_init_inner(hal, tx, rx).await;
        self.settle(hal, &r, State::DmaReady);
        r
    }

    async fn dma_init_inner<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
    ) -> Result<()> {
        if self.state != State::Owned {
            return Err(Invalid::State.into());
        }
        self.check_rings(tx, rx)?;
        self.dma_disable(hal, true).await?;
        self.program_rings(hal, tx, rx)?;
        self.regs.write(regs::MT_WFDMA0_TX_RING_EXT_CTRL, 0x4);
        self.dma_enable();
        self.ch.pending = None;
        Ok(())
    }

    /// `mt792x_wpdma_reset()`: drop everything queued, (with `force`)
    /// reset the WiFi subsystem, stop the engines, re-program every ring,
    /// restart.
    async fn wpdma_reset<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        force: bool,
    ) -> Result<()> {
        tx.flush(hal)?;
        self.ch.wm.flush(hal, &self.regs)?;
        self.ch.fwdl.flush(hal, &self.regs)?;
        if force {
            self.wfsys_reset(hal).await?;
        }
        self.dma_disable(hal, force).await?;
        self.program_rings(hal, tx, rx)?;
        self.dma_enable();
        self.ch.pending = None;
        Ok(())
    }

    /// `mt792x_wpdma_reinit_cond()`: if the WFDMA lost its configuration
    /// (`MT_WFDMA_NEED_REINIT` reads clear, after a deep power state),
    /// mask the interrupts and re-program it (no subsystem reset).
    /// Returns whether it had to.
    pub async fn reinit_if_needed<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
    ) -> Result<bool> {
        let v = self.regs.read(regs::MT_WFDMA_DUMMY_CR);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        if v & regs::MT_WFDMA_NEED_REINIT != 0 {
            return Ok(false);
        }
        self.check_rings(tx, rx)?;
        self.regs
            .write(Reg::<u32>::new(self.detected.chip.irq.enable), 0);
        self.regs.write(regs::MT_PCIE_MAC_INT_ENABLE, 0);
        let r = self.wpdma_reset(hal, tx, rx, false).await;
        if r.is_err() {
            lifecycle::enter(hal, &mut self.state, State::Failed);
            return r.map(|()| true);
        }
        self.regs.write(regs::MT_PCIE_MAC_INT_ENABLE, 0xff);
        Ok(true)
    }

    // ------------------------------------------------------------------
    // The MCU channel: sync primitives
    // ------------------------------------------------------------------

    /// `mt76_mcu_skb_send_and_get_msg()`'s send half: number the message
    /// (`mt76_connac2_mcu_fill_message()`), prefix the descriptor, and
    /// queue it on its ring (`FW_SCATTER` on the download ring, everything
    /// else on WM) with its doorbell. With `wait`, it becomes the pending
    /// command whose answer [`poll_mcu`](Self::poll_mcu) recognises.
    /// Never waits: a full ring is `Invalid::RingFull` (reclaimed first).
    pub fn submit_mcu<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        cmd: Cmd,
        payload: &[u8],
        wait: bool,
    ) -> Result<Pending> {
        if !matches!(
            self.state,
            State::DmaReady | State::Running | State::Resetting
        ) {
            return Err(Invalid::State.into());
        }
        if wait && self.ch.pending.is_some() {
            return Err(Invalid::State.into());
        }
        let (counter, seq) = mcu::next_seq(self.ch.counter);
        let p = self.send_with_seq(b, cmd, payload, seq)?;
        self.ch.counter = counter;
        if wait {
            self.ch.pending = Some(p);
        }
        Ok(p)
    }

    fn send_with_seq<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        cmd: Cmd,
        payload: &[u8],
        seq: u8,
    ) -> Result<Pending> {
        let n = mcu::txd_len(cmd);
        if n + payload.len() > mcu::MAX_MESSAGE {
            return Err(Invalid::MessageTooLong {
                len: n + payload.len(),
                max: mcu::MAX_MESSAGE,
            }
            .into());
        }
        let mut head = [0u8; mcu::MCU_TXD_LEN];
        mcu::encode_txd(cmd, seq, payload.len(), &mut head);
        let ring = if cmd.is_scatter() {
            &mut self.ch.fwdl
        } else {
            &mut self.ch.wm
        };
        if !ring.has_room() {
            ring.reclaim(&self.regs)?;
        }
        ring.send(b, &self.regs, &head[..n], payload)?;
        Ok(Pending { cmd, seq })
    }

    /// Read one event from the MCU event rings (the pre-firmware ring,
    /// then the post-firmware one), offer its buffer again, and classify
    /// it (`mt7921_queue_rx_skb()`, `mt7921_mcu_rx_event()`,
    /// `mcu_parse_response`). `None` when both rings are empty. Never
    /// waits, never logs; a core dump sets [`Detected::fw_assert`].
    pub fn poll_mcu<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Inbound<'_>> {
        self.poll_one(b).map(|p| self.lend(p))
    }

    fn lend(&self, p: Polled) -> Inbound<'_> {
        let s = &self.ch.scratch;
        match p {
            Polled::Response {
                cmd,
                value,
                rxd,
                len,
            } => Inbound::Response {
                cmd,
                value,
                rxd,
                event: &s[..len],
            },
            Polled::Stray { rxd, len } => Inbound::Stray {
                rxd,
                event: &s[..len],
            },
            Polled::Unsolicited { rxd, len } => Inbound::Unsolicited {
                rxd,
                event: &s[..len],
            },
            Polled::Coredump { len } => Inbound::Coredump(&s[..len]),
            Polled::Packet { len } => Inbound::Packet(&s[..len]),
            Polled::Malformed { len } => Inbound::Malformed(len),
        }
    }

    fn poll_one<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Polled> {
        let ch = &mut self.ch;
        let mut ev = ch.events.next(b, &self.regs, &mut ch.scratch);
        if ev.is_none()
            && let Some(w) = &mut ch.wa_events
        {
            ev = w.next(b, &self.regs, &mut ch.scratch);
        }
        let len = match ev {
            None => return None,
            Some(Event::Dropped(len)) => return Some(Polled::Malformed { len }),
            Some(Event::Copied(len)) => len,
        };
        let event = &ch.scratch[..len];
        let Some(rxd) = Rxd::decode(event) else {
            return Some(Polled::Malformed { len });
        };
        Some(match mcu::classify(&rxd) {
            Class::Packet => Polled::Packet { len },
            Class::Unsolicited => Polled::Unsolicited { rxd, len },
            Class::Coredump => {
                self.detected.fw_assert = true;
                Polled::Coredump { len }
            }
            Class::Response => match ch.pending {
                Some(p) => match mcu::answer(self.detected.chip.parse, p.cmd, p.seq, &rxd, event) {
                    Answer::Value(value) => {
                        ch.pending = None;
                        Polled::Response {
                            cmd: p.cmd,
                            value,
                            rxd,
                            len,
                        }
                    }
                    Answer::NotOurs => Polled::Stray { rxd, len },
                },
                None => Polled::Stray { rxd, len },
            },
        })
    }

    /// The last event [`poll_mcu`](Self::poll_mcu) or [`mcu`](Self::mcu)
    /// read, header included (the answer's body after an `mcu` call).
    pub fn last_event(&self, len: usize) -> &[u8] {
        &self.ch.scratch[..len.min(EVENT_BUF)]
    }

    /// `mt76_tx_cleanup()` for the MCU rings: release what the engine
    /// consumed.
    pub fn reclaim_mcu(&mut self) -> Result<()> {
        self.ch.wm.reclaim(&self.regs)?;
        self.ch.fwdl.reclaim(&self.regs)?;
        Ok(())
    }

    // ------------------------------------------------------------------
    // The MCU channel: async wrappers
    // ------------------------------------------------------------------

    /// Wait for room on `cmd`'s ring, then submit.
    async fn submit_when_room<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        cmd: Cmd,
        payload: &[u8],
        wait: bool,
        seq: Option<u8>,
    ) -> Result<Pending> {
        let bound = self.cfg.timeouts.mcu_ring;
        let m = &self.regs;
        let ring = if cmd.is_scatter() {
            &mut self.ch.fwdl
        } else {
            &mut self.ch.wm
        };
        if !ring.has_room() {
            wait::until(hal, Wait::McuRing, bound, || match ring.reclaim(m) {
                Err(e) => Some(Err(e)),
                Ok(_) => ring.has_room().then_some(Ok(())),
            })
            .await??;
        }
        match seq {
            None => self.submit_mcu(hal, cmd, payload, wait),
            Some(seq) => {
                let p = self.send_with_seq(hal, cmd, payload, seq)?;
                if wait {
                    self.ch.pending = Some(p);
                }
                Ok(p)
            }
        }
    }

    /// `mt76_mcu_send_msg(.., false)`: queue a command nobody waits for.
    pub async fn mcu_send<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        cmd: Cmd,
        payload: &[u8],
    ) -> Result<()> {
        self.submit_when_room(hal, cmd, payload, false, None)
            .await
            .map(drop)
    }

    /// `mt76_mcu_send_msg(.., true)`: send `cmd` and wait for its answer
    /// under `timeouts.mcu`, resending up to `retries.mcu` times on a
    /// timeout. Returns the value `mcu_parse_response` reads (a status, a
    /// register, or 0) and the event's length ([`last_event`](Self::last_event)
    /// holds it). Every other event read meanwhile goes to `deliver` as it
    /// is read. A core dump fails the wait with `Fault::FirmwareAssert`;
    /// a timeout drops the pending command (`Escalation::Reset`).
    pub async fn mcu<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        cmd: Cmd,
        payload: &[u8],
        deliver: &mut impl FnMut(Inbound<'_>),
    ) -> Result<(u32, usize)> {
        let mut p = self.submit_when_room(hal, cmd, payload, true, None).await?;
        let mut tries = 0;
        loop {
            match self.wait_answer(hal, p, deliver).await {
                Err(Error::Timeout { .. }) if tries < self.cfg.retries.mcu => {
                    tries += 1;
                    log!(hal, Error, "Retry message {} (seq {})", cmd, p.seq);
                    self.ch.pending = None;
                    p = self
                        .submit_when_room(hal, cmd, payload, true, Some(p.seq))
                        .await?;
                }
                Err(e) => {
                    if matches!(e, Error::Timeout { .. }) {
                        log!(hal, Error, "Message {} (seq {}) timeout", cmd, p.seq);
                    }
                    self.ch.pending = None;
                    return Err(e);
                }
                Ok(v) => return Ok(v),
            }
        }
    }

    async fn wait_answer<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        p: Pending,
        deliver: &mut impl FnMut(Inbound<'_>),
    ) -> Result<(u32, usize)> {
        let t = self.cfg.timeouts;
        let mut last_check = hal.now();
        wait::until(hal, Wait::Response(p.cmd), t.mcu, || {
            loop {
                match self.poll_one(hal) {
                    None => break,
                    Some(Polled::Response { value, len, .. }) => return Some(Ok((value, len))),
                    Some(other) => {
                        let coredump = matches!(other, Polled::Coredump { .. });
                        deliver(self.lend(other));
                        if coredump {
                            return Some(Err(Fault::FirmwareAssert.into()));
                        }
                    }
                }
            }
            let now = hal.now();
            if now - last_check >= t.presence {
                last_check = now;
                if let Err(e) = self.present() {
                    return Some(Err(e));
                }
            }
            None
        })
        .await?
    }

    /// [`mcu`](Self::mcu) for commands whose answer must be 0.
    async fn mcu_ok<H: Hal + ?Sized>(&mut self, hal: &H, cmd: Cmd, payload: &[u8]) -> Result<()> {
        match self.mcu(hal, cmd, payload, &mut |_| {}).await? {
            (0, _) => Ok(()),
            (status, _) => Err(Fault::Mcu { cmd, status }.into()),
        }
    }

    // ------------------------------------------------------------------
    // Firmware download
    // ------------------------------------------------------------------

    /// `mt76_connac_mcu_init_download()`: announce a download of `len`
    /// bytes to `addr` with `mode`.
    async fn init_download<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        addr: u32,
        len: u32,
        mode: u32,
    ) -> Result<()> {
        let cmd = if self.detected.chip.is_patch_start(addr) {
            Cmd::PATCH_START_REQ
        } else {
            Cmd::TARGET_ADDRESS_LEN_REQ
        };
        let mut req = [0u8; 12];
        req[0..4].copy_from_slice(&addr.to_le_bytes());
        req[4..8].copy_from_slice(&len.to_le_bytes());
        req[8..12].copy_from_slice(&mode.to_le_bytes());
        self.mcu_ok(hal, cmd, &req).await
    }

    /// `__mt76_mcu_send_firmware()`: `data` in `FW_SCATTER` chunks on the
    /// download ring, reclaiming it after each.
    async fn scatter<H: Hal + ?Sized>(&mut self, hal: &H, data: &[u8]) -> Result<()> {
        let max = self.ch.fwdl.slot_len();
        let mut k = 0;
        while let Some((off, n)) = fw::chunk(data.len(), max, k) {
            self.submit_when_room(hal, Cmd::FW_SCATTER, &data[off..off + n], false, None)
                .await?;
            self.ch.fwdl.reclaim(&self.regs)?;
            k += 1;
        }
        Ok(())
    }

    async fn download<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        file: &[u8],
        d: &Download,
    ) -> Result<()> {
        self.init_download(hal, d.addr, d.len, d.mode)
            .await
            .inspect_err(|_| {
                log!(hal, Error, "Download request failed");
            })?;
        self.scatter(hal, &file[d.data.clone()]).await
    }

    /// `mt76_connac_mcu_patch_sem_ctrl()`.
    async fn patch_sem<H: Hal + ?Sized>(&mut self, hal: &H, get: bool) -> Result<u8> {
        let op = if get {
            mcu::sem::GET
        } else {
            mcu::sem::RELEASE
        };
        let (v, _) = self
            .mcu(hal, Cmd::PATCH_SEM_CONTROL, &op.to_le_bytes(), &mut |_| {})
            .await?;
        Ok(v as u8)
    }

    /// `mt76_connac2_load_patch()`: take the patch semaphore (done if the
    /// ROM says the patch is applied), download every section, apply the
    /// patch (`PATCH_FINISH_REQ`), and release the semaphore whatever
    /// happened. Returns the patch's header, `None` when already applied.
    pub async fn load_patch<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        file: &[u8],
    ) -> Result<Option<PatchInfo>> {
        match self.patch_sem(hal, true).await? {
            mcu::sem::IS_DL => return Ok(None),
            mcu::sem::NOT_DL_SEM_SUCCESS => {}
            v => {
                log!(hal, Error, "Failed to get patch semaphore");
                return Err(Fault::PatchSemaphore(v).into());
            }
        }
        let r = self.load_patch_body(hal, file).await;
        if matches!(r, Err(Error::Gone)) {
            return r;
        }
        match self.patch_sem(hal, false).await {
            Ok(mcu::sem::REL_SEM_SUCCESS) => r,
            Ok(v) => {
                log!(hal, Error, "Failed to release patch semaphore");
                Err(Fault::PatchRelease(v).into())
            }
            Err(e) => Err(e),
        }
    }

    async fn load_patch_body<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        file: &[u8],
    ) -> Result<Option<PatchInfo>> {
        let p = Patch::parse(file, self.detected.chip.connac2).inspect_err(|_| {
            log!(hal, Error, "Invalid firmware");
        })?;
        let mut build_date = [0u8; 16];
        build_date.copy_from_slice(&file[..16]);
        log!(
            hal,
            Info,
            "HW/SW Version: {:#x}, Build Time: {}",
            p.header.hw_sw_ver,
            p.header.build_date
        );
        for i in 0..p.header.n_region {
            let d = p.section(i)?;
            if let Some(t) = d.unknown_encryption {
                log!(hal, Error, "Encryption type not support! ({t})");
            }
            self.download(hal, file, &d).await.inspect_err(|_| {
                log!(hal, Error, "Failed to send patch");
            })?;
        }
        // mt76_connac_mcu_start_patch(): `check_crc = 0`.
        let (status, _) = self
            .mcu(hal, Cmd::PATCH_FINISH_REQ, &[0, 0, 0, 0], &mut |_| {})
            .await?;
        if status != 0 {
            log!(hal, Error, "Failed to start patch");
            return Err(Fault::Mcu {
                cmd: Cmd::PATCH_FINISH_REQ,
                status,
            }
            .into());
        }
        Ok(Some(PatchInfo {
            hw_sw_ver: p.header.hw_sw_ver,
            build_date,
        }))
    }

    /// `mt76_connac2_load_ram()` for the WM image: download every region
    /// and start it (`FW_START_REQ`).
    pub async fn load_ram<H: Hal + ?Sized>(&mut self, hal: &H, file: &[u8]) -> Result<RamInfo> {
        let ram = Ram::parse(file, self.detected.chip.connac2, false).inspect_err(|_| {
            log!(hal, Error, "Invalid firmware");
        })?;
        log!(
            hal,
            Info,
            "WM Firmware Version: {}, Build Time: {}",
            ram.trailer.fw_ver,
            ram.trailer.build_date
        );
        let mut info = RamInfo {
            fw_ver: [0; 10],
            build_date: [0; 15],
        };
        info.fw_ver.copy_from_slice(ram.trailer.fw_ver.0);
        info.build_date.copy_from_slice(ram.trailer.build_date.0);
        for d in ram.downloads() {
            self.download(hal, file, &d).await.inspect_err(|_| {
                log!(hal, Error, "Failed to send firmware.");
            })?;
        }
        let (option, addr) = ram.start();
        let mut req = [0u8; 8];
        req[0..4].copy_from_slice(&option.to_le_bytes());
        req[4..8].copy_from_slice(&addr.to_le_bytes());
        self.mcu_ok(hal, Cmd::FW_START_REQ, &req)
            .await
            .inspect_err(|_| {
                log!(hal, Error, "Failed to start WM firmware");
            })?;
        Ok(info)
    }

    /// `mt792x_load_firmware()`: restart the MCU (`NIC_POWER_CTRL`, no
    /// answer), wait for `FW_PWR_ON` (Linux only warns), the patch, the
    /// RAM code, then `FW_N9_RDY`.
    pub async fn load_firmware<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        // mt76_connac_mcu_restart(): `power_mode = 1`.
        self.mcu_send(hal, Cmd::NIC_POWER_CTRL, &[1, 0, 0, 0])
            .await?;
        let t = self.cfg.timeouts;
        let r = wait::field(
            hal,
            Wait::McuPowerOn,
            &self.regs,
            regs::MT_CONN_ON_MISC,
            ConnOnMisc::FW_STATE,
            regs::MT_TOP_MISC2_FW_PWR_ON,
            t.mcu_power_on,
        )
        .await;
        match r {
            Err(Waited::Gone { .. }) => return Err(Error::Gone),
            Err(e) => {
                log!(hal, Warn, "MCU is not ready for firmware download");
                hw::ignore(hal, Wait::McuPowerOn, Err::<(), Error>(e.into()));
            }
            Ok(_) => {}
        }
        self.detected.patch = self.load_patch(hal, fw.patch).await?;
        self.detected.ram = Some(self.load_ram(hal, fw.ram).await?);
        wait::field(
            hal,
            Wait::N9Ready,
            &self.regs,
            regs::MT_CONN_ON_MISC,
            ConnOnMisc::FW_STATE,
            regs::MT_TOP_MISC2_FW_N9_RDY,
            t.n9_ready,
        )
        .await
        .inspect_err(|_| log!(hal, Error, "Timeout for initializing firmware"))?;
        Ok(())
    }

    /// `mt7921e_mcu_init()`: driver ownership of the band, L0s off, the
    /// firmware, and the download ring reclaimed. The firmware then runs
    /// (`MT76_STATE_MCU_RUNNING`); what Linux sends next
    /// (`mt7921_mcu_get_nic_capability()`, the CLC, thermal protection,
    /// the firmware log) is the MAC layer's, through [`mcu`](Self::mcu).
    pub async fn mcu_init<H: Hal + ?Sized>(&mut self, hal: &H, fw: &Firmware<'_>) -> Result<()> {
        let r = self.mcu_init_inner(hal, fw).await;
        self.settle(hal, &r, State::Running);
        r
    }

    async fn mcu_init_inner<H: Hal + ?Sized>(&mut self, hal: &H, fw: &Firmware<'_>) -> Result<()> {
        if self.state != State::DmaReady {
            return Err(Invalid::State.into());
        }
        self.driver_own(hal).await?;
        self.regs
            .modify(regs::MT_PCIE_MAC_PM, |v| v | regs::MT_PCIE_MAC_PM_L0S_DIS);
        self.load_firmware(hal, fw).await?;
        self.ch.fwdl.reclaim(&self.regs)?;
        Ok(())
    }

    /// The whole bring-up: [`power_on`](Self::power_on),
    /// [`dma_init`](Self::dma_init), [`mcu_init`](Self::mcu_init).
    pub async fn start<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        self.power_on(hal).await?;
        self.dma_init(hal, tx, rx).await?;
        self.mcu_init(hal, fw).await
    }

    // ------------------------------------------------------------------
    // Recovery and stop
    // ------------------------------------------------------------------

    /// `mt7921e_mac_reset()`: driver ownership (re-initialising the WFDMA
    /// if it lost its state), interrupts off, the pending command dropped
    /// (`MT76_MCU_RESET`), a forced WPDMA reset (subsystem reset, rings
    /// re-programmed), interrupts on, band ownership, and the firmware
    /// downloaded again. The recovery for [`Escalation::Reset`]. Every
    /// buffer the caller had posted on `rx` is its own again, and every
    /// frame queued on `tx` was dropped.
    pub async fn reset<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        let r = self.reset_inner(hal, tx, rx, fw).await;
        let to = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn reset_inner<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        self.check_rings(tx, rx)?;
        self.drv_own(hal).await?;
        // mt792xe_mcu_drv_pmctrl() -> mt792x_wpdma_reinit_cond(); the
        // forced reset below re-programs everything either way.
        let enable = Reg::<u32>::new(self.detected.chip.irq.enable);
        self.regs.write(enable, 0);
        self.regs.write(regs::MT_PCIE_MAC_INT_ENABLE, 0);
        self.ch.pending = None;
        self.wpdma_reset(hal, tx, rx, true).await?;
        self.detected.fw_assert = false;
        if self.cfg.interrupts {
            self.regs.write(enable, self.detected.chip.irq.all());
        }
        self.regs.write(regs::MT_PCIE_MAC_INT_ENABLE, 0xff);
        self.driver_own(hal).await?;
        self.load_firmware(hal, fw).await?;
        self.ch.fwdl.reclaim(&self.regs)?;
        Ok(())
    }

    /// `mt7921_mac_reset_work()`: [`reset`](Self::reset), retried up to
    /// `retries.reset` times under [`Recovery::Linux`] (once under
    /// `Manual`) until one succeeds; a vanished device ends it at once.
    pub async fn recover<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        let tries = match self.cfg.recovery {
            Recovery::Linux => self.cfg.retries.reset.max(1),
            Recovery::Manual => 1,
        };
        let mut last = Err(Error::Gone);
        for _ in 0..tries {
            last = self.reset(hal, tx, rx, fw).await;
            match &last {
                Ok(()) | Err(Error::Gone) => return last,
                Err(e) => log!(hal, Warn, "chip reset failed: {e}"),
            }
        }
        log!(hal, Error, "chip reset failed");
        last
    }

    /// The hardware half of `mt7921e_unregister_device()`: driver
    /// ownership, `mt792x_dma_cleanup()` (engines off, idle, logic reset;
    /// every ring dropped) and a final subsystem reset. Results Linux
    /// ignores are reported through `hw::ignore`; a vanished device is
    /// `Gone`.
    pub async fn stop<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
    ) -> Result<()> {
        let r = self.stop_inner(hal, tx, rx).await;
        self.settle(hal, &r, State::Stopped);
        r
    }

    async fn stop_inner<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
    ) -> Result<()> {
        let gone = |r: &Result<()>| matches!(r, Err(Error::Gone));
        // linux: mt7921e_unregister_device() ignores __mt792x_mcu_drv_pmctrl().
        let r = self.drv_own(hal).await;
        if gone(&r) {
            return r;
        }
        hw::ignore(hal, Wait::DrvOwn, r);
        // linux: mt792x_dma_cleanup() ignores the idle poll.
        let r = self.dma_disable(hal, true).await;
        if gone(&r) {
            return r;
        }
        hw::ignore(hal, Wait::DmaIdle, r);
        tx.flush(hal)?;
        self.ch.wm.flush(hal, &self.regs)?;
        self.ch.fwdl.flush(hal, &self.regs)?;
        let _ = rx.reset(hal)?;
        self.ch.pending = None;
        // linux: mt7921e_unregister_device() ignores mt792x_wfsys_reset().
        let r = self.wfsys_reset(hal).await;
        if gone(&r) {
            return r;
        }
        hw::ignore(hal, Wait::WfsysInit, r);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::{MT7902, MT7915, MT7921};
    use crate::wire::fw::FwError;

    #[test]
    fn escalations() {
        let t = |w| Error::Timeout {
            waiting_for: w,
            timeout: hw::Timeout::new(ms(1)),
        };
        assert_eq!(escalation(&Error::Gone, &MT7921), Escalation::None);
        assert_eq!(
            escalation(&t(Wait::Response(Cmd::FW_START_REQ)), &MT7921),
            Escalation::Reset
        );
        assert_eq!(
            escalation(&t(Wait::Response(Cmd::FW_START_REQ)), &MT7915),
            Escalation::FullRestart
        );
        assert_eq!(
            escalation(&Fault::FirmwareAssert.into(), &MT7921),
            Escalation::Reset
        );
        assert_eq!(
            escalation(&Fault::NeedReinit.into(), &MT7921),
            Escalation::Reinit
        );
        assert_eq!(
            escalation(
                &Fault::Mcu {
                    cmd: Cmd::REG_READ,
                    status: 1
                }
                .into(),
                &MT7921
            ),
            Escalation::None
        );
        assert_eq!(
            escalation(&Fault::Ser { mcu_cmd: 4 }.into(), &MT7915),
            Escalation::Ser { mcu_cmd: 4 }
        );
        assert_eq!(
            escalation(&Fault::Watchdog { mcu_cmd: 1 << 30 }.into(), &MT7915),
            Escalation::FullRestart
        );
        assert_eq!(
            escalation(&FwError::Truncated.into(), &MT7921),
            Escalation::None
        );
    }

    #[test]
    fn geometry_sizes() {
        let g = Geometry::for_chip(&MT7921);
        assert_eq!(
            g.sizes(),
            [
                256 * 16,
                256 * 2048,
                128 * 16,
                128 * 4096,
                8 * 16,
                8 * 2048,
                512 * 16,
                512 * 2048
            ]
        );
        assert_eq!(Geometry::for_chip(&MT7902).wa_events, 0);
        let c = Config::with_chip(PciKey::new(hw::PciId::new(0x14c3, 0x7915)), &MT7915);
        assert_eq!((c.retries.mcu, c.timeouts.mcu.limit), (1, ms(5000)));
    }
}
