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
//! | the MT7915 family (`ap`) | `mt7915/{pci,init,dma,mcu,mac}.c`: see that module |
//! | MT7925, MT7927, MT7928 (rows and capabilities) | `mt7925/pci.c`, `pci_mcu.c`, `pci_mac.c`, `mt792x_dma.c`'s connac3 branches, `mt792x_core.c`'s `mt792x_load_firmware()` |
//! | [`Controller::load_cb_patch`] / [`load_phy_ram`](Controller::load_phy_ram) | `mt76_connac3_load_cb_patch()` / `mt76_connac3_load_phy_ram()` (MT7928) |
//! | [`Controller::band1_layout`] and the `band1` argument | `mt7915_dma_init()`'s band 1 queues, `mt7915_dma_start()`'s `MT_INT_BAND1_RX_DONE` |

use core::time::Duration;

use hw::pci::{PciConfig, PciKey};
use hw::time::{ms, us};
use hw::wait::{self, Bound, Waited};
use hw::{Barrier, Diag, DmaBuffer, Hal, Mmio, Reg, Sleep, lifecycle, log};

use crate::chip::{Band1Layout, Caps, Chip, Family, WfdmaSetup, Wfsys};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::queue::{Band1, Event, EventRing, McuRing, RxRing, TxRing};
use crate::quirks;
use crate::regs::{
    self, ConnOnMisc, GloCfg, Lpctl, McuCmd, TopLpcr, WfdmaRst, WfsysRst, chip as chipaddr,
    connac3_chip as c3,
};

mod ap;
use crate::remap::Route;
use crate::wire::cbpatch::CbPatch;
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
    /// `mt7915_wfsys_reset()` (MT7915): `MT_MCU_DUMMY_DEFAULT` back from
    /// the ROM, 1 s polled every 10 ms.
    pub rom_reset: Bound,
    /// `msleep(100)` after MT7915's subsystem reset; MT7916 holds
    /// `MT_WF_SUBSYS_RST` for this long and waits as long again (`msleep(20)`
    /// twice).
    pub wfsys_settle: Duration,
    /// MT7916's `msleep(20)` around `MT_WF_SUBSYS_RST`.
    pub subsys_rst_hold: Duration,
    /// `mt7915_firmware_state()`: `MT_TOP_MISC.FW_STATE`, 1 s / 10 ms.
    pub fw_state: Bound,
    /// `mt7915_dma_enable()`: `MT_WFDMA_EXT_CSR_HIF_MISC_BUSY` clear,
    /// `mt76_poll(.., 1000)`: 1 ms polled every 10 µs (Linux ignores it).
    pub hif_idle: Bound,
    /// `mt7915_wait_reset_state()`: each SER step (`MT7915_RESET_TIMEOUT`,
    /// 30 s; Linux sleeps on a wait queue, here `MT_MCU_CMD` is polled
    /// every millisecond).
    pub ser_step: Bound,
    /// `mt7927_wfsys_reset()`: `usleep_range(1000, 2000)` with
    /// `MT7927_CBINFRA_RGU_WF_RST_WF_SUBSYS` set.
    pub cbinfra_rst_hold: Duration,
    /// `usleep_range(5000, 10000)` after it is cleared.
    pub cbinfra_rst_settle: Duration,
    /// `MT7927_ROMCODE_INDEX` reads `MT7927_MCU_IDLE_VALUE`:
    /// `__mt76_poll_msec(.., 200)`, polled every 10 ms.
    pub rom_idle: Bound,
    /// `mt7927_sema_status_read()`: `usleep_range(10, 20)` after each
    /// `MT7927_PCIE2AP_REMAP_WF_0_54` write.
    pub remap_settle: Duration,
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
        rom_reset: Bound::new(ms(1000), ms(10)),
        wfsys_settle: ms(100),
        subsys_rst_hold: ms(20),
        fw_state: Bound::new(ms(1000), ms(10)),
        hif_idle: Bound::new(ms(1), us(10)),
        ser_step: Bound::new(ms(30_000), ms(1)),
        cbinfra_rst_hold: ms(1),
        cbinfra_rst_settle: ms(5),
        rom_idle: Bound::new(ms(200), ms(10)),
        remap_settle: us(10),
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
    /// Bytes per WM (and WA) staging slot: the largest command,
    /// descriptor included.
    pub wm_slot: usize,
    /// `MT_MCUQ_FWDL` descriptors (`MT7921_TX_FWDL_RING_SIZE`, 128).
    pub fwdl: u32,
    /// Bytes per download slot: the scatter chunk (4096 on PCIe).
    pub fwdl_slot: usize,
    /// `MT_RXQ_MCU` descriptors (`MT7921_RX_MCU_RING_SIZE`, 8).
    pub events: u32,
    /// `MT_RXQ_MCU_WA` descriptors (`MT7921_RX_MCU_WA_RING_SIZE`, 512).
    pub wa_events: u32,
    /// `MT_MCUQ_WA` descriptors (`MT7915_TX_MCU_RING_SIZE`, 256; MT7915
    /// family).
    pub wa: u32,
    /// `MT_RXQ_MAIN_WA` descriptors (`MT7915_RX_MCU_RING_SIZE`, 512;
    /// MT7916).
    pub main_wa_events: u32,
    /// `MT_RXQ_BAND1_WA` descriptors (`MT7915_RX_MCU_RING_SIZE`, 512; the
    /// MT7915 family's band 1).
    pub band1_wa_events: u32,
    /// Bytes per event buffer (`MT_RX_BUF_SIZE`, 2048).
    pub event_buf: usize,
}

const fn ring_size(r: Option<crate::chip::RingSpec>) -> u32 {
    match r {
        Some(r) => r.size,
        None => 0,
    }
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
            wa_events: ring_size(chip.layout.rx_mcu_wa),
            wa: ring_size(chip.layout.mcu_wa),
            main_wa_events: ring_size(chip.layout.rx_main_wa),
            band1_wa_events: match chip.layout.band1 {
                Some(b) => b.rx_wa.size,
                None => 0,
            },
            event_buf: chip.layout.rx_buf as usize,
        }
    }
    /// Bytes each buffer of [`McuBuffers`] must hold, in field order
    /// (`wm_ring`, `wm_msgs`, `fwdl_ring`, `fwdl_msgs`, `event_ring`,
    /// `event_bufs`, then the two halves of `wa_events`, `wa_cmds` and
    /// `main_wa_events`, `band1_wa_events`).
    #[must_use]
    pub const fn sizes(&self) -> [usize; 14] {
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
            self.wa as usize * d,
            self.wa as usize * self.wm_slot,
            self.main_wa_events as usize * d,
            self.main_wa_events as usize * self.event_buf,
            self.band1_wa_events as usize * d,
            self.band1_wa_events as usize * self.event_buf,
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
    /// `MT_RXQ_MCU_WA` descriptors and buffers (MT7921, MT7922, MT7920,
    /// MT7915, MT7916).
    pub wa_events: Option<(D, D)>,
    /// `MT_MCUQ_WA` descriptors and staging slots (MT7915, MT7916).
    pub wa_cmds: Option<(D, D)>,
    /// `MT_RXQ_MAIN_WA` descriptors and buffers (MT7916).
    pub main_wa_events: Option<(D, D)>,
    /// `MT_RXQ_BAND1_WA` descriptors and buffers (MT7915, MT7916: band 1's
    /// transmit-free events; programmed only with band 1).
    pub band1_wa_events: Option<(D, D)>,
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
    /// The WA RAM code downloaded (MT7915 family).
    pub wa: Option<RamInfo>,
    /// The CBMCU patch downloaded (MT7928): its `patch_ver`; `None` when
    /// the ROM reported it applied (`CB_PATCH_IS_DL`) or on other chips.
    pub cb_patch: Option<u32>,
    /// The PHY RAM code downloaded (MT7928).
    pub phy_ram: Option<RamInfo>,
    /// `dev->dbdc_support` (`mt7915_band_config()`): both bands usable.
    pub dbdc: bool,
    /// The second PCIe function paired with this one (`dev->hif2`), by
    /// the index written into `MT_PCIE_RECOG_ID`.
    pub hif2: Option<u32>,
    /// Band 1's rings are programmed and its receive interrupts unmasked
    /// (the last `dma_init`, `reset` or `ser` was given a
    /// [`Band1`]).
    pub band1: bool,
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
    /// The WA RAM code ([`Chip::ram_wa`]); empty for chips without a WA.
    pub wa: &'a [u8],
    /// The CBMCU patch ([`Chip::cb_patch`], MT7928); empty otherwise.
    pub cb_patch: &'a [u8],
    /// The PHY RAM code ([`Chip::phy_ram`], MT7928); empty otherwise.
    pub phy_ram: &'a [u8],
}

impl<'a> Firmware<'a> {
    /// The files of a chip without a WA processor.
    #[must_use]
    pub const fn new(patch: &'a [u8], ram: &'a [u8]) -> Self {
        Self {
            patch,
            ram,
            wa: &[],
            cb_patch: &[],
            phy_ram: &[],
        }
    }
    /// The files of an MT7915-family chip.
    #[must_use]
    pub const fn with_wa(patch: &'a [u8], ram: &'a [u8], wa: &'a [u8]) -> Self {
        Self {
            patch,
            ram,
            wa,
            cb_patch: &[],
            phy_ram: &[],
        }
    }
    /// The files of an MT7928: the CBMCU patch, the ROM patch, the PHY RAM
    /// and the WM RAM.
    #[must_use]
    pub const fn with_cb(
        cb_patch: &'a [u8],
        patch: &'a [u8],
        phy_ram: &'a [u8],
        ram: &'a [u8],
    ) -> Self {
        Self {
            patch,
            ram,
            wa: &[],
            cb_patch,
            phy_ram,
        }
    }
}

/// Which RAM image a download is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Image {
    Wm,
    Wa,
    Phy,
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
    /// MT7915 L1 system error recovery (`MT_MCU_CMD_STOP_DMA` ..):
    /// [`Controller::ser`] with this `mcu_cmd`.
    Ser {
        /// `MT_MCU_CMD` as read.
        mcu_cmd: u32,
    },
    /// MT7915 firmware watchdog or lost answer: `mt7915_mac_full_reset()`,
    /// [`Controller::recover`].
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
    /// The second PCIe function's `(MT_INT1_SOURCE_CSR, MT_INT1_MASK_CSR)`.
    int1: Option<(Reg<u32>, Reg<u32>)>,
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
        if let Some((_, m)) = self.int1 {
            self.regs.write(m, 0);
        }
        let gone = Irq {
            status: 0,
            mcu_cmd: 0,
            gone: true,
        };
        let s = self.regs.read(self.status);
        if s == u32::MAX {
            return gone;
        }
        let mut s = s & self.mask;
        self.regs.write(self.status, s);
        // mt7915_irq_tasklet(): the second function's status, acknowledged
        // on its own register and merged.
        if let Some((st, _)) = self.int1 {
            let s1 = self.regs.read(st);
            if s1 == u32::MAX {
                return gone;
            }
            let s1 = s1 & self.mask;
            self.regs.write(st, s1);
            s |= s1;
        }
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
        if let Some((_, m)) = self.int1 {
            self.regs.write(m, self.mask);
        }
    }
}

/// What an interrupt asks of the owner ([`Controller::on_irq`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Work {
    /// Poll the data receive ring (`MT_RXQ_MAIN`; also on
    /// `MT_MCU_CMD_WAKE_RX_PCIE`).
    pub rx_data: bool,
    /// Poll band 1's receive ring (`MT_RXQ_BAND1`, MT7915 family with
    /// band 1 up).
    pub rx_band1: bool,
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

/// The MCU channel: the command rings (WM, download, and the MT7915
/// family's WA), the event rings, the sequence counter, the command in
/// flight and the event buffer it lends out.
#[derive(Debug)]
struct Channel<D> {
    wm: McuRing<D>,
    fwdl: McuRing<D>,
    wa: Option<McuRing<D>>,
    events: EventRing<D>,
    wa_events: Option<EventRing<D>>,
    main_wa_events: Option<EventRing<D>>,
    band1_wa_events: Option<EventRing<D>>,
    /// Buffers given for rings the chip does not have, kept to give back.
    spare: Spare<D>,
    /// `mcu.msg_seq`.
    counter: u32,
    pending: Option<Pending>,
    /// `MT76_STATE_MCU_RUNNING`: on the MT7915 family, commands go to WA.
    running: bool,
    scratch: [u8; EVENT_BUF],
}

impl<D: DmaBuffer> Channel<D> {
    /// `mcu_skb_send_msg`'s queue: `FW_SCATTER` on the download ring;
    /// once the firmware runs on a chip with a WA processor, everything on
    /// WA (`mt7915_mcu_send_message()`); WM otherwise.
    fn ring_for(&mut self, cmd: Cmd) -> &mut McuRing<D> {
        if cmd.is_scatter() {
            return &mut self.fwdl;
        }
        match &mut self.wa {
            Some(wa) if self.running => wa,
            _ => &mut self.wm,
        }
    }
}

#[derive(Debug)]
struct Spare<D> {
    wa_events: Option<(D, D)>,
    wa_cmds: Option<(D, D)>,
    main_wa_events: Option<(D, D)>,
    band1_wa_events: Option<(D, D)>,
}

/// A chip register reached through a window, mapped for one access or
/// one wait: the BAR offset, and what to put back afterwards (connac3).
#[derive(Debug, Clone, Copy)]
pub(crate) struct Mapped {
    pub(crate) at: usize,
    restore: Option<(usize, u32)>,
}

impl Mapped {
    pub(crate) const fn reg<T>(&self) -> Reg<T> {
        Reg::new(self.at)
    }
}

/// One MT76 PCIe function: the register handle, configuration,
/// lifecycle state, what was detected, and the MCU channel. The data
/// rings are separate values ([`TxRing`], [`RxRing`]) the data context
/// owns; bring-up and reset borrow them.
#[derive(Debug)]
pub struct Controller<M, D> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) detected: Detected,
    ch: Channel<D>,
}

/// A descriptor buffer and its slots (or event buffers).
type Pair<D> = Option<(D, D)>;

fn event_ring<D: DmaBuffer>(
    spec: Option<crate::chip::RingSpec>,
    bufs: Option<(D, D)>,
    count: u32,
    buf: usize,
) -> Result<(Option<EventRing<D>>, Pair<D>)> {
    match (spec, bufs) {
        (Some(spec), Some((r, b))) => {
            Ok((Some(EventRing::new(r, b, spec.regs(), count, buf)?), None))
        }
        (Some(_), None) => Err(Invalid::NoQueue.into()),
        (None, extra) => Ok((None, extra)),
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: keep the register handle, build the MCU rings over `bufs`
    /// (checking their geometry against `cfg.geometry`, and that every
    /// ring the chip has was given buffers). Touches nothing.
    pub fn new(regs: M, bufs: McuBuffers<D>, cfg: Config) -> Result<Self> {
        let chip = cfg.chip;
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
        let (wa_events, spare_wa_events) =
            event_ring(l.rx_mcu_wa, bufs.wa_events, g.wa_events, g.event_buf)?;
        let (main_wa_events, spare_main) = event_ring(
            l.rx_main_wa,
            bufs.main_wa_events,
            g.main_wa_events,
            g.event_buf,
        )?;
        let (band1_wa_events, spare_band1) = event_ring(
            l.band1.map(|b| b.rx_wa),
            bufs.band1_wa_events,
            g.band1_wa_events,
            g.event_buf,
        )?;
        let (wa, spare_wa_cmds) = match (l.mcu_wa, bufs.wa_cmds) {
            (Some(spec), Some((r, m))) => (
                Some(McuRing::new(r, m, spec.regs(), g.wa, g.wm_slot)?),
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
                wa: None,
                cb_patch: None,
                phy_ram: None,
                dbdc: false,
                hif2: None,
                band1: false,
                fw_assert: false,
            },
            ch: Channel {
                wm,
                fwdl,
                wa,
                events,
                wa_events,
                main_wa_events,
                band1_wa_events,
                spare: Spare {
                    wa_events: spare_wa_events,
                    wa_cmds: spare_wa_cmds,
                    main_wa_events: spare_main,
                    band1_wa_events: spare_band1,
                },
                counter: 0,
                pending: None,
                running: false,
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
        let sp = self.ch.spare;
        McuBuffers {
            wm_ring,
            wm_msgs,
            fwdl_ring,
            fwdl_msgs,
            event_ring,
            event_bufs,
            wa_events: self
                .ch
                .wa_events
                .map(EventRing::into_buffers)
                .or(sp.wa_events),
            wa_cmds: self.ch.wa.map(McuRing::into_buffers).or(sp.wa_cmds),
            main_wa_events: self
                .ch
                .main_wa_events
                .map(EventRing::into_buffers)
                .or(sp.main_wa_events),
            band1_wa_events: self
                .ch
                .band1_wa_events
                .map(EventRing::into_buffers)
                .or(sp.band1_wa_events),
        }
    }

    /// The interrupt side, for the IRQ context. With a second PCIe
    /// function paired ([`pair_hif2`](Self::pair_hif2)) it also takes
    /// `MT_INT1_SOURCE_CSR`. Take it after [`dma_init`](Self::dma_init): its
    /// mask includes band 1's rings when band 1 is up.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        let chip = self.detected.chip;
        let irq = chip.irq;
        let int1 = match (chip.ap, self.detected.hif2) {
            (Some(ap), Some(_)) => Some((Reg::new(ap.int1_status), Reg::new(ap.int1_mask))),
            _ => None,
        };
        IrqHandle {
            regs: self.regs.clone(),
            enable: Reg::new(irq.enable),
            status: Reg::new(irq.status),
            mcu_cmd: Reg::new(irq.mcu_cmd),
            int1,
            mask: self.irq_mask(),
        }
    }

    /// The interrupt sources bring-up unmasks: the chip's, and band 1's
    /// receive rings while band 1 is up.
    pub(crate) const fn irq_mask(&self) -> u32 {
        let irq = self.detected.chip.irq;
        if self.detected.band1 {
            irq.with_band1()
        } else {
            irq.all()
        }
    }

    /// Band 1's rings where this function has them (the receive rings on
    /// the second function's engine copy once [`pair_hif2`](Self::pair_hif2)
    /// paired one): the register blocks a [`Band1`] must be built at.
    /// `None` on a chip without band 1 rings.
    pub const fn band1_layout(&self) -> Option<Band1Layout> {
        match self.detected.chip.layout.band1 {
            Some(b) => Some(b.placed(self.detected.hif2.is_some())),
            None => None,
        }
    }

    /// `mt792x_irq_tasklet()`'s dispatch: which rings to poll, and for a
    /// chip whose `MT_MCU_CMD` reports firmware faults
    /// ([`Caps::MCU_CMD_SER`]), the fault (`mt7915_irq_tasklet()`).
    pub const fn on_irq(&self, irq: Irq) -> Work {
        let map = self.detected.chip.irq;
        let s = irq.status;
        let cmd = McuCmd(irq.mcu_cmd);
        let (band1_rx, band1_wa) = match self.detected.chip.layout.band1 {
            Some(b) if self.detected.band1 => (b.rx.int, b.rx_wa.int),
            _ => (0, 0),
        };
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
            rx_band1: s & band1_rx != 0,
            rx_events: s & (map.rx_wm | map.rx_wm2 | band1_wa) != 0,
            tx_done: s & map.tx_all != 0,
            fault,
            gone: irq.gone,
        }
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// `pcim_enable_device()` + "`PCI_COMMAND_MEMORY`" + `pci_set_master()`:
    /// memory decoding and bus mastering on; on a row with
    /// [`Caps::NO_ASPM`] (MT7927) also `mt76_pci_disable_aspm()`.
    pub fn init_pci<C: PciConfig + ?Sized>(&self, pci: &C) {
        const PCI_COMMAND: u16 = 0x04;
        const MEMORY: u16 = 1 << 1;
        const MASTER: u16 = 1 << 2;
        let cmd = pci.read16(PCI_COMMAND);
        if cmd & (MEMORY | MASTER) != MEMORY | MASTER {
            pci.write16(PCI_COMMAND, cmd | MEMORY | MASTER);
        }
        if self.cfg.chip.caps.contains(Caps::NO_ASPM) {
            Self::disable_aspm(pci);
        }
    }

    /// `mt76_pci_disable_aspm()`'s half for this function: clear
    /// `PCI_EXP_LNKCTL_ASPMC` (the upstream port's is the bus layer's).
    fn disable_aspm<C: PciConfig + ?Sized>(pci: &C) {
        use hw::pci::pcie::{ExpCap, Lnkctl};
        if let Some(cap) = ExpCap::find(pci)
            && cap.lnkctl(pci).get(Lnkctl::ASPMC) != 0
        {
            cap.modify_lnkctl(pci, |l| l.with(Lnkctl::ASPMC, 0));
        }
    }

    /// `mt7928_dma_shdl_lite_init()`: reset the light scheduler, its page
    /// sizes and packet limits, sequence and underflow checks on, the
    /// queue-to-group map, groups 0..=5 and 15 enabled with their quotas.
    fn dma_shdl_lite_init(&self) {
        use crate::regs::mt7928;
        let at = |o: u32| c3::MT_DMASHDL_LITE_BASE + o;
        self.chip_write(at(0x004), 1 << 18);
        self.chip_write(at(0x008), (0x10 << 16) | 0x7e0);
        self.chip_write(at(0x00c), (8 << 16) | 1);
        for o in [0x018, 0x01c, 0x020, 0x024] {
            self.chip_write(at(o), !0);
        }
        for (i, &v) in mt7928::Q2GROUP.iter().enumerate() {
            self.chip_write(at(0x028 + 4 * i as u32), v);
        }
        // "refill, set 0 to enable group 0,1,2,3,4,5 & 15"
        self.chip_write(at(0x010), 0xffff_7fc0);
        self.chip_write(at(0x014), !0);
        for g in 0..mt7928::GROUP_NUM {
            self.chip_write(at(0x100 + 4 * g as u32), mt7928::group_quota(g));
        }
    }

    // ------------------------------------------------------------------
    // Chip-space access
    // ------------------------------------------------------------------

    /// `mt7921_reg_map_l1()`, `mt7915_reg_map_l1()`/`_l2()`,
    /// `mt7925_reg_map_l1()`/`_l2()`: point the window at `addr` and
    /// return where to access it (an address the fixed map covers is
    /// returned as is). [`unmap`](Self::unmap) after the access.
    pub(crate) fn map(&self, addr: u32) -> Mapped {
        let remap = self.detected.chip.remap;
        match crate::remap::route(&remap, addr) {
            Route::Bar(o) => Mapped {
                at: o as usize,
                restore: None,
            },
            Route::Window {
                sel,
                mask,
                value,
                then,
                at,
            } => {
                let r: Reg<u32> = Reg::new(sel as usize);
                let v = self.regs.read(r);
                self.regs.write(r, (v & !mask) | value);
                if let Some((reg, a)) = then {
                    self.regs.write(Reg::<u32>::new(reg as usize), a);
                }
                // "use read to push write": its value is the selector's.
                let _ = self.regs.read(r);
                Mapped {
                    at: at as usize,
                    restore: remap.restore.then_some((sel as usize, v)),
                }
            }
            // "Access currently unsupported address": Linux uses offset 0.
            Route::Unmapped => Mapped {
                at: 0,
                restore: None,
            },
        }
    }

    /// `mt7925_reg_remap_restore()`: put a connac3 selector back.
    pub(crate) fn unmap(&self, m: Mapped) {
        if let Some((sel, v)) = m.restore {
            self.regs.write(Reg::<u32>::new(sel), v);
        }
    }

    pub(crate) fn chip_read(&self, addr: u32) -> Result<u32> {
        let m = self.map(addr);
        let v = self.regs.read(m.reg::<u32>());
        self.unmap(m);
        match v {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }

    pub(crate) fn chip_write(&self, addr: u32, v: u32) {
        let m = self.map(addr);
        self.regs.write(m.reg::<u32>(), v);
        self.unmap(m);
    }

    /// `mt76_rmw()` of a chip register: clear `clear`, set `set`.
    pub(crate) fn chip_rmw(&self, addr: u32, clear: u32, set: u32) -> Result<()> {
        let m = self.map(addr);
        let v = self.regs.read(m.reg::<u32>());
        if v == u32::MAX {
            self.unmap(m);
            return Err(Error::Gone);
        }
        self.regs.write(m.reg::<u32>(), (v & !clear) | set);
        self.unmap(m);
        Ok(())
    }

    /// Wait for `field` of the chip register at `addr` to read `want`,
    /// with the window held for the wait.
    #[allow(clippy::too_many_arguments)]
    pub(crate) async fn chip_wait<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        what: Wait,
        addr: u32,
        mask: u32,
        want: u32,
        bound: Bound,
    ) -> Result<u32> {
        let m = self.map(addr);
        let r = wait::field(
            hal,
            what,
            &self.regs,
            m.reg::<u32>(),
            hw::bits::Field::new(mask.trailing_zeros(), mask.count_ones()),
            want >> mask.trailing_zeros(),
            bound,
        )
        .await;
        self.unmap(m);
        Ok(r?)
    }

    pub(crate) fn present(&self) -> Result<()> {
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
        let m = self.map(chipaddr::MT_TOP_LPCR_HOST_BAND0);
        let r: Reg<TopLpcr> = m.reg();
        self.regs.write(r, TopLpcr(0).with(TopLpcr::DRV_OWN, 1));
        let w = wait::bit(
            hal,
            Wait::DriverOwn,
            &self.regs,
            r,
            TopLpcr::FW_OWN,
            false,
            self.cfg.timeouts.driver_own,
        )
        .await;
        self.unmap(m);
        w?;
        Ok(())
    }

    /// The band ownership `mcu_init` and `reset` take before the
    /// firmware: `mt7921e_driver_own()`, or on MT7925
    /// (`Caps::MCU_INIT_OWN_CYCLE`) `mt792xe_mcu_fw_pmctrl()` +
    /// `__mt792xe_mcu_drv_pmctrl()`.
    async fn band_own<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        if self.detected.chip.caps.contains(Caps::MCU_INIT_OWN_CYCLE) {
            self.fw_own(hal).await?;
            self.drv_own(hal).await
        } else {
            self.driver_own(hal).await
        }
    }

    /// The chip's subsystem reset ([`Wfsys`]).
    pub(crate) async fn wfsys_reset<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        match self.detected.chip.wfsys {
            Wfsys::Default(addr) => self.wfsys_reset_default(hal, addr).await,
            Wfsys::TopPwr => self.wfsys_reset_top_pwr(hal).await,
            Wfsys::SubsysRst => self.wfsys_reset_subsys(hal).await,
            Wfsys::Mt7927 => self.wfsys_reset_mt7927(hal).await,
        }
    }

    /// `mt792x_wfsys_reset_default()`: hold the WiFi subsystem in reset
    /// for 50 ms, release it, and wait for `WFSYS_SW_INIT_DONE`.
    #[allow(clippy::many_single_char_names)]
    async fn wfsys_reset_default<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        addr: u32,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let m = self.map(addr);
        let r: Reg<WfsysRst> = m.reg();
        let v = self.regs.read(r);
        if v.is_all_ones() {
            self.unmap(m);
            return Err(Error::Gone);
        }
        self.regs.write(r, v.with(WfsysRst::SW_RST_B, 0));
        self.unmap(m);
        hal.sleep(t.wfsys_hold).await;
        let m = self.map(addr);
        let r: Reg<WfsysRst> = m.reg();
        let v = self.regs.read(r);
        self.regs.write(r, v.with(WfsysRst::SW_RST_B, 1));
        let w = wait::bit(
            hal,
            Wait::WfsysInit,
            &self.regs,
            r,
            WfsysRst::SW_INIT_DONE,
            true,
            t.wfsys_init,
        )
        .await;
        self.unmap(m);
        w?;
        Ok(())
    }

    /// `mt7927_sema_status_read()`: point `MT7927_PCIE2AP_REMAP_WF_0_54` at
    /// the semaphore block, read `at`, put the window back.
    async fn mt7927_sema_status_read<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        at: usize,
    ) -> Result<()> {
        use crate::regs::mt7927;
        let t = self.cfg.timeouts;
        let remap = self.regs.read(regs::MT7927_PCIE2AP_REMAP_WF_0_54);
        if remap == u32::MAX {
            return Err(Error::Gone);
        }
        self.regs.write(
            regs::MT7927_PCIE2AP_REMAP_WF_0_54,
            (remap & !mt7927::PCIE2AP_REMAP_WF_0_54_MASK) | mt7927::PCIE2AP_REMAP_WF_0_54_VAL,
        );
        hal.sleep(t.remap_settle).await;
        // The status is read for its effect on the semaphore; Linux
        // discards the value. All ones is a device that left the bus.
        let v = self.regs.read(Reg::<u32>::new(at));
        self.regs.write(regs::MT7927_PCIE2AP_REMAP_WF_0_54, remap);
        hal.sleep(t.remap_settle).await;
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(())
    }

    /// `mt7927_wfsys_reset()`: the semaphore status, the CBInfra reset of
    /// the WiFi subsystem (held, released), the MCU handed its own
    /// ownership, the ROM's idle value awaited, the semaphore status again.
    async fn wfsys_reset_mt7927<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        use crate::regs::mt7927;
        let t = self.cfg.timeouts;
        self.mt7927_sema_status_read(hal, mt7927::SEMA_OWN_STA)
            .await?;
        let rst = regs::MT7927_CBINFRA_RGU_WF_RST;
        let v = self.regs.read(rst);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        self.regs
            .write(rst, v | mt7927::CBINFRA_RGU_WF_RST_WF_SUBSYS);
        hal.sleep(t.cbinfra_rst_hold).await;
        self.regs
            .modify(rst, |v| v & !mt7927::CBINFRA_RGU_WF_RST_WF_SUBSYS);
        hal.sleep(t.cbinfra_rst_settle).await;
        self.regs.write(regs::MT7927_CBINFRA_MCU_OWN_SET, 1);
        wait::field(
            hal,
            Wait::RomIdle,
            &self.regs,
            regs::MT7927_ROMCODE_INDEX,
            hw::bits::Field::new(0, 16),
            mt7927::MCU_IDLE_VALUE,
            t.rom_idle,
        )
        .await
        .inspect_err(|_| log!(hal, Error, "MT7927 WFSYS reset timeout"))?;
        self.mt7927_sema_status_read(hal, mt7927::SEMA_OWN_STA_REP)
            .await
    }

    /// `mt7921_pci_probe()` / `mt7925_pci_probe()` from the ownership
    /// handshake to the interrupt gates: firmware own, driver own, the chip
    /// id (refining the row: MT7920 behind `MT_HW_BOUND`, MT7902), on
    /// MT7925 `MT_HW_EMI_CTL_SLPPROT_EN`, the WiFi subsystem reset,
    /// `HOST_INT_ENA = 0`, `PCIE_MAC_INT_ENABLE = 0xff`. On the MT7915
    /// family: `mt7915_pci_probe()`'s half ([`Controller::power_on`]
    /// dispatches to it; see the `ap` module).
    pub async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<&'static Chip> {
        let r = self.power_on_inner(hal).await;
        self.settle(hal, &r, State::Owned);
        r
    }

    async fn power_on_inner<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<&'static Chip> {
        if !matches!(self.state, State::New | State::Stopped | State::Failed) {
            return Err(Invalid::State.into());
        }
        // A power cycle forgets every ring.
        self.detected.band1 = false;
        if self.cfg.chip.family == Family::Mt7915 {
            return self.ap_power_on(hal).await;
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
        // mt7925_pci_probe(): an MT7927/MT7928 function whose CHIPID reads
        // otherwise is "forcing chip=0x7927/0x7928".
        let shown = if chip.family == Family::Mt792x {
            id as u16
        } else {
            chip.chip_id
        };
        if shown != id as u16 {
            log!(
                hal,
                Info,
                "{} raw CHIPID={:#06x}, forcing chip={:#06x}",
                chip.name,
                id as u16,
                shown
            );
        }
        self.detected.rev = (u32::from(shown) << 16) | (rev & 0xff);
        log!(
            hal,
            Info,
            "ASIC revision: {:04x} ({})",
            self.detected.rev,
            chip.name
        );
        if chip.caps.contains(Caps::EMI_SLPPROT) {
            // mt76_rmw_field(dev, MT_HW_EMI_CTL, MT_HW_EMI_CTL_SLPPROT_EN, 1)
            self.chip_rmw(
                c3::MT_HW_EMI_CTL,
                c3::MT_HW_EMI_CTL_SLPPROT_EN,
                c3::MT_HW_EMI_CTL_SLPPROT_EN,
            )?;
        }
        self.wfsys_reset(hal).await?;
        self.regs.write(Reg::<u32>::new(chip.irq.enable), 0);
        self.chip_write(chip.pcie_mac_int, 0xff);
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
        if self.detected.chip.caps.contains(Caps::DISABLE_RST_PTR) {
            self.regs.write(regs::MT_WFDMA0_RST_DTX_PTR, !0);
            self.regs.write(regs::MT_WFDMA0_RST_DRX_PTR, !0);
        }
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
    /// delayed interrupts, the global configuration, both engines on, the
    /// chip's setup ([`WfdmaSetup`]), `MT_WFDMA_NEED_REINIT`, and the
    /// interrupt sources.
    fn dma_enable(&self) -> Result<()> {
        let chip = self.detected.chip;
        if chip.wfdma == WfdmaSetup::Mt7927 {
            // mt7927_dma_prefetch_setup(): PREFETCH_CTRL written back.
            self.regs.modify(regs::MT_WFDMA_PREFETCH_CTRL, |v| v);
        }
        for &(reg, v) in chip.prefetch {
            self.regs.write(Reg::<u32>::new(reg), v);
        }
        self.regs.write(regs::MT_WFDMA0_RST_DTX_PTR, !0);
        if chip.caps.contains(Caps::RST_DRX_PTR) {
            self.regs.write(regs::MT_WFDMA0_RST_DRX_PTR, !0);
        }
        self.regs.write(regs::MT_WFDMA0_PRI_DLY_INT_CFG0, 0);
        if chip.wfdma == WfdmaSetup::Mt7928 {
            self.regs
                .write(regs::MT_WFDMA0_GLO_CFG, regs::mt7928::GLO_CFG);
            // "set rxq threshold to 2"
            for i in 0..4 {
                self.regs.write(
                    regs::MT_WFDMA0_WPDMA_PAUSE_RXQ_TH.at(i, 4),
                    regs::mt7928::RXQ_TH,
                );
            }
            self.regs
                .write(regs::MT_WFDMA0_GLO_CFG_EXT0, regs::mt7928::GLO_CFG_EXT0);
        } else {
            self.regs.modify(regs::MT_WFDMA0_GLO_CFG, |g| {
                GloCfg(g.0 | GloCfg::ENABLE_CONFIG.0)
            });
        }
        self.regs
            .modify(regs::MT_WFDMA0_GLO_CFG, |g| GloCfg(g.0 | GloCfg::ENABLES.0));
        match chip.wfdma {
            WfdmaSetup::None => {}
            WfdmaSetup::Mt7925 => {
                // mt7925_wfdma_setup()
                self.chip_rmw(c3::MT_UWFDMA0_GLO_CFG_EXT1, 1 << 28, 1 << 28)?;
                self.regs.modify(regs::MT_WFDMA0_INT_RX_PRI, |v| v | 0x0f00);
                self.regs.modify(regs::MT_WFDMA0_INT_TX_PRI, |v| v | 0x7f00);
            }
            WfdmaSetup::Mt7927 => {
                // mt7927_wfdma_setup()
                self.regs.modify(regs::MT_WFDMA0_GLO_CFG, |g| {
                    g.with(GloCfg::ADDR_EXT_EN, 1)
                        .with(GloCfg::FW_DWLD_BYPASS_DMASHDL, 1)
                });
                self.regs.modify(regs::MT_WFDMA0_GLO_CFG, |g| {
                    g.with(GloCfg::CSR_LBK_RX_Q_SEL_EN, 0)
                });
                self.regs
                    .modify(regs::MT_WFDMA0_GLO_CFG_EXT1, |v| v | (1 << 28));
                self.regs.modify(regs::MT_WFDMA0_INT_RX_PRI, |v| v | 0x0f00);
                self.regs.modify(regs::MT_WFDMA0_INT_TX_PRI, |v| v | 0x7f00);
            }
            WfdmaSetup::Mt7928 => {
                // mt7928_wfdma_setup()
                self.regs.write(regs::MT_WFDMA0_INT_RX_PRI, 0);
                self.regs.write(regs::MT_WFDMA0_INT_TX_PRI, 0);
            }
        }
        self.regs
            .modify(regs::MT_WFDMA_DUMMY_CR, |v| v | regs::MT_WFDMA_NEED_REINIT);
        if self.cfg.interrupts {
            self.regs
                .write(Reg::<u32>::new(chip.irq.enable), chip.irq.all());
        }
        self.regs.modify(regs::MT_MCU2HOST_SW_INT_ENA, |v| {
            v.with(McuCmd::WAKE_RX_PCIE, 1)
        });
        Ok(())
    }

    /// Check the data rings the caller built against the chip's layout:
    /// band 0's always; band 1's when given (a DBDC chip with band 1
    /// rings, built at [`band1_layout`](Self::band1_layout), and the
    /// `MT_RXQ_BAND1_WA` buffers given at attach). Once band 1 is up, every
    /// call that re-programs the rings needs it again.
    pub(crate) fn check_rings<M2: Mmio, D2: DmaBuffer>(
        &self,
        tx: &TxRing<M2, D2>,
        rx: &RxRing<M2, D2>,
        band1: Option<&Band1<M2, D2>>,
    ) -> Result<()> {
        let l = self.detected.chip.layout;
        if tx.ring_regs() != l.tx_data.regs() || rx.ring_regs() != l.rx_data.regs() {
            return Err(Invalid::NoQueue.into());
        }
        match (band1, self.band1_layout()) {
            (None, _) if self.detected.band1 => Err(Invalid::NoQueue.into()),
            (None, _) => Ok(()),
            (Some(b), Some(l))
                if self.detected.dbdc
                    && self.ch.band1_wa_events.is_some()
                    && b.tx.ring_regs() == l.tx.regs()
                    && b.rx.ring_regs() == l.rx.regs() =>
            {
                Ok(())
            }
            (Some(_), _) => Err(Invalid::NoQueue.into()),
        }
    }

    /// `mt76_dma_tx_cleanup(q, true)` for every MCU ring.
    pub(crate) fn flush_mcu<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        self.ch.wm.flush(b, &self.regs)?;
        self.ch.fwdl.flush(b, &self.regs)?;
        if let Some(w) = &mut self.ch.wa {
            w.flush(b, &self.regs)?;
        }
        self.ch.pending = None;
        Ok(())
    }

    /// `MT76_STATE_MCU_RUNNING`: set when the firmware runs, cleared by a
    /// reset; on the MT7915 family commands then go to WA.
    pub(crate) const fn set_mcu_running(&mut self, on: bool) {
        self.ch.running = on;
    }

    /// `mt76_queue_tx_cleanup(.., MT_MCUQ_FWDL, false)`.
    pub(crate) fn reclaim_fwdl(&mut self) -> Result<()> {
        self.ch.fwdl.reclaim(&self.regs)?;
        Ok(())
    }

    /// Program every ring (`mt76_dma_queue_reset()` for each) and offer
    /// the event buffers; band 1's when given (checked by
    /// [`check_rings`](Self::check_rings)), which brings band 1 up.
    pub(crate) fn program_rings<B: Barrier + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        b: &B,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        band1: Option<&mut Band1<M2, D2>>,
    ) -> Result<()> {
        tx.program(b)?;
        self.ch.wm.program(b, &self.regs)?;
        self.ch.fwdl.program(b, &self.regs)?;
        self.ch.events.reset(b, &self.regs)?;
        if let Some(w) = &mut self.ch.wa {
            w.program(b, &self.regs)?;
        }
        if let Some(w) = &mut self.ch.wa_events {
            w.reset(b, &self.regs)?;
        }
        if let Some(w) = &mut self.ch.main_wa_events {
            w.reset(b, &self.regs)?;
        }
        rx.reset(b)?;
        self.detected.band1 = false;
        if let (Some(b1), Some(l)) = (band1, self.band1_layout()) {
            // mt7915_dma_init(): `phy2`'s transmit queue, then (dbdc_support)
            // MT_RXQ_BAND1 and MT_RXQ_BAND1_WA, `+ hif1_ofs` with a second
            // function.
            b1.tx.program(b)?;
            if let Some(w) = &mut self.ch.band1_wa_events {
                w.retarget(l.rx_wa.regs());
                w.reset(b, &self.regs)?;
            }
            b1.rx.reset(b)?;
            self.detected.band1 = true;
        }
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
        band1: Option<&mut Band1<M2, D2>>,
    ) -> Result<()> {
        let r = self.dma_init_inner(hal, tx, rx, band1).await;
        self.settle(hal, &r, State::DmaReady);
        r
    }

    async fn dma_init_inner<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        band1: Option<&mut Band1<M2, D2>>,
    ) -> Result<()> {
        if self.state != State::Owned {
            return Err(Invalid::State.into());
        }
        self.check_rings(tx, rx, band1.as_deref())?;
        if self.detected.chip.family == Family::Mt7915 {
            return self.ap_dma_init(hal, tx, rx, band1).await;
        }
        self.dma_disable(hal, true).await?;
        self.program_rings(hal, tx, rx, None)?;
        if self.detected.chip.family == Family::Mt792x {
            // mt7921_dma_init() (not mt7925_dma_init()).
            self.regs.write(regs::MT_WFDMA0_TX_RING_EXT_CTRL, 0x4);
        }
        if self.detected.chip.caps.contains(Caps::DMASHDL_LITE) {
            self.dma_shdl_lite_init();
        }
        self.dma_enable()?;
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
        self.flush_mcu(hal)?;
        if force {
            self.wfsys_reset(hal).await?;
        }
        self.dma_disable(hal, force).await?;
        self.program_rings(hal, tx, rx, None)?;
        self.dma_enable()?;
        self.ch.pending = None;
        Ok(())
    }

    /// `mt792x_wpdma_reinit_cond()`: if the WFDMA lost its configuration
    /// (`MT_WFDMA_NEED_REINIT` reads clear, after a deep power state),
    /// mask the interrupts and re-program it (no subsystem reset).
    /// Returns whether it had to. The MT7915 family has no such flag
    /// (`Ok(false)`).
    pub async fn reinit_if_needed<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
    ) -> Result<bool> {
        // mt792x_wpdma_reinit_cond(): `dev->skip_wpdma_reinit` (MT7928).
        if self.detected.chip.family == Family::Mt7915
            || self.detected.chip.caps.contains(Caps::NO_REINIT)
        {
            return Ok(false);
        }
        let v = self.regs.read(regs::MT_WFDMA_DUMMY_CR);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        if v & regs::MT_WFDMA_NEED_REINIT != 0 {
            return Ok(false);
        }
        self.check_rings(tx, rx, None)?;
        self.regs
            .write(Reg::<u32>::new(self.detected.chip.irq.enable), 0);
        self.chip_write(self.detected.chip.pcie_mac_int, 0);
        let r = self.wpdma_reset(hal, tx, rx, false).await;
        if r.is_err() {
            lifecycle::enter(hal, &mut self.state, State::Failed);
            return r.map(|()| true);
        }
        self.chip_write(self.detected.chip.pcie_mac_int, 0xff);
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
        mcu::encode_txd_for(
            self.detected.chip.parse.framing(),
            cmd,
            seq,
            payload.len(),
            &mut head,
        );
        let ring = self.ch.ring_for(cmd);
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
        if ev.is_none()
            && let Some(w) = &mut ch.main_wa_events
        {
            ev = w.next(b, &self.regs, &mut ch.scratch);
        }
        if ev.is_none()
            && self.detected.band1
            && let Some(w) = &mut ch.band1_wa_events
        {
            ev = w.next(b, &self.regs, &mut ch.scratch);
        }
        let len = match ev {
            None => return None,
            Some(Event::Dropped(len)) => return Some(Polled::Malformed { len }),
            Some(Event::Copied(len)) => len,
        };
        let event = &ch.scratch[..len];
        let parse = self.detected.chip.parse;
        let Some(rxd) = Rxd::decode_for(parse.framing(), event) else {
            return Some(Polled::Malformed { len });
        };
        Some(match mcu::classify(parse, &rxd) {
            Class::Packet => Polled::Packet { len },
            Class::Unsolicited => Polled::Unsolicited { rxd, len },
            Class::Coredump => {
                self.detected.fw_assert = true;
                Polled::Coredump { len }
            }
            Class::Response => match ch.pending {
                Some(p) => match mcu::answer(parse, p.cmd, p.seq, &rxd, event) {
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
        let ring = self.ch.ring_for(cmd);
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

    /// `mt76_connac_cb_mcu_patch_sem_ctrl()`.
    async fn cb_patch_sem<H: Hal + ?Sized>(&mut self, hal: &H, get: bool) -> Result<u8> {
        let op = if get {
            mcu::sem::GET
        } else {
            mcu::sem::RELEASE
        };
        let (v, _) = self
            .mcu(
                hal,
                Cmd::CB_PATCH_SEM_CONTROL,
                &op.to_le_bytes(),
                &mut |_| {},
            )
            .await?;
        Ok(v as u8)
    }

    /// `mt76_connac3_load_cb_patch()` (MT7928): take the CBMCU semaphore
    /// (done if the ROM says the patch is applied), download the signature
    /// image and apply it, download every other section and apply them,
    /// and release the semaphore whatever happened. Returns the file's
    /// `patch_ver`, `None` when already applied.
    pub async fn load_cb_patch<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        file: &[u8],
    ) -> Result<Option<u32>> {
        match self.cb_patch_sem(hal, true).await? {
            mcu::cb_sem::IS_DL => return Ok(None),
            mcu::cb_sem::GET_SEM_NEED_PATCH => {}
            v => {
                log!(hal, Error, "Failed to get cb patch semaphore {}", v);
                return Err(Fault::PatchSemaphore(v).into());
            }
        }
        let r = self.load_cb_patch_body(hal, file).await;
        if matches!(r, Err(Error::Gone)) {
            return r;
        }
        match self.cb_patch_sem(hal, false).await {
            Ok(mcu::cb_sem::REL_SEM_SUCCESS) => r,
            Ok(v) => {
                log!(hal, Error, "Failed to release cb patch semaphore");
                Err(Fault::PatchRelease(v).into())
            }
            Err(e) => Err(e),
        }
    }

    async fn load_cb_patch_body<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        file: &[u8],
    ) -> Result<Option<u32>> {
        let p = CbPatch::parse(file).inspect_err(|e| {
            log!(hal, Error, "Invalid CBMCU firmware: {}", e);
        })?;
        log!(
            hal,
            Info,
            "HW/SW Version: {:#x}, Pack Time: {}",
            p.patch_ver,
            p.pack_time
        );
        // "download global desc + sect map + cert section"
        self.cb_download(hal, &file[p.cert()])
            .await
            .inspect_err(|_| log!(hal, Error, "Download cb cert section request failed"))?;
        self.cb_finish(hal)
            .await
            .inspect_err(|_| log!(hal, Error, "CBMCU cert check fail"))?;
        // "download cbmcu idlm"
        for s in p.sections() {
            self.cb_download(hal, &file[s]).await?;
        }
        self.cb_finish(hal)
            .await
            .inspect_err(|_| log!(hal, Error, "Failed to start cb patch"))?;
        Ok(Some(p.patch_ver))
    }

    /// `mt76_connac_cb_mcu_init_download()` (`addr` 0: "meaningless for
    /// cbmcu fwdl") and the bytes.
    async fn cb_download<H: Hal + ?Sized>(&mut self, hal: &H, data: &[u8]) -> Result<()> {
        let mut req = [0u8; 8];
        req[4..8].copy_from_slice(&(data.len() as u32).to_le_bytes());
        self.mcu_ok(hal, Cmd::CB_PATCH_START_REQ, &req).await?;
        self.scatter(hal, data).await
    }

    /// `mt76_connac_cb_mcu_start_patch()`: its status must be 0.
    async fn cb_finish<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.mcu_ok(hal, Cmd::CB_PATCH_FINISH_REQ, &[0; 4]).await
    }

    /// `mt76_connac2_load_ram()` for the WM image: download every region
    /// and start it (`FW_START_REQ`).
    pub async fn load_ram<H: Hal + ?Sized>(&mut self, hal: &H, file: &[u8]) -> Result<RamInfo> {
        self.load_ram_as(hal, file, Image::Wm).await
    }

    /// `mt76_connac2_load_ram()`'s second half: the WA image
    /// (`DL_MODE_WORKING_PDA_CR4`, `FW_START_WORKING_PDA_CR4`).
    pub async fn load_ram_wa<H: Hal + ?Sized>(&mut self, hal: &H, file: &[u8]) -> Result<RamInfo> {
        self.load_ram_as(hal, file, Image::Wa).await
    }

    /// `mt76_connac3_load_phy_ram()` (MT7928): the PHY RAM image, downloaded
    /// in the WA mode (`DL_MODE_WORKING_PDA_CR4`) and started on the DSP
    /// (`FW_START_WORKING_PDA_DSP`).
    pub async fn load_phy_ram<H: Hal + ?Sized>(&mut self, hal: &H, file: &[u8]) -> Result<RamInfo> {
        self.load_ram_as(hal, file, Image::Phy).await
    }

    async fn load_ram_as<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        file: &[u8],
        image: Image,
    ) -> Result<RamInfo> {
        let which = match image {
            Image::Wm => "WM",
            Image::Wa => "WA",
            Image::Phy => "PHY",
        };
        let ram =
            Ram::parse(file, self.detected.chip.connac2, image != Image::Wm).inspect_err(|_| {
                log!(hal, Error, "Invalid firmware");
            })?;
        log!(
            hal,
            Info,
            "{} Firmware Version: {}, Build Time: {}",
            which,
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
        let (option, addr) = if image == Image::Phy {
            ram.start_dsp()
        } else {
            ram.start()
        };
        let mut req = [0u8; 8];
        req[0..4].copy_from_slice(&option.to_le_bytes());
        req[4..8].copy_from_slice(&addr.to_le_bytes());
        self.mcu_ok(hal, Cmd::FW_START_REQ, &req)
            .await
            .inspect_err(|_| {
                log!(hal, Error, "Failed to start {} firmware", which);
            })?;
        Ok(info)
    }

    /// `mt792x_load_firmware()`: restart the MCU (`NIC_POWER_CTRL`, no
    /// answer), wait for `FW_PWR_ON` (Linux only warns), (MT7928: the
    /// CBMCU patch), the patch, (MT7928: the PHY RAM), the RAM code, then
    /// `FW_N9_RDY`.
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
        if self.detected.chip.cb_patch.is_some() {
            self.detected.cb_patch = self.load_cb_patch(hal, fw.cb_patch).await?;
        }
        self.detected.patch = self.load_patch(hal, fw.patch).await?;
        if self.detected.chip.phy_ram.is_some() {
            self.detected.phy_ram = Some(self.load_phy_ram(hal, fw.phy_ram).await?);
        }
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
        if self.detected.chip.family == Family::Mt7915 {
            return self.ap_mcu_init(hal, fw).await;
        }
        self.band_own(hal).await?;
        self.chip_rmw(
            self.detected.chip.pcie_mac_pm,
            0,
            regs::MT_PCIE_MAC_PM_L0S_DIS,
        )?;
        self.load_firmware(hal, fw).await?;
        self.ch.fwdl.reclaim(&self.regs)?;
        self.ch.running = true;
        Ok(())
    }

    /// The whole bring-up: [`power_on`](Self::power_on),
    /// [`dma_init`](Self::dma_init), [`mcu_init`](Self::mcu_init).
    pub async fn start<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        band1: Option<&mut Band1<M2, D2>>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        self.power_on(hal).await?;
        self.dma_init(hal, tx, rx, band1).await?;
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
        band1: Option<&mut Band1<M2, D2>>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        let r = self.reset_inner(hal, tx, rx, band1, fw).await;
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
        band1: Option<&mut Band1<M2, D2>>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        self.check_rings(tx, rx, band1.as_deref())?;
        self.ch.running = false;
        if self.detected.chip.family == Family::Mt7915 {
            return self.ap_restart(hal, tx, rx, band1, fw).await;
        }
        self.drv_own(hal).await?;
        // mt792xe_mcu_drv_pmctrl() -> mt792x_wpdma_reinit_cond(); the
        // forced reset below re-programs everything either way.
        let enable = Reg::<u32>::new(self.detected.chip.irq.enable);
        self.regs.write(enable, 0);
        self.chip_write(self.detected.chip.pcie_mac_int, 0);
        self.ch.pending = None;
        self.wpdma_reset(hal, tx, rx, true).await?;
        self.detected.fw_assert = false;
        if self.cfg.interrupts {
            self.regs.write(enable, self.detected.chip.irq.all());
        }
        self.chip_write(self.detected.chip.pcie_mac_int, 0xff);
        self.band_own(hal).await?;
        self.load_firmware(hal, fw).await?;
        self.ch.fwdl.reclaim(&self.regs)?;
        self.ch.running = true;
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
        mut band1: Option<&mut Band1<M2, D2>>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        let tries = match self.cfg.recovery {
            Recovery::Linux => self.cfg.retries.reset.max(1),
            Recovery::Manual => 1,
        };
        let ap = self.detected.chip.family == Family::Mt7915;
        if ap {
            // mt7915_mac_reset_work(): "disable WA/WM WDT".
            self.ap_watchdog(false);
        }
        let mut last = Err(Error::Gone);
        for _ in 0..tries {
            last = self.reset(hal, tx, rx, band1.as_deref_mut(), fw).await;
            match &last {
                Ok(()) | Err(Error::Gone) => break,
                Err(e) => log!(hal, Warn, "chip reset failed: {e}"),
            }
        }
        if last.is_err() && !matches!(last, Err(Error::Gone)) {
            log!(hal, Error, "chip reset failed");
        }
        if ap && last.is_ok() {
            // "enable WA/WM WDT".
            self.ap_watchdog(true);
        }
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
        band1: Option<&mut Band1<M2, D2>>,
    ) -> Result<()> {
        let r = self.stop_inner(hal, tx, rx, band1).await;
        self.settle(hal, &r, State::Stopped);
        r
    }

    async fn stop_inner<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        band1: Option<&mut Band1<M2, D2>>,
    ) -> Result<()> {
        self.check_rings(tx, rx, band1.as_deref())?;
        if self.detected.chip.family == Family::Mt7915 {
            return self.ap_stop(hal, tx, rx, band1).await;
        }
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
        self.flush_mcu(hal)?;
        let _ = rx.reset(hal)?;
        self.ch.running = false;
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
                512 * 2048,
                0,
                0,
                0,
                0,
                0,
                0
            ]
        );
        let g = Geometry::for_chip(&crate::chip::MT7916);
        assert_eq!((g.wa, g.main_wa_events, g.events), (256, 512, 512));
        assert_eq!(g.band1_wa_events, 512);
        assert_eq!(Geometry::for_chip(&MT7902).wa_events, 0);
        let c = Config::with_chip(PciKey::new(hw::PciId::new(0x14c3, 0x7915)), &MT7915);
        assert_eq!((c.retries.mcu, c.timeouts.mcu.limit), (1, ms(5000)));
    }
}
