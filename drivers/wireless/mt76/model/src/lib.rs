//! # halos-mt76-model
//!
//! A software MediaTek mt76 PCIe chip behind BAR0, implementing
//! [`sim::Device`], for each family the driver brings up: the connac2
//! clients (MT7921, MT7922, MT7920, MT7902), the connac3 clients (MT7925,
//! MT7927, MT7928) and the connac2 AP chips (MT7915 with two WFDMA
//! engines, MT7916 with one), optionally with an MT7915-family second PCIe
//! function.
//!
//! * Register access as the chip decodes it: the fixed map (BAR offsets
//!   that stand for chip addresses), the L1 window and the L2 path of each
//!   family's remap ([`mt76::remap::window_target`]), MT7925's selector
//!   (which must be put back after each windowed access: an access to
//!   anything else while it is left pointing elsewhere is a protocol
//!   violation in [`FwLog::rejected`]);
//! * the power-control ownership handshake (`MT_CONN_ON_LPCTL`), band
//!   ownership (`MT_TOP_LPCR_HOST_BAND*`: `FW_OWN` on the clients,
//!   `FW_OWN_STAT` on the AP chips), the chip id registers, and the WiFi
//!   subsystem reset of each family: `WFSYS_SW_RST_B` (clients; MT7925 also
//!   wants `MT_HW_EMI_CTL_SLPPROT_EN` first), MT7915's keyed
//!   `MT_TOP_PWR_CTRL` sequence with the ROM's `MT_MCU_DUMMY_DEFAULT`
//!   handshake, MT7916's `MT_WF_SUBSYS_RST`, MT7927's CBInfra reset (the
//!   semaphore status must be read through `MT7927_PCIE2AP_REMAP_WF_0_54`
//!   before it; the ROM idles only after `MT7927_CBINFRA_MCU_OWN_SET`); a
//!   subsystem reset forgets the WFDMA and the firmware but not
//!   `MT_TOP_MISC` (as on hardware);
//! * the WFDMA engines (WFDMA0, MT7915's WFDMA1, and their PCIe1 copies):
//!   `GLO_CFG`, ring register blocks, `RST_DTX_PTR`/`RST_DRX_PTR`,
//!   interrupt status (write one to clear) and mask at the family's
//!   offsets, `MT_MCU_CMD`; transmit rings are consumed when their engine's
//!   transmit DMA is on and the doorbell is written, receive rings filled
//!   into the buffers the host posted;
//! * a minimal MCU firmware speaking each family's framing (connac2 or
//!   connac3 command descriptors and event headers; a descriptor of the
//!   other generation is rejected): the ROM's patch semaphore, downloads,
//!   `PATCH_FINISH_REQ`, `FW_START_REQ` (the WM image; on the AP chips
//!   then the WA image, which must come second and be downloaded with
//!   `DL_MODE_WORKING_PDA_CR4`), `NIC_POWER_CTRL`, `CE_QUERY(REG_READ)`,
//!   and a generic success for anything else. The AP firmware listens only
//!   once band 0 is driver-owned, only on the WM ring until it runs and
//!   only on the WA ring after; answers to WA-targeted commands come on
//!   the WA event ring. Readiness is `MT_CONN_ON_MISC` (clients) or
//!   `MT_TOP_MISC` (`FW_STATE_FW_DOWNLOAD` after a restart, `FW_STATE_RDY`
//!   once WM and WA run);
//! * DBDC band 1 (MT7915 with `MT_HW_BOUND` bit 5, MT7916): frames on
//!   `MT_TXQ_BAND1` echo to `MT_RXQ_BAND1` with a WA transmit-free
//!   notification on `MT_RXQ_BAND1_WA`, both on the second function's
//!   engine copies (and its `MT_INT1_SOURCE_CSR`) once
//!   `MT_WFDMA_HOST_CONFIG_PDMA_BAND` routes band 1 there; a ring the host
//!   did not program receives nothing; a single-band chip refuses band 1
//!   frames;
//! * MT7927: a firmware download is dropped unless `GLO_CFG` bypasses the
//!   DMA scheduler (`mt7927_wfdma_setup()`); MT7928: the CBMCU patch
//!   (`CB_PATCH_*`) must be applied before the ROM patch semaphore is
//!   granted, the PHY RAM started on the DSP before the WM RAM, and band
//!   0's frames are admitted only with the light scheduler configured;
//! * the MT7915 family's SER handshake ([`Mt76Model::ser_trigger`]): the
//!   firmware answers `MT_MCU_INT_EVENT` writes in order (`DMA_STOPPED` →
//!   `RESET_DONE`, `DMA_INIT` (only after the host stopped the DMA) →
//!   `RECOVERY_DONE`, `RESET_DONE` → `NORMAL_STATE`) and rejects any other
//!   order; watchdogs ([`Mt76Model::watchdog`]);
//! * the second PCIe function's BAR at [`HIF2_BAR`] (`MT_PCIE_RECOG_ID`
//!   mirrors the first function's);
//! * an rx/tx echo; firmware events ([`Mt76Model::assert_fw`],
//!   [`Mt76Model::unsolicited`]); faults ([`Fault`]) and surprise removal
//!   ([`Mt76Model::vanish`]).
//!
//! The model decodes with `mt76::regs`, `mt76::wire`, `mt76::remap` and
//! the chip rows; its behaviour is written here, from the device's side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{HashMap, VecDeque};
use std::time::Duration;

use hw::Instant;
use hw::pci::{PciKey, vendor};
use mt76::chip::{self, Caps, Chip, Family, WfdmaSetup, Wfsys};
use mt76::regs::{self, ap_chip, chip as chipaddr, connac3_chip, fw_state, int};
use mt76::remap::{L2, window_target};
use mt76::wire::desc::{self, Desc};
use mt76::wire::fw::dl_mode;
use mt76::wire::mcu::{self, Cmd, Framing, Rxd, Txd, eid, pkt_type};
use sim::pci::ConfigBytes;
use sim::{Ctx, Device, Presence, Width};

/// Where the model puts the second PCIe function's BAR0 in its register
/// space (tests reach it through `hw::Window`).
pub const HIF2_BAR: usize = 0x40_0000;

/// What the chip is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id (`14c3:xxxx`); the default is MT7921 (`0x7961`).
    pub device_id: u16,
    /// `MT_HW_CHIPID`.
    pub chip_id: u16,
    /// `MT_HW_REV`.
    pub rev: u8,
    /// `MT_HW_BOUND` (bit 7: an MT7920; bit 5: MT7915 DBDC).
    pub hw_bound: u32,
    /// Ownership handshakes: request to `OWN_SYNC`/`FW_OWN` change.
    pub own_latency: Duration,
    /// Subsystem reset release to `WFSYS_SW_INIT_DONE` / the ROM's
    /// `MT_MCU_DUMMY_DEFAULT`.
    pub wfsys_latency: Duration,
    /// A command to its answer.
    pub mcu_latency: Duration,
    /// `FW_START_REQ` to ready.
    pub boot_latency: Duration,
    /// The ROM patch is already applied (`PATCH_IS_DL`), as after a warm
    /// reboot; a subsystem reset keeps it.
    pub patch_preloaded: bool,
    /// Echo data frames from the band 0 transmit ring to its receive ring.
    pub echo: bool,
    /// An MT7915-family chip with its second PCIe function (at
    /// [`HIF2_BAR`]).
    pub second_function: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            device_id: 0x7961,
            chip_id: 0x7961,
            rev: 0x00,
            hw_bound: 0,
            own_latency: Duration::from_micros(200),
            wfsys_latency: Duration::from_millis(1),
            mcu_latency: Duration::from_micros(30),
            boot_latency: Duration::from_millis(2),
            patch_preloaded: false,
            echo: true,
            second_function: false,
        }
    }
}

impl ModelConfig {
    /// An MT7915 (`14c3:7915`), DBDC.
    #[must_use]
    pub fn mt7915() -> Self {
        Self {
            device_id: 0x7915,
            chip_id: 0x7915,
            hw_bound: 1 << 5,
            ..Self::default()
        }
    }
    /// An MT7916 (`14c3:7906`).
    #[must_use]
    pub fn mt7916() -> Self {
        Self {
            device_id: 0x7906,
            chip_id: 0x7906,
            ..Self::default()
        }
    }
    /// An MT7925 (`14c3:7925`).
    #[must_use]
    pub fn mt7925() -> Self {
        Self {
            device_id: 0x7925,
            chip_id: 0x7925,
            ..Self::default()
        }
    }
    /// An MT7927 (`14c3:7927`) whose `MT_HW_CHIPID` reads the die's
    /// `0x6639` (the driver forces `0x7927`, as Linux does).
    #[must_use]
    pub fn mt7927() -> Self {
        Self {
            device_id: 0x7927,
            chip_id: 0x6639,
            ..Self::default()
        }
    }
    /// An MT7928 (`14c3:7928`).
    #[must_use]
    pub fn mt7928() -> Self {
        Self {
            device_id: 0x7928,
            chip_id: 0x7928,
            ..Self::default()
        }
    }
}

/// A fault to inject. Faults stay until [`Mt76Model::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `OWN_SYNC` / `FW_OWN_STAT` never follows a request.
    OwnStuck,
    /// The subsystem reset never finishes (`WFSYS_SW_INIT_DONE`, the ROM's
    /// `MT_MCU_DUMMY_DEFAULT`).
    WfsysStuck,
    /// The DMA engines stay busy.
    DmaBusy,
    /// The firmware never answers commands (it still consumes them).
    Silent,
    /// The firmware answers with the wrong sequence first, then right.
    WrongSeqFirst,
    /// The patch semaphore is held by someone else.
    SemaphoreBusy,
    /// `PATCH_FINISH_REQ` answers 1.
    PatchFails,
    /// The firmware never reports ready.
    NeverReady,
    /// The firmware answers this many commands, then goes silent.
    SilentAfter(u32),
    /// The SER firmware never reports `RESET_DONE`.
    SerStuck,
}

/// What the firmware has been sent.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FwLog {
    /// Every command: `(cmd id, ext id, seq, uni)`.
    pub commands: Vec<(u16, u8, u8, bool)>,
    /// Which ring each command arrived on: `'M'` WM, `'A'` WA.
    pub rings: Vec<char>,
    /// Completed downloads, in order: `(address, bytes, mode)`.
    pub downloads: Vec<(u32, Vec<u8>, u32)>,
    /// `FW_START_REQ`'s `(option, addr)` for the WM image.
    pub started: Option<(u32, u32)>,
    /// `FW_START_REQ`'s `(option, addr)` for the WA image.
    pub started_wa: Option<(u32, u32)>,
    /// Download data that arrived with no download open, or beyond the
    /// announced length.
    pub stray_scatter: usize,
    /// Data frames seen on the band 0 transmit ring.
    pub frames: Vec<Vec<u8>>,
    /// Data frames seen on band 1's transmit ring (`MT_TXQ_BAND1`).
    pub band1_frames: Vec<Vec<u8>>,
    /// Protocol violations the chip refused, in order.
    pub rejected: Vec<&'static str>,
    /// `MT_MCU_INT_EVENT` writes, in order.
    pub ser_events: Vec<u32>,
    /// Subsystem resets performed.
    pub wfsys_resets: u32,
    /// MT7928: completed CBMCU downloads (`CB_PATCH_START_REQ` + scatter),
    /// in order.
    pub cb_downloads: Vec<Vec<u8>>,
    /// `FW_START_REQ`'s `(option, addr)` for MT7928's PHY RAM.
    pub started_phy: Option<(u32, u32)>,
    /// MT7927: the semaphore status reads (`MT7927_SEMA_OWN_STA`, `_REP`).
    pub sema_reads: Vec<usize>,
}

#[derive(Debug, Clone, Copy, Default)]
struct RingRegs {
    base: u32,
    size: u32,
    cpu: u32,
    dma: u32,
}

/// One WFDMA engine (or its PCIe1 copy).
#[derive(Debug, Clone)]
struct Engine {
    base: usize,
    glo_cfg: u32,
    tx: [RingRegs; 32],
    rx: [RingRegs; 8],
}

impl Engine {
    fn new(base: usize) -> Self {
        Self {
            base,
            glo_cfg: 0,
            tx: [RingRegs::default(); 32],
            rx: [RingRegs::default(); 8],
        }
    }
    fn reset(&mut self) {
        *self = Self::new(self.base);
    }
}

#[derive(Debug, Clone)]
struct Download {
    addr: u32,
    len: u32,
    mode: u32,
    data: Vec<u8>,
    /// A CBMCU download (`CB_PATCH_START_REQ`).
    cb: bool,
}

/// The firmware's state.
#[derive(Debug, Clone, Default)]
struct Firmware {
    sem: bool,
    patch_applied: bool,
    open: Option<Download>,
    wm_started: bool,
    wa_started: bool,
    /// Ready (`FW_N9_RDY`, `FW_STATE_RDY`) from this time.
    ready_at: Option<Instant>,
    answered: u32,
    wrong_seq_sent: bool,
    /// Asserted: consumes commands, answers nothing, until a subsystem
    /// reset.
    asserted: bool,
    /// MT7928: the CBMCU patch semaphore is held.
    cb_sem: bool,
    /// MT7928: CBMCU patch applications (`CB_PATCH_FINISH_REQ`) so far; the
    /// patch is applied after the signature and the sections (2).
    cb_finishes: u32,
    /// MT7928: the PHY RAM runs on the DSP.
    phy_started: bool,
}

/// The SER handshake's progress.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Ser {
    #[default]
    Idle,
    /// `STOP_DMA` raised, waiting for `DMA_STOPPED`.
    Triggered,
    /// `RESET_DONE` raised, waiting for `DMA_INIT`.
    ResetDone,
    /// `RECOVERY_DONE` raised, waiting for the host's `RESET_DONE`.
    Recovered,
}

/// MT7915's `MT_TOP_PWR_CTRL` sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum TopPwr {
    #[default]
    Hardware,
    /// Under software control, out of reset.
    Software,
    /// Under software control, held in reset.
    Held,
    /// Released; the ROM restarts.
    Released,
}

/// The software chip.
#[derive(Debug)]
pub struct Mt76Model {
    cfg: ModelConfig,
    chip: &'static Chip,
    presence: Presence,
    faults: Vec<Fault>,
    regs: HashMap<usize, u32>,
    chip_regs: HashMap<u32, u32>,
    l1: u32,
    l2: u32,
    l2_addr: u32,
    /// `OWN_SYNC` (firmware owns) and when it changes next.
    own: (bool, Option<(Instant, bool)>),
    /// Band ownership: firmware owns, and when the driver gets it.
    band_fw_own: [(bool, Option<Instant>); 2],
    /// `SW_RST_B` and when `INIT_DONE` sets.
    wfsys: (bool, Option<Instant>),
    emi_slpprot: bool,
    top_pwr: TopPwr,
    /// MT7927: `MT7927_PCIE2AP_REMAP_WF_0_54`.
    pcie2ap: u32,
    /// MT7927: `MT7927_CBINFRA_RGU_WF_RST_WF_SUBSYS` held, then released
    /// and waiting for `MT7927_CBINFRA_MCU_OWN_SET`.
    rgu: (bool, bool),
    /// When the ROM rewrites `MT_MCU_DUMMY_DEFAULT`.
    rom_done_at: Option<Instant>,
    top_misc: u32,
    engines: Vec<Engine>,
    int_sta: u32,
    int_ena: u32,
    /// `MT_INT1_SOURCE_CSR` / `MT_INT1_MASK_CSR`: the second PCIe function's.
    int1_sta: u32,
    int1_ena: u32,
    mcu_cmd: u32,
    dummy_cr: u32,
    recog_id: u32,
    fw: Firmware,
    ser: Ser,
    ser_dma_off: bool,
    /// `MT_MCU_CMD` bits due at a time.
    due: VecDeque<(Instant, u32)>,
    /// Messages for receive rings (by register block), waiting for their
    /// time.
    scheduled: VecDeque<(Instant, usize, Vec<u8>)>,
    /// Messages for receive rings, waiting for a posted buffer.
    pending: HashMap<usize, VecDeque<Vec<u8>>>,
    log: FwLog,
}

/// The PCI configuration space of the function `cfg` describes.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let mut c = ConfigBytes::new()
        .with_id(hw::PciId::new(vendor::MEDIATEK, cfg.device_id))
        .with_class(0x02_8000);
    // A PCI Express capability (v2, endpoint) with ASPM L1 enabled in
    // Link Control, as firmware leaves it.
    let mut body = [0u8; 0x3a];
    body[0] = 0x02;
    body[0x0e] = 0x02;
    c.add_capability(hw::pci::PCI_CAP_ID_EXP, 0x3c, &body);
    c
}

impl Mt76Model {
    /// A powered chip, owned by its firmware, nothing configured.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let bound =
            mt76::quirks::board_for(PciKey::new(hw::PciId::new(vendor::MEDIATEK, cfg.device_id)))
                .unwrap_or(&chip::MT7921);
        let chip = if bound.family == Family::Mt792x {
            chip::ALL
                .iter()
                .copied()
                .find(|c| c.chip_id == cfg.chip_id && c.family == Family::Mt792x)
                .unwrap_or(bound)
        } else {
            bound
        };
        let mut engines = vec![Engine::new(regs::MT_WFDMA0_BASE)];
        if let Some(ap) = chip.ap {
            engines.extend(ap.wfdma1.map(Engine::new));
            let copies: Vec<_> = engines
                .iter()
                .map(|e| Engine::new(e.base + regs::ap::HIF1_OFS))
                .collect();
            engines.extend(copies);
        }
        let fw = Firmware {
            patch_applied: cfg.patch_preloaded,
            ..Firmware::default()
        };
        Self {
            chip,
            presence: Presence::new(HIF2_BAR * 2),
            faults: Vec::new(),
            regs: HashMap::new(),
            chip_regs: HashMap::new(),
            l1: 0,
            l2: 0,
            l2_addr: 0,
            own: (true, None),
            band_fw_own: [(true, None); 2],
            wfsys: (true, Some(Instant::ZERO)),
            emi_slpprot: false,
            top_pwr: TopPwr::Hardware,
            pcie2ap: 0,
            rgu: (false, false),
            rom_done_at: None,
            top_misc: 0,
            engines,
            int_sta: 0,
            int_ena: 0,
            int1_sta: 0,
            int1_ena: 0,
            mcu_cmd: 0,
            dummy_cr: 0,
            recog_id: 0,
            fw,
            ser: Ser::Idle,
            ser_dma_off: false,
            due: VecDeque::new(),
            scheduled: VecDeque::new(),
            pending: HashMap::new(),
            log: FwLog::default(),
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The chip row the model plays.
    #[must_use]
    pub const fn chip(&self) -> &'static Chip {
        self.chip
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// Leave the bus: every read floats high, writes are lost.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// What the firmware was sent.
    #[must_use]
    pub const fn log(&self) -> &FwLog {
        &self.log
    }
    /// Is the RAM firmware running?
    #[must_use]
    pub fn running(&self, now: Instant) -> bool {
        self.fw.ready_at.is_some_and(|t| now >= t)
    }
    /// Is the ROM patch applied?
    #[must_use]
    pub const fn patch_applied(&self) -> bool {
        self.fw.patch_applied
    }
    /// A chip-space register as the model holds it (what the driver wrote
    /// to a register the model has no behaviour for).
    #[must_use]
    pub fn chip_reg(&self, addr: u32) -> u32 {
        self.chip_regs.get(&addr).copied().unwrap_or(0)
    }
    /// `GLO_CFG` of the engine (or PCIe1 copy) at `base`.
    #[must_use]
    pub fn glo_cfg(&self, base: usize) -> Option<u32> {
        self.engines
            .iter()
            .find(|e| e.base == base)
            .map(|e| e.glo_cfg)
    }
    /// Does the firmware own band `band` (`MT_TOP_LPCR_HOST_BAND`)?
    #[must_use]
    pub fn band_fw_owned(&self, band: usize, now: Instant) -> bool {
        match self.band_fw_own[band] {
            (_, Some(t)) if now >= t => false,
            (o, _) => o,
        }
    }

    /// Is the SER handshake finished (or never started)?
    #[must_use]
    pub fn ser_idle(&self) -> bool {
        self.ser == Ser::Idle
    }
    /// Lose the WFDMA configuration (as after a deep power state):
    /// `MT_WFDMA_NEED_REINIT` reads clear.
    pub fn lose_config(&mut self) {
        self.dummy_cr &= !regs::MT_WFDMA_NEED_REINIT;
    }

    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }

    fn reject(&mut self, why: &'static str) {
        self.log.rejected.push(why);
    }

    fn framing(&self) -> Framing {
        self.chip.parse.framing()
    }

    /// The firmware asserts: it streams a core dump of `bytes` in events of
    /// up to `chunk` bytes each (`MCU_EVENT_COREDUMP`; connac3:
    /// `MCU_UNI_EVENT_COREDUMP`, unsolicited). The MT7915 family has no
    /// such event: use [`watchdog`](Self::watchdog).
    pub fn assert_fw(&mut self, cx: &mut Ctx, bytes: &[u8], chunk: usize) {
        let (id, option) = match self.framing() {
            Framing::Connac2 => (eid::COREDUMP, 0),
            Framing::Connac3 => (
                mcu::MCU_UNI_EVENT_COREDUMP,
                mcu::MCU_UNI_CMD_UNSOLICITED_EVENT,
            ),
        };
        for part in bytes.chunks(chunk.max(1)) {
            let ev = self.event(id, 0, 0, option, part);
            let ring = self.event_ring(cx.now(), false);
            self.schedule(cx, ring, ev);
        }
        self.fw.asserted = true;
    }

    /// The firmware sends an event with `eid`, sequence 0 (unsolicited;
    /// connac3 marks it so).
    pub fn unsolicited(&mut self, cx: &mut Ctx, event_id: u8, body: &[u8]) {
        let option = match self.framing() {
            Framing::Connac2 => 0,
            Framing::Connac3 => mcu::MCU_UNI_CMD_UNSOLICITED_EVENT,
        };
        let ev = self.event(event_id, 0, 0, option, body);
        let ring = self.event_ring(cx.now(), false);
        self.schedule(cx, ring, ev);
    }

    /// Raise `MT_MCU_CMD` bits and their interrupt.
    pub fn mcu_cmd(&mut self, bits: u32) {
        self.mcu_cmd |= bits;
        self.int_sta |= int::MCU_CMD;
    }

    /// The firmware (WM, or WA with `wa`) crashed: its watchdog bit in
    /// `MT_MCU_CMD`; it answers nothing until a full restart.
    pub fn watchdog(&mut self, wa: bool) {
        self.mcu_cmd(if wa { 1 << 31 } else { 1 << 30 });
        self.fw.asserted = true;
    }

    /// The firmware asks for L1 system error recovery
    /// (`MT_MCU_CMD_STOP_DMA`).
    pub fn ser_trigger(&mut self) {
        self.ser = Ser::Triggered;
        self.ser_dma_off = false;
        self.mcu_cmd(1 << 2);
    }

    fn event_ring(&self, now: Instant, wa_answer: bool) -> usize {
        let l = self.chip.layout;
        match self.chip.family {
            Family::Mt792x => match l.rx_mcu_wa {
                Some(r) if self.running(now) => r.base,
                _ => l.rx_mcu.base,
            },
            Family::Mt7925 => l.rx_mcu.base,
            Family::Mt7915 => match l.rx_mcu_wa {
                Some(r) if wa_answer => r.base,
                _ => l.rx_mcu.base,
            },
        }
    }

    fn schedule(&mut self, cx: &mut Ctx, ring: usize, msg: Vec<u8>) {
        let at = cx.now() + self.cfg.mcu_latency;
        self.scheduled.push_back((at, ring, msg));
        cx.wake_at(at);
    }

    fn raise_later(&mut self, cx: &mut Ctx, bits: u32) {
        let at = cx.now() + self.cfg.mcu_latency;
        self.due.push_back((at, bits));
        cx.wake_at(at);
    }

    /// A WA transmit-free notification (`PKT_TYPE_TXRX_NOTIFY`) carrying
    /// `body`.
    fn notify(&self, body: &[u8]) -> Vec<u8> {
        let f = self.framing();
        let n = f.rxd_len();
        let total = n + body.len();
        let rxd = Rxd {
            rx_len: total as u16,
            pkt_flag: 0,
            pkt_type: pkt_type::TXRX_NOTIFY,
            len: (total - (n - 12)) as u16,
            pkt_type_id: 0,
            eid: 0,
            seq: 0,
            option: 0,
            ext_eid: 0,
            s2d: 0,
        };
        let mut v = vec![0u8; n];
        rxd.encode_for(f, &mut v);
        v.extend_from_slice(body);
        v
    }

    /// An MCU event in the chip's framing: the header, then `body`.
    fn event(&self, event_id: u8, seq: u8, ext: u8, option: u8, body: &[u8]) -> Vec<u8> {
        let f = self.framing();
        let n = f.rxd_len();
        let total = n + body.len();
        let rxd = Rxd {
            rx_len: total as u16,
            pkt_flag: 0,
            pkt_type: pkt_type::RX_EVENT,
            len: (total - (n - 12)) as u16,
            pkt_type_id: 0,
            eid: event_id,
            seq,
            option,
            ext_eid: ext,
            s2d: 0,
        };
        let mut v = vec![0u8; n];
        rxd.encode_for(f, &mut v);
        v.extend_from_slice(body);
        v
    }

    // ------------------------------------------------------------------
    // Time-driven state
    // ------------------------------------------------------------------

    fn own_sync(&mut self, now: Instant) -> bool {
        if let Some((t, v)) = self.own.1
            && now >= t
        {
            self.own = (v, None);
        }
        self.own.0
    }

    fn band_fw_own(&mut self, band: usize, now: Instant) -> bool {
        if let Some(t) = self.band_fw_own[band].1
            && now >= t
        {
            self.band_fw_own[band] = (false, None);
        }
        self.band_fw_own[band].0
    }

    fn init_done(&self, now: Instant) -> bool {
        if self.chip.wfsys == Wfsys::Mt7927 {
            return self.rom_done(now);
        }
        self.wfsys.0 && self.wfsys.1.is_some_and(|t| now >= t)
    }

    fn rom_done(&self, now: Instant) -> bool {
        self.rom_done_at.is_some_and(|t| now >= t)
    }

    /// `MT_CONN_ON_MISC` on the clients.
    fn conn_on_misc(&self, now: Instant) -> u32 {
        if self.running(now) {
            regs::MT_TOP_MISC2_FW_N9_RDY
        } else if self.init_done(now) {
            regs::MT_TOP_MISC2_FW_PWR_ON
        } else {
            0
        }
    }

    /// `MT_TOP_MISC` on the AP chips.
    fn top_misc(&self, now: Instant) -> u32 {
        if self.running(now) {
            fw_state::RDY
        } else {
            self.top_misc
        }
    }

    /// The subsystem forgets its configuration and its firmware (a
    /// preloaded patch survives; `MT_TOP_MISC` too).
    fn subsystem_reset(&mut self) {
        for e in &mut self.engines {
            e.reset();
        }
        self.int_sta = 0;
        self.int1_sta = 0;
        self.dummy_cr = 0;
        self.mcu_cmd = 0;
        self.scheduled.clear();
        self.due.clear();
        self.pending.clear();
        self.ser = Ser::Idle;
        self.band_fw_own = [(true, None); 2];
        self.fw = Firmware {
            patch_applied: self.cfg.patch_preloaded,
            ..Firmware::default()
        };
        self.log.wfsys_resets += 1;
    }

    // ------------------------------------------------------------------
    // Chip space
    // ------------------------------------------------------------------

    fn band_of(addr: u32) -> Option<usize> {
        (0..2).find(|&b| addr == ap_chip::top_lpcr_host_band(b as u8))
    }

    fn chip_read(&mut self, cx: &mut Ctx, addr: u32) -> u32 {
        let now = cx.now();
        let ap = self.chip.family == Family::Mt7915;
        match addr {
            chipaddr::MT_HW_CHIPID => u32::from(self.cfg.chip_id),
            chipaddr::MT_HW_REV => u32::from(self.cfg.rev),
            chipaddr::MT_HW_BOUND => self.cfg.hw_bound,
            chipaddr::MT_TOP_MISC if ap => self.top_misc(now),
            ap_chip::MT_WFDMA_EXT_CSR_HIF_MISC => 0,
            connac3_chip::MT_HW_EMI_CTL => u32::from(self.emi_slpprot) << 1,
            a if matches!(self.chip.wfsys, Wfsys::Default(w) if w == a) => {
                u32::from(self.wfsys.0) | (u32::from(self.init_done(now)) << 4)
            }
            a if Self::band_of(a).is_some() => {
                let band = Self::band_of(a).unwrap_or(0);
                let fw_own = u32::from(self.band_fw_own(band, now));
                if ap { fw_own << 2 } else { fw_own }
            }
            a => self.chip_regs.get(&a).copied().unwrap_or(0),
        }
    }

    fn chip_write(&mut self, cx: &mut Ctx, addr: u32, v: u32) {
        let now = cx.now();
        match addr {
            a if matches!(self.chip.wfsys, Wfsys::Default(w) if w == a) => {
                let rst_b = v & 1 != 0;
                if !rst_b && self.wfsys.0 {
                    self.subsystem_reset();
                    self.wfsys = (false, None);
                } else if rst_b && !self.wfsys.0 {
                    let mut done = !self.has(Fault::WfsysStuck);
                    if self.chip.family == Family::Mt7925 && !self.emi_slpprot {
                        self.reject("subsystem released without MT_HW_EMI_CTL_SLPPROT_EN");
                        done = false;
                    }
                    self.wfsys = (true, done.then(|| now + self.cfg.wfsys_latency));
                }
            }
            connac3_chip::MT_HW_EMI_CTL => self.emi_slpprot = v & (1 << 1) != 0,
            ap_chip::MT_TOP_PWR_CTRL if self.chip.wfsys == Wfsys::TopPwr => {
                self.top_pwr_write(now, v);
            }
            ap_chip::MT_WF_SUBSYS_RST if self.chip.wfsys == Wfsys::SubsysRst => {
                if v & 1 != 0 {
                    self.subsystem_reset();
                    self.rom_done_at = None;
                } else if !self.has(Fault::WfsysStuck) {
                    self.rom_done_at = Some(now + self.cfg.wfsys_latency);
                }
                self.chip_regs.insert(addr, v);
            }
            chipaddr::MT_TOP_MISC if self.chip.family == Family::Mt7915 => {
                self.top_misc = v & 0b111;
            }
            a if Self::band_of(a).is_some() => {
                let band = Self::band_of(a).unwrap_or(0);
                if v & 0b10 != 0 && !self.has(Fault::OwnStuck) {
                    self.band_fw_own[band].1 = Some(now + self.cfg.own_latency);
                }
                if v & 0b01 != 0 {
                    self.band_fw_own[band] = (true, None);
                }
            }
            a => {
                self.chip_regs.insert(a, v);
            }
        }
    }

    /// MT7915's `MT_TOP_PWR_CTRL`: writes without the key are ignored; the
    /// subsystem is reset by software control, reset, release, hardware
    /// control, in that order.
    fn top_pwr_write(&mut self, now: Instant, v: u32) {
        if v >> 16 != regs::MT_TOP_PWR_KEY {
            self.reject("MT_TOP_PWR_CTRL written without MT_TOP_PWR_KEY");
            return;
        }
        let sw_rst = v & 1 != 0;
        let hw_ctrl = v & (1 << 4) != 0;
        self.top_pwr = match (self.top_pwr, hw_ctrl, sw_rst) {
            (TopPwr::Hardware | TopPwr::Software, false, true) => TopPwr::Software,
            (TopPwr::Software, false, false) => {
                self.subsystem_reset();
                self.rom_done_at = None;
                TopPwr::Held
            }
            (TopPwr::Held, false, true) => {
                if !self.has(Fault::WfsysStuck) {
                    self.rom_done_at = Some(now + self.cfg.wfsys_latency);
                }
                TopPwr::Released
            }
            (TopPwr::Released, true, false) => TopPwr::Hardware,
            (TopPwr::Held, true, _) => {
                self.reject("MT_TOP_PWR_CTRL back to hardware while held in reset");
                TopPwr::Hardware
            }
            (s, _, _) => s,
        };
    }

    // ------------------------------------------------------------------
    // Rings
    // ------------------------------------------------------------------

    fn engine_of(&self, offset: usize) -> Option<usize> {
        let base = offset & !0xfff;
        self.engines.iter().position(|e| e.base == base)
    }

    fn ring_int(&self, base: usize) -> u32 {
        let l = self.chip.layout;
        let b1 = l.band1;
        [
            Some(l.tx_data),
            Some(l.mcu_wm),
            Some(l.fwdl),
            l.mcu_wa,
            Some(l.rx_mcu),
            l.rx_mcu_wa,
            l.rx_main_wa,
            Some(l.rx_data),
            b1.map(|b| b.tx),
            b1.map(|b| b.rx),
            b1.map(|b| b.rx_wa),
        ]
        .into_iter()
        .flatten()
        .find(|r| r.base == base)
        .map_or(0, |r| r.int)
    }

    /// Raise the done bit of the ring at `block`: in `MT_INT_SOURCE_CSR`,
    /// or for a ring on a PCIe1 copy of an engine, in the second
    /// function's `MT_INT1_SOURCE_CSR` (same bit as the ring it copies).
    fn raise(&mut self, block: usize) {
        let o = regs::ap::HIF1_OFS;
        let copy = self.chip.ap.is_some()
            && self
                .engine_of(block)
                .is_some_and(|e| self.engines[e].base >= regs::MT_WFDMA0_BASE + o);
        if copy {
            if self.cfg.second_function {
                self.int1_sta |= self.ring_int(block - o);
            }
        } else {
            self.int_sta |= self.ring_int(block);
        }
    }

    /// Does this chip run two bands (`MT_HW_BOUND` bit 5 on MT7915; always
    /// on MT7916)?
    fn dbdc(&self) -> bool {
        match self.chip.ap {
            Some(ap) if ap.dbdc_from_bound => self.cfg.hw_bound & ap_chip::MT_HW_BOUND_DBDC != 0,
            Some(_) => true,
            None => false,
        }
    }

    /// Where band 1's receive rings are: on the second function's engine
    /// copies once the host routed band 1 there
    /// (`MT_WFDMA_HOST_CONFIG_PDMA_BAND`).
    fn band1_rings(&self) -> Option<mt76::chip::Band1Layout> {
        let hif = self.cfg.second_function
            && self.chip_reg(ap_chip::MT_WFDMA_HOST_CONFIG)
                & ap_chip::MT_WFDMA_HOST_CONFIG_PDMA_BAND
                != 0;
        self.chip.layout.band1.map(|b| b.placed(hif))
    }

    fn read_desc(cx: &Ctx, base: u32, i: u32) -> Desc {
        let mut b = [0u8; 16];
        cx.read(hw::BusAddr(u64::from(base) + u64::from(i) * 16), &mut b);
        Desc::from_bytes(&b)
    }

    fn write_ctrl(cx: &mut Ctx, base: u32, i: u32, ctrl: u32) {
        cx.write_u32_le(hw::BusAddr(u64::from(base) + u64::from(i) * 16 + 4), ctrl);
    }

    /// Consume transmit ring `n` of engine `e` up to its `cpu_idx`.
    #[allow(clippy::many_single_char_names)]
    fn process_tx(&mut self, cx: &mut Ctx, e: usize, n: usize) {
        if self.engines[e].glo_cfg & 1 == 0 {
            return;
        }
        let block = self.engines[e].base + 0x300 + n * 0x10;
        let mut frame: Vec<u8> = Vec::new();
        loop {
            let r = self.engines[e].tx[n];
            if r.size == 0 || r.dma == r.cpu || r.dma >= r.size {
                break;
            }
            let d = Self::read_desc(cx, r.base, r.dma);
            for which in 0..2 {
                if let Some(s) = desc::tx_buffer(&d, which) {
                    let mut b = vec![0u8; s.len as usize];
                    cx.read(s.addr, &mut b);
                    frame.extend_from_slice(&b);
                }
            }
            Self::write_ctrl(cx, r.base, r.dma, d.ctrl.0 | (1 << 31));
            self.engines[e].tx[n].dma = (r.dma + 1) % r.size;
            self.raise(block);
            if desc::tx_last(&d) {
                let msg = std::mem::take(&mut frame);
                self.consume(cx, block, msg);
            }
        }
    }

    /// What the device does with one message from the transmit ring whose
    /// register block is at `block`.
    fn consume(&mut self, cx: &mut Ctx, block: usize, msg: Vec<u8>) {
        let l = self.chip.layout;
        if block == l.fwdl.base {
            if self.chip.wfdma == WfdmaSetup::Mt7927 && self.engines[0].glo_cfg & (1 << 9) == 0 {
                self.reject("firmware download through the DMA scheduler");
                return;
            }
            self.scatter(&msg);
        } else if block == l.mcu_wm.base {
            self.command(cx, &msg, false);
        } else if l.mcu_wa.is_some_and(|r| r.base == block) {
            self.command(cx, &msg, true);
        } else if block == l.tx_data.base {
            if self.chip.caps.contains(Caps::DMASHDL_LITE) && !self.lite_ready() {
                self.reject("transmit without a DMASHDL_LITE quota");
                return;
            }
            if self.cfg.echo {
                self.schedule(cx, l.rx_data.base, msg.clone());
            }
            self.log.frames.push(msg);
        } else if l.band1.is_some_and(|b| b.tx.base == block) {
            self.band1_frame(cx, msg);
        }
    }

    /// A frame on band 1's transmit ring: refused on a single-band chip;
    /// otherwise echoed to band 1's receive ring and acknowledged by the WA
    /// with a transmit-free notification on `MT_RXQ_BAND1_WA` (both where
    /// the host routed band 1). A ring the host did not program never
    /// receives them.
    fn band1_frame(&mut self, cx: &mut Ctx, msg: Vec<u8>) {
        if !self.dbdc() {
            self.reject("band 1 frame on a single-band chip");
            return;
        }
        let Some(b) = self.band1_rings() else {
            return;
        };
        if self.cfg.echo {
            self.schedule(cx, b.rx.base, msg.clone());
        }
        let free = self.notify(&(msg.len() as u32).to_le_bytes());
        self.schedule(cx, b.rx_wa.base, free);
        self.log.band1_frames.push(msg);
    }

    /// MT7928: the CBMCU patch is applied (or was before a warm reboot).
    fn cb_applied(&self) -> bool {
        self.cfg.patch_preloaded || self.fw.cb_finishes >= 2
    }

    /// MT7928's light scheduler admits band 0's data: enabled in
    /// `GLO_CFG_EXT0`, group 0 enabled with a quota.
    fn lite_ready(&self) -> bool {
        let r = |o: usize| self.regs.get(&o).copied().unwrap_or(0);
        let lite = regs::MT_DMASHDL_LITE.offset;
        // GLO_CFG_EXT0 is decoded through the fixed map like the rest of
        // the connac3 host-side block.
        let ext0 = match self.decode_fixed(regs::MT_WFDMA0_GLO_CFG_EXT0.offset) {
            Some(a) => self.chip_reg(a),
            None => r(regs::MT_WFDMA0_GLO_CFG_EXT0.offset),
        };
        ext0 & regs::mt7928::TX_DMASHDL_LITE_EN != 0
            && r(lite + 0x10) & 1 == 0
            && r(lite + 0x100) != 0
    }

    /// The model-side registers decoded by BAR offset ahead of the fixed
    /// map (which aliases some offsets: MT7928 maps both `0x7c010000` and
    /// `0x18010000` to `0x100000`): MT7927's combo-chip registers and
    /// MT7928's light scheduler.
    fn bar_reg(&self, o: usize) -> bool {
        let mt7927 = self.chip.wfsys == Wfsys::Mt7927
            && [
                regs::MT7927_PCIE2AP_REMAP_WF_0_54.offset,
                regs::mt7927::SEMA_OWN_STA,
                regs::mt7927::SEMA_OWN_STA_REP,
                regs::MT7927_CBINFRA_RGU_WF_RST.offset,
                regs::MT7927_CBINFRA_MCU_OWN_SET.offset,
                regs::MT7927_ROMCODE_INDEX.offset,
            ]
            .contains(&o);
        let lite = regs::MT_DMASHDL_LITE.offset;
        mt7927 || (self.chip.caps.contains(Caps::DMASHDL_LITE) && (lite..lite + 0x200).contains(&o))
    }

    fn bar_read(&mut self, cx: &Ctx, o: usize) -> u32 {
        let now = cx.now();
        match o {
            _ if o == regs::MT7927_PCIE2AP_REMAP_WF_0_54.offset => self.pcie2ap,
            _ if o == regs::mt7927::SEMA_OWN_STA || o == regs::mt7927::SEMA_OWN_STA_REP => {
                if self.pcie2ap & 0xffff != regs::mt7927::PCIE2AP_REMAP_WF_0_54_VAL {
                    self.reject("semaphore status read without MT7927_PCIE2AP_REMAP_WF_0_54");
                }
                self.log.sema_reads.push(o);
                0
            }
            _ if o == regs::MT7927_CBINFRA_RGU_WF_RST.offset => {
                u32::from(self.rgu.0) * regs::mt7927::CBINFRA_RGU_WF_RST_WF_SUBSYS
            }
            _ if o == regs::MT7927_ROMCODE_INDEX.offset => {
                if self.rom_done(now) {
                    regs::mt7927::MCU_IDLE_VALUE
                } else {
                    0
                }
            }
            _ => self.regs.get(&o).copied().unwrap_or(0),
        }
    }

    fn bar_write(&mut self, cx: &Ctx, o: usize, v: u32) {
        let now = cx.now();
        match o {
            _ if o == regs::MT7927_PCIE2AP_REMAP_WF_0_54.offset => self.pcie2ap = v,
            _ if o == regs::MT7927_CBINFRA_RGU_WF_RST.offset => {
                let held = v & regs::mt7927::CBINFRA_RGU_WF_RST_WF_SUBSYS != 0;
                if held && !self.rgu.0 {
                    if self.log.sema_reads.len().is_multiple_of(2) {
                        self.reject("subsystem reset without reading the semaphore status");
                    }
                    self.subsystem_reset();
                    self.rom_done_at = None;
                    self.rgu = (true, false);
                } else if !held && self.rgu.0 {
                    self.rgu = (false, true);
                }
            }
            _ if o == regs::MT7927_CBINFRA_MCU_OWN_SET.offset => {
                if v & 1 != 0 && self.rgu.1 && !self.has(Fault::WfsysStuck) {
                    self.rom_done_at = Some(now + self.cfg.wfsys_latency);
                    self.rgu.1 = false;
                }
            }
            _ => {
                self.regs.insert(o, v);
            }
        }
    }

    /// The chip address a BAR offset stands for: a register this model
    /// knows whose route under the chip's map lands there, else the first
    /// fixed-map row that covers it.
    fn decode_fixed(&self, o: usize) -> Option<u32> {
        let known = [
            connac3_chip::MT_HW_EMI_CTL,
            chipaddr::MT_HW_CHIPID,
            chipaddr::MT_HW_REV,
            chipaddr::MT_HW_BOUND,
            chipaddr::MT_WFSYS_SW_RST_B_CONNAC3,
        ];
        known
            .into_iter()
            .find(|&a| mt76::remap::route(&self.chip.remap, a) == mt76::remap::Route::Bar(o as u32))
            .or_else(|| self.fixed(o))
    }

    fn rx_ring(&self, block: usize) -> Option<(usize, usize)> {
        let e = self.engine_of(block)?;
        let o = block - self.engines[e].base;
        (0x500..0x580).contains(&o).then(|| (e, (o - 0x500) / 0x10))
    }

    /// Fill the receive ring at `block` from its pending messages.
    fn deliver(&mut self, cx: &mut Ctx, block: usize) {
        let Some((e, n)) = self.rx_ring(block) else {
            return;
        };
        if self.engines[e].glo_cfg & (1 << 2) == 0 {
            return;
        }
        while let Some(msg) = self.pending.get(&block).and_then(VecDeque::front) {
            let r = self.engines[e].rx[n];
            if r.size == 0 || r.dma >= r.size {
                return;
            }
            // Free descriptors run from dma_idx up to cpu_idx.
            let free = (r.cpu + r.size - r.dma) % r.size;
            let need = 1.max(
                msg.len()
                    .div_ceil(Self::buf_len(cx, r.base, r.dma).max(1) as usize),
            );
            if (free as usize) < need {
                return;
            }
            let msg = self
                .pending
                .get_mut(&block)
                .and_then(VecDeque::pop_front)
                .unwrap_or_default();
            let mut off = 0;
            loop {
                let r = self.engines[e].rx[n];
                let d = Self::read_desc(cx, r.base, r.dma);
                let cap = desc::rx_done(&d).len as usize;
                let take = (msg.len() - off).min(cap);
                cx.write(desc::rx_addr(&d), &msg[off..off + take]);
                off += take;
                let last = off >= msg.len();
                let ctrl = ((take as u32) << 16) | (u32::from(last) << 30) | (1 << 31);
                Self::write_ctrl(cx, r.base, r.dma, ctrl);
                self.engines[e].rx[n].dma = (r.dma + 1) % r.size;
                if last {
                    break;
                }
            }
            self.raise(block);
        }
    }

    fn buf_len(cx: &Ctx, base: u32, i: u32) -> u32 {
        desc::rx_done(&Self::read_desc(cx, base, i)).len
    }

    fn run_schedule(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        while let Some((t, _)) = self.due.front() {
            if *t > now {
                break;
            }
            let Some((_, bits)) = self.due.pop_front() else {
                break;
            };
            self.mcu_cmd(bits);
        }
        while let Some((t, _, _)) = self.scheduled.front() {
            if *t > now {
                break;
            }
            let Some((_, ring, msg)) = self.scheduled.pop_front() else {
                break;
            };
            self.pending.entry(ring).or_default().push_back(msg);
        }
        let rings: Vec<usize> = self.pending.keys().copied().collect();
        for r in rings {
            self.deliver(cx, r);
        }
    }

    // ------------------------------------------------------------------
    // The firmware
    // ------------------------------------------------------------------

    fn scatter(&mut self, data: &[u8]) {
        let Some(d) = &mut self.fw.open else {
            self.log.stray_scatter += data.len();
            return;
        };
        let room = (d.len as usize).saturating_sub(d.data.len());
        let take = data.len().min(room);
        d.data.extend_from_slice(&data[..take]);
        self.log.stray_scatter += data.len() - take;
        if d.data.len() == d.len as usize {
            let d = self.fw.open.take().unwrap_or_else(|| unreachable!());
            if d.cb {
                self.log.cb_downloads.push(d.data);
            } else {
                self.log.downloads.push((d.addr, d.data, d.mode));
            }
        }
    }

    fn answer(&mut self, cx: &mut Ctx, txd: &Txd, wa: bool, event_id: u8, ext: u8, body: &[u8]) {
        if self.has(Fault::Silent) || self.fw.asserted {
            return;
        }
        if let Some(Fault::SilentAfter(n)) = self
            .faults
            .iter()
            .find(|f| matches!(f, Fault::SilentAfter(_)))
            .copied()
            && self.fw.answered >= n
        {
            return;
        }
        self.fw.answered += 1;
        let wa_answer = wa && txd.s2d == mcu::s2d::H2C;
        let ring = self.event_ring(cx.now(), wa_answer);
        if self.has(Fault::WrongSeqFirst) && !self.fw.wrong_seq_sent {
            self.fw.wrong_seq_sent = true;
            let wrong = if txd.seq == 15 { 1 } else { txd.seq + 1 };
            let ev = self.event(event_id, wrong, ext, 0, body);
            self.schedule(cx, ring, ev);
        }
        let ev = self.event(event_id, txd.seq, ext, 0, body);
        self.schedule(cx, ring, ev);
    }

    /// The legacy answer layout: the status where Linux reads it
    /// (`sizeof(rxd) - 4`, the header's `ext_eid` byte).
    fn answer_status(&mut self, cx: &mut Ctx, txd: &Txd, wa: bool, event_id: u8, status: u8) {
        let body = [status, 0, 0, 0];
        self.answer(cx, txd, wa, event_id, status, &body);
    }

    /// Does the firmware listen to a command arriving on WM (`!wa`) or WA
    /// now? The AP firmware needs band 0 driver-owned, takes commands on WM
    /// until it runs and on WA after.
    fn listens(&mut self, now: Instant, wa: bool) -> bool {
        if self.chip.family != Family::Mt7915 {
            return true;
        }
        if self.log.wfsys_resets > 0 && !self.rom_done(now) {
            self.reject("command before the ROM restarted");
            return false;
        }
        if self.band_fw_own(0, now) {
            self.reject("command while band 0 is firmware-owned");
            return false;
        }
        match (self.running(now), wa) {
            (false, true) => {
                self.reject("command on the WA ring before the firmware runs");
                false
            }
            (true, false) => {
                self.reject("command on the WM ring after the firmware runs");
                false
            }
            _ => true,
        }
    }

    #[allow(clippy::too_many_lines)]
    fn command(&mut self, cx: &mut Ctx, msg: &[u8], wa: bool) {
        let Some(txd) = Txd::decode(msg) else {
            return;
        };
        let now = cx.now();
        let connac3 = self.framing() == Framing::Connac3;
        if txd.long_format == connac3 {
            self.reject("command descriptor of the other generation");
            return;
        }
        if !self.listens(now, wa) {
            return;
        }
        let body = msg.get(txd.header_len()..).unwrap_or(&[]);
        self.log
            .commands
            .push((txd.cid, txd.ext_cid, txd.seq, txd.uni));
        self.log.rings.push(if wa { 'A' } else { 'M' });
        let le32 = |o: usize| {
            body.get(o..o + 4)
                .map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        };
        if txd.uni {
            if connac3 && txd.option & mcu::MCU_CMD_ACK == 0 {
                return;
            }
            // struct mt76_connac_mcu_uni_event: cid, pad, status 0.
            let mut ev = [0u8; 8];
            ev[0] = txd.cid as u8;
            self.answer(cx, &txd, wa, mcu::eid::GENERIC, 0, &ev);
            return;
        }
        let cmd = Cmd(u32::from(txd.cid as u8) | (u32::from(txd.ext_cid) << 8));
        match txd.cid as u8 {
            0x10 if self.chip.cb_patch.is_some()
                && le32(0) == mcu::sem::GET
                && !self.cb_applied() =>
            {
                self.reject("ROM patch before the CBMCU patch");
                self.answer_status(cx, &txd, wa, eid::PATCH_SEM, mcu::sem::NOT_DL_SEM_FAIL);
            }
            0x30 if self.chip.cb_patch.is_some() => {
                // CB_PATCH_SEM_CONTROL
                let status = if le32(0) == mcu::sem::GET {
                    if self.cb_applied() {
                        mcu::cb_sem::IS_DL
                    } else {
                        self.fw.cb_sem = true;
                        mcu::cb_sem::GET_SEM_NEED_PATCH
                    }
                } else {
                    self.fw.cb_sem = false;
                    mcu::cb_sem::REL_SEM_SUCCESS
                };
                self.answer_status(cx, &txd, wa, eid::PATCH_SEM, status);
            }
            0x31 if self.chip.cb_patch.is_some() => {
                // CB_PATCH_START_REQ: `addr` is meaningless.
                self.fw.open = Some(Download {
                    addr: 0,
                    len: le32(4),
                    mode: 0,
                    data: Vec::new(),
                    cb: true,
                });
                self.answer_status(cx, &txd, wa, eid::GENERIC, 0);
            }
            0x32 if self.chip.cb_patch.is_some() => {
                // CB_PATCH_FINISH_REQ
                let ok = self.fw.cb_sem && self.fw.open.is_none();
                if ok {
                    self.fw.cb_finishes += 1;
                }
                self.answer_status(cx, &txd, wa, eid::GENERIC, u8::from(!ok));
            }
            0x10 => {
                // PATCH_SEM_CONTROL
                let status = if le32(0) == mcu::sem::GET {
                    if self.has(Fault::SemaphoreBusy) {
                        mcu::sem::NOT_DL_SEM_FAIL
                    } else if self.fw.patch_applied {
                        mcu::sem::IS_DL
                    } else {
                        self.fw.sem = true;
                        mcu::sem::NOT_DL_SEM_SUCCESS
                    }
                } else {
                    self.fw.sem = false;
                    mcu::sem::REL_SEM_SUCCESS
                };
                self.answer_status(cx, &txd, wa, eid::PATCH_SEM, status);
            }
            0x01 | 0x05 => {
                // TARGET_ADDRESS_LEN_REQ / PATCH_START_REQ
                let (addr, len, mode) = (le32(0), le32(4), le32(8));
                if self.chip.family == Family::Mt7915
                    && self.fw.wm_started
                    && mode & dl_mode::WORKING_PDA_CR4 == 0
                {
                    self.reject("WA download without DL_MODE_WORKING_PDA_CR4");
                    self.answer_status(cx, &txd, wa, eid::GENERIC, 1);
                    return;
                }
                self.fw.open = Some(Download {
                    addr,
                    len,
                    mode,
                    data: Vec::new(),
                    cb: false,
                });
                if len == 0 {
                    self.scatter(&[]);
                }
                if mode & dl_mode::NEED_RSP != 0 {
                    self.answer_status(cx, &txd, wa, eid::GENERIC, 0);
                }
            }
            0x07 => {
                // PATCH_FINISH_REQ
                let ok = self.fw.sem && self.fw.open.is_none() && !self.has(Fault::PatchFails);
                if ok {
                    self.fw.patch_applied = true;
                }
                self.answer_status(cx, &txd, wa, eid::GENERIC, u8::from(!ok));
            }
            0x02 => {
                // FW_START_REQ
                let (option, addr) = (le32(0), le32(4));
                if self.chip.phy_ram.is_some() {
                    if option & mt76::wire::fw::start::WORKING_PDA_DSP != 0 {
                        self.fw.phy_started = true;
                        self.log.started_phy = Some((option, addr));
                        self.answer_status(cx, &txd, wa, eid::GENERIC, 0);
                        return;
                    }
                    if !self.fw.phy_started {
                        self.reject("WM RAM started before the PHY RAM");
                        self.answer_status(cx, &txd, wa, eid::GENERIC, 1);
                        return;
                    }
                }
                let for_wa = option & mcu_wa_start() != 0;
                let ok = match (self.chip.family, for_wa) {
                    (Family::Mt7915, true) => self.fw.wm_started,
                    (Family::Mt7915, false) => true,
                    (_, wa_img) => !wa_img,
                };
                if !ok {
                    self.reject("FW_START_REQ for WA before WM runs");
                    self.answer_status(cx, &txd, wa, eid::GENERIC, 1);
                    return;
                }
                if for_wa {
                    self.fw.wa_started = true;
                    self.log.started_wa = Some((option, addr));
                } else {
                    self.fw.wm_started = true;
                    self.log.started = Some((option, addr));
                }
                let ready = match self.chip.family {
                    Family::Mt7915 => self.fw.wa_started,
                    _ => true,
                };
                if ready && !self.has(Fault::NeverReady) {
                    self.fw.ready_at = Some(now + self.cfg.boot_latency);
                }
                self.answer_status(cx, &txd, wa, eid::GENERIC, 0);
            }
            0x04 => {
                // NIC_POWER_CTRL: restart into the ROM, no answer.
                self.fw.ready_at = None;
                self.fw.open = None;
                self.fw.wm_started = false;
                self.fw.wa_started = false;
                if self.chip.family == Family::Mt7915 {
                    self.top_misc = fw_state::FW_DOWNLOAD;
                }
            }
            0xc0 if cmd.is_query() || txd.set_query == mcu::set_query::QUERY => {
                // CE_QUERY(REG_READ): struct mt76_connac_mcu_reg_event.
                let addr = le32(0);
                let val = self
                    .chip_regs
                    .get(&addr)
                    .copied()
                    .unwrap_or(addr ^ 0x5a5a_5a5a);
                let mut ev = [0u8; 8];
                ev[0..4].copy_from_slice(&addr.to_le_bytes());
                ev[4..8].copy_from_slice(&val.to_le_bytes());
                self.answer(cx, &txd, wa, eid::ACCESS_REG, 0, &ev);
            }
            0xc0 => {
                // CE_CMD(REG_WRITE): no answer.
                self.chip_regs.insert(le32(0), le32(4));
            }
            mcu::MCU_CMD_EXT_CID => {
                self.answer(cx, &txd, wa, eid::EXT, txd.ext_cid, &[0; 8]);
            }
            _ => self.answer(cx, &txd, wa, eid::GENERIC, 0, &[0; 4]),
        }
    }

    /// `MT_MCU_INT_EVENT`: the host's side of the SER handshake.
    fn mcu_int_event(&mut self, cx: &mut Ctx, v: u32) {
        self.log.ser_events.push(v);
        match (self.ser, v) {
            (Ser::Triggered, 1) => {
                if !self.has(Fault::SerStuck) {
                    self.raise_later(cx, 1 << 3);
                }
                self.ser = Ser::ResetDone;
            }
            (Ser::ResetDone, 2) if self.ser_dma_off => {
                self.raise_later(cx, 1 << 4);
                self.ser = Ser::Recovered;
            }
            (Ser::ResetDone, 2) => self.reject("DMA_INIT before the host stopped the DMA"),
            (Ser::Recovered | Ser::ResetDone, 8) => {
                self.raise_later(cx, 1 << 5);
                self.ser = Ser::Idle;
            }
            _ => self.reject("MT_MCU_INT_EVENT out of order"),
        }
    }

    // ------------------------------------------------------------------
    // Register decode
    // ------------------------------------------------------------------

    /// The chip address an access at BAR `o` reaches through a window.
    fn windowed(&self, o: usize) -> Option<u32> {
        let r = self.chip.remap;
        let o32 = u32::try_from(o).ok()?;
        let l1_window = r.l1_window as usize;
        let in_l1 = (l1_window..l1_window + 0x1_0000).contains(&o);
        let in_l2 = match r.l2 {
            L2::Window {
                window,
                offset_mask,
                ..
            } => (window as usize..=(window + offset_mask) as usize).contains(&o),
            _ => false,
        };
        if !in_l1 && !in_l2 {
            return None;
        }
        window_target(&r, o32, self.l1, self.l2, self.l2_addr)
    }

    /// The chip address a fixed-map BAR offset stands for.
    fn fixed(&self, o: usize) -> Option<u32> {
        let r = self.chip.remap;
        if o < 0x100 {
            return None;
        }
        r.fixed.rows.iter().find_map(|row| {
            let lo = row.maps as usize;
            (lo..lo + row.size as usize)
                .contains(&o)
                .then(|| row.phys + (o - lo) as u32)
        })
    }

    fn is_selector(&self, o: usize) -> bool {
        let r = self.chip.remap;
        o == r.l1_sel.reg as usize
            || matches!(r.l2, L2::Window { sel, .. } if sel.reg as usize == o)
            || matches!(r.l2, L2::Indirect { reg, .. } if reg as usize == o)
    }

    /// MT7925: a register access while the selector is left pointing
    /// elsewhere.
    fn check_restored(&mut self, o: usize) {
        if self.chip.remap.restore
            && self.l1 != 0
            && !self.is_selector(o)
            && self.windowed(o).is_none()
        {
            self.reject("remap selector left open");
        }
    }

    fn ring_reg(&mut self, o: usize) -> Option<(usize, bool, usize, usize)> {
        let e = self.engine_of(o)?;
        let off = o - self.engines[e].base;
        match off {
            0x300..0x500 => Some((e, true, (off - 0x300) / 0x10, (off & 0xf) / 4)),
            0x500..0x580 => Some((e, false, (off - 0x500) / 0x10, (off & 0xf) / 4)),
            _ => None,
        }
    }

    fn read32(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        let now = cx.now();
        if o >= HIF2_BAR {
            // The second function's BAR: its MT_PCIE_RECOG_ID mirrors ours.
            let h = o - HIF2_BAR;
            return if self.cfg.second_function && h == regs::ap::MT_PCIE_RECOG_ID.offset {
                self.recog_id
            } else if self.cfg.second_function {
                0
            } else {
                u32::MAX
            };
        }
        self.check_restored(o);
        if let Some(a) = self.windowed(o) {
            return self.chip_read(cx, a);
        }
        if self.bar_reg(o) {
            return self.bar_read(cx, o);
        }
        let irq = self.chip.irq;
        if let Some((e, tx, n, w)) = self.ring_reg(o) {
            let r = if tx {
                &self.engines[e].tx[n]
            } else {
                &self.engines[e].rx[n]
            };
            return [r.base, r.size, r.cpu, r.dma][w];
        }
        if let Some(e) = self.engine_of(o)
            && o - self.engines[e].base == 0x208
        {
            let busy = if self.has(Fault::DmaBusy) { 0b1010 } else { 0 };
            return self.engines[e].glo_cfg | busy;
        }
        match o {
            _ if o == self.chip.remap.l1_sel.reg as usize => self.l1,
            _ if self.is_selector(o) && o != regs::MT7925_HIF_REMAP_L2.offset => self.l2,
            _ if o == regs::MT7925_HIF_REMAP_L2.offset && self.chip.remap.restore => self.l2_addr,
            _ if o == regs::MT_CONN_ON_LPCTL.offset && self.chip.family != Family::Mt7915 => {
                u32::from(self.own_sync(now)) << 2
            }
            _ if o == regs::MT_CONN_ON_MISC.offset && self.chip.family != Family::Mt7915 => {
                self.conn_on_misc(now)
            }
            _ if o == irq.status => self.int_sta,
            _ if o == irq.enable => self.int_ena,
            _ if self.chip.ap.is_some_and(|a| a.int1_status == o) => self.int1_sta,
            _ if self.chip.ap.is_some_and(|a| a.int1_mask == o) => self.int1_ena,
            _ if o == irq.mcu_cmd => self.mcu_cmd,
            _ if o == regs::MT_WFDMA_DUMMY_CR.offset => {
                if self.rom_done(now) && self.chip.wfsys == Wfsys::TopPwr {
                    self.dummy_cr | ap_chip::MT_MCU_DUMMY_DEFAULT
                } else {
                    self.dummy_cr
                }
            }
            _ if o == regs::ap::MT_PCIE_RECOG_ID.offset => self.recog_id,
            _ => match self.decode_fixed(o) {
                Some(a) if self.chip.family != Family::Mt792x || o >= 0xe0000 => {
                    self.chip_read(cx, a)
                }
                _ => self.regs.get(&o).copied().unwrap_or(0),
            },
        }
    }

    #[allow(clippy::too_many_lines)]
    fn write32(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o >= HIF2_BAR {
            return;
        }
        self.check_restored(o);
        if let Some(a) = self.windowed(o) {
            self.chip_write(cx, a, v);
            return;
        }
        if self.bar_reg(o) {
            self.bar_write(cx, o, v);
            return;
        }
        let now = cx.now();
        let irq = self.chip.irq;
        if let Some((e, tx, n, w)) = self.ring_reg(o) {
            let r = if tx {
                &mut self.engines[e].tx[n]
            } else {
                &mut self.engines[e].rx[n]
            };
            match w {
                0 => r.base = v,
                1 => r.size = v & 0xfff,
                2 => {
                    r.cpu = v;
                    let block = o & !0xf;
                    if tx {
                        self.process_tx(cx, e, n);
                    } else {
                        self.deliver(cx, block);
                    }
                }
                _ => r.dma = v,
            }
            return;
        }
        if let Some(e) = self.engine_of(o) {
            let base = self.engines[e].base;
            match o - base {
                0x208 => {
                    let was = self.engines[e].glo_cfg;
                    self.engines[e].glo_cfg = v & !0b1010;
                    if v & 0b101 != 0b101 && self.ser != Ser::Idle {
                        self.ser_dma_off = true;
                    }
                    if was & 1 == 0 && v & 1 != 0 {
                        for n in 0..32 {
                            self.process_tx(cx, e, n);
                        }
                    }
                    if was & 4 == 0 && v & 4 != 0 {
                        for n in 0..8 {
                            self.deliver(cx, base + 0x500 + n * 0x10);
                        }
                    }
                    return;
                }
                0x20c => {
                    for (i, r) in self.engines[e].tx.iter_mut().enumerate() {
                        if v & (1 << i) != 0 {
                            r.dma = 0;
                        }
                    }
                    return;
                }
                0x280 => {
                    for (i, r) in self.engines[e].rx.iter_mut().enumerate() {
                        if v & (1 << i) != 0 {
                            r.dma = 0;
                        }
                    }
                    return;
                }
                _ => {}
            }
        }
        match o {
            _ if o == self.chip.remap.l1_sel.reg as usize => self.l1 = v,
            _ if o == regs::MT7925_HIF_REMAP_L2.offset && self.chip.remap.restore => {
                self.l2_addr = v;
            }
            _ if self.is_selector(o) => self.l2 = v,
            _ if o == regs::MT_CONN_ON_LPCTL.offset && self.chip.family != Family::Mt7915 => {
                if !self.has(Fault::OwnStuck) {
                    let at = now + self.cfg.own_latency;
                    if v & 1 != 0 {
                        self.own.1 = Some((at, true));
                    } else if v & 2 != 0 {
                        self.own.1 = Some((at, false));
                    }
                }
            }
            _ if o == irq.status => self.int_sta &= !v,
            _ if o == irq.enable => self.int_ena = v,
            _ if self.chip.ap.is_some_and(|a| a.int1_status == o) => self.int1_sta &= !v,
            _ if self.chip.ap.is_some_and(|a| a.int1_mask == o) => self.int1_ena = v,
            _ if o == irq.mcu_cmd => self.mcu_cmd &= !v,
            _ if o == regs::MT_WFDMA_DUMMY_CR.offset => self.dummy_cr = v,
            _ if o == regs::ap::MT_PCIE_RECOG_ID.offset => self.recog_id = v,
            _ if self.chip.ap.is_some_and(|a| a.mcu_int_event == o) => {
                self.mcu_int_event(cx, v);
            }
            _ => match self.decode_fixed(o) {
                Some(a) if self.chip.family != Family::Mt792x || o >= 0xe0000 => {
                    self.chip_write(cx, a, v);
                }
                _ => {
                    self.regs.insert(o, v);
                }
            },
        }
    }
}

/// `FW_START_WORKING_PDA_CR4`.
const fn mcu_wa_start() -> u32 {
    mt76::wire::fw::start::WORKING_PDA_CR4
}

impl Device for Mt76Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.run_schedule(cx);
        u64::from(self.read32(cx, offset)) & width.mask()
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.run_schedule(cx);
        self.write32(cx, offset, value as u32);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.run_schedule(cx);
        let a = self.scheduled.front().map(|(t, _, _)| *t);
        let b = self.due.front().map(|(t, _)| *t);
        match (a, b) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.int_sta & self.int_ena != 0 || self.int1_sta & self.int1_ena != 0)
    }
}

/// A ROM patch and a RAM code file the model accepts: the patch has two
/// sections (the second AES-keyed), the RAM code three regions (one not
/// downloaded, one overriding the start address).
#[must_use]
pub fn firmware_files() -> (Vec<u8>, Vec<u8>) {
    use mt76::wire::fw::{MCU_PATCH_ADDRESS, build, feature};
    let a: Vec<u8> = (0..3000u32).map(|i| (i * 7) as u8).collect();
    let b: Vec<u8> = (0..5000u32).map(|i| (i * 13 + 1) as u8).collect();
    let mut patch = vec![0u8; build::patch_len(2, a.len() + b.len())];
    build::patch(
        &mut patch,
        b"20240101000000a\0",
        0x8a10_8a10,
        &[
            (MCU_PATCH_ADDRESS, &a, 0xffff_ffff),
            (0x90_0000, &b, 0x0100_0001),
        ],
    );
    let r0: Vec<u8> = (0..9000u32).map(|i| (i ^ 0x55) as u8).collect();
    let r1 = vec![0xeeu8; 64];
    let r2: Vec<u8> = (0..100u32).map(|i| i as u8).collect();
    let mut ram = vec![0u8; build::ram_len(3, r0.len() + r1.len() + r2.len())];
    build::ram(
        &mut ram,
        b"____000000",
        b"20240101000000\0",
        &[
            (0x0010_0000, &r0, 0),
            (0x0020_0000, &r1, feature::NON_DL),
            (
                0x0030_0000,
                &r2,
                feature::OVERRIDE_ADDR | feature::SET_ENCRYPT,
            ),
        ],
    );
    (patch, ram)
}

/// MT7928's CBMCU patch the model accepts: a 48-byte signature and two
/// sections.
#[must_use]
pub fn cb_firmware() -> Vec<u8> {
    use mt76::wire::cbpatch::build;
    let cert: Vec<u8> = (0..48u32).map(|i| (i * 5 + 3) as u8).collect();
    let s1: Vec<u8> = (0..5000u32).map(|i| (i * 11) as u8).collect();
    let s2: Vec<u8> = (0..700u32).map(|i| (i ^ 0x3c) as u8).collect();
    let mut f = vec![0u8; build::cb_patch_len(2, cert.len(), s1.len() + s2.len())];
    build::cb_patch(
        &mut f,
        b"20250303000000000000",
        0x7935_0101,
        &cert,
        &[&s1, &s2],
    );
    f
}

/// MT7928's PHY RAM image the model accepts: two regions, the second
/// overriding the start address.
#[must_use]
pub fn phy_firmware() -> Vec<u8> {
    use mt76::wire::fw::{build, feature};
    let r0: Vec<u8> = (0..4500u32).map(|i| (i * 17 + 2) as u8).collect();
    let r1: Vec<u8> = (0..200u32).map(|i| (i ^ 0x77) as u8).collect();
    let mut phy = vec![0u8; build::ram_len(2, r0.len() + r1.len())];
    build::ram(
        &mut phy,
        b"PHY0000001",
        b"20250303000000 ",
        &[
            (0x00a0_0000, &r0, 0),
            (0x00a1_0000, &r1, feature::OVERRIDE_ADDR),
        ],
    );
    phy
}

/// A WA RAM image the AP model accepts: two regions, the second
/// overriding the start address.
#[must_use]
pub fn wa_firmware() -> Vec<u8> {
    use mt76::wire::fw::{build, feature};
    let r0: Vec<u8> = (0..6000u32).map(|i| (i * 3 + 7) as u8).collect();
    let r1: Vec<u8> = (0..300u32).map(|i| (i ^ 0xa5) as u8).collect();
    let mut wa = vec![0u8; build::ram_len(2, r0.len() + r1.len())];
    build::ram(
        &mut wa,
        b"WA_0000001",
        b"20240202000000\0",
        &[
            (0x0080_0000, &r0, 0),
            (0x0081_0000, &r1, feature::OVERRIDE_ADDR),
        ],
    );
    wa
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ownership_and_remap() {
        let mut m = Mt76Model::new(ModelConfig::default());
        let mut cx = Ctx::new(sim::DMA_BASE);
        m.mmio_write(&mut cx, regs::MT_CONN_ON_LPCTL.offset, Width::W32, 2);
        assert_eq!(
            m.mmio_read(&mut cx, regs::MT_CONN_ON_LPCTL.offset, Width::W32),
            4
        );
        cx.set_now(Instant::ZERO + Duration::from_millis(1));
        assert_eq!(
            m.mmio_read(&mut cx, regs::MT_CONN_ON_LPCTL.offset, Width::W32),
            0
        );
        m.mmio_write(&mut cx, regs::MT_HIF_REMAP_L1.offset, Width::W32, 0x7001);
        let id = m.mmio_read(&mut cx, regs::MT_HIF_REMAP_BASE_L1 + 0x200, Width::W32);
        assert_eq!(id, 0x7961);
    }

    #[test]
    fn ap_windows_and_top_pwr() {
        let mut m = Mt76Model::new(ModelConfig::mt7915());
        assert_eq!(m.chip().name, "mt7915");
        let mut cx = Ctx::new(sim::DMA_BASE);
        // MT_HW_REV through MT7915's L1 window.
        m.mmio_write(&mut cx, 0xf11ac, Width::W32, 0x7001);
        assert_eq!(m.mmio_read(&mut cx, 0xe0204, Width::W32), 0);
        assert_eq!(m.mmio_read(&mut cx, 0xe0020, Width::W32), 1 << 5);
        // A keyless MT_TOP_PWR_CTRL write is refused.
        m.mmio_write(&mut cx, 0xf11ac, Width::W32, 0x1800);
        m.mmio_write(&mut cx, 0xe0000, Width::W32, 1);
        assert_eq!(m.log().rejected.len(), 1);
    }

    #[test]
    fn files_parse() {
        let (p, r) = firmware_files();
        assert!(mt76::wire::fw::Patch::parse(&p, true).is_ok());
        assert_eq!(
            mt76::wire::fw::Ram::parse(&r, true, false)
                .unwrap()
                .downloads()
                .count(),
            2
        );
        assert!(mt76::wire::fw::Ram::parse(&wa_firmware(), false, true).is_ok());
    }
}
