//! # pure-mt76-model
//!
//! A software MediaTek MT7921-family chip (MT7921, MT7922, MT7920,
//! MT7902) behind BAR0, implementing [`sim::Device`]:
//!
//! * the power-control ownership handshake (`MT_CONN_ON_LPCTL`), band
//!   ownership (`MT_TOP_LPCR_HOST_BAND0`), the chip id registers, and the
//!   WiFi subsystem reset (`MT_WFSYS_SW_RST_B`: holding it low clears the
//!   WFDMA and the firmware; releasing it sets `INIT_DONE` after
//!   [`ModelConfig::wfsys_latency`]), all through the L1 remap window
//!   (`MT_HIF_REMAP_L1`) or the fixed map, as the chip decodes them;
//! * the WFDMA: `GLO_CFG` (busy bits, enables), the 32 transmit and 8
//!   receive ring register blocks, `RST_DTX_PTR`/`RST_DRX_PTR`, interrupt
//!   status (write one to clear) and enable, `MT_MCU_CMD`; transmit rings
//!   are consumed from `dma_idx` to `cpu_idx` when the doorbell is written
//!   (descriptors read over the bus, `DMA_DONE` written back), receive
//!   rings filled into the buffers the host posted (`SD_LEN0`,
//!   `LAST_SEC0`, `DMA_DONE`, a frame split over several buffers when it
//!   does not fit);
//! * a minimal MCU firmware speaking the connac2 command protocol on the
//!   WM ring and the download ring: the ROM's patch semaphore,
//!   `PATCH_START_REQ`/`TARGET_ADDRESS_LEN_REQ` + `FW_SCATTER` downloads
//!   (checked against the announced length; answered only when the mode
//!   asks `DL_MODE_NEED_RSP`), `PATCH_FINISH_REQ`, `FW_START_REQ` (the
//!   firmware reports `FW_N9_RDY` after [`ModelConfig::boot_latency`] and
//!   from then on sends its events on the post-download event ring),
//!   `NIC_POWER_CTRL` (restart, no answer), `CE_QUERY(REG_READ)` (a
//!   register of the model's chip space), and a generic success for
//!   anything else; answers carry the command's sequence and arrive after
//!   [`ModelConfig::mcu_latency`];
//! * an rx/tx echo: a frame queued on transmit ring 0 comes back on the
//!   data receive ring;
//! * firmware events: [`Mt76Model::assert_fw`] streams a core dump,
//!   [`Mt76Model::unsolicited`] sends any event;
//! * faults ([`Fault`], [`Mt76Model::inject`]) and surprise removal
//!   ([`Mt76Model::vanish`]).
//!
//! The model decodes with `mt76::regs`, `mt76::wire` and the chip rows;
//! its behaviour is written here, from the device's side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{HashMap, VecDeque};
use std::time::Duration;

use hw::Instant;
use hw::pci::vendor;
use mt76::chip::{self, Chip};
use mt76::regs::{self, chip as chipaddr, int};
use mt76::wire::desc::{self, Desc};
use mt76::wire::fw::dl_mode;
use mt76::wire::mcu::{self, Cmd, Rxd, Txd, eid, pkt_type};
use sim::pci::ConfigBytes;
use sim::{Ctx, Device, Presence, Width};

/// What the chip is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id (`14c3:xxxx`); the default is MT7921 (`0x7961`).
    pub device_id: u16,
    /// `MT_HW_CHIPID`.
    pub chip_id: u16,
    /// `MT_HW_REV`.
    pub rev: u8,
    /// `MT_HW_BOUND` (bit 7: an MT7920).
    pub hw_bound: u32,
    /// Ownership handshakes: request to `OWN_SYNC`/`FW_OWN` change.
    pub own_latency: Duration,
    /// Subsystem reset release to `WFSYS_SW_INIT_DONE`.
    pub wfsys_latency: Duration,
    /// A command to its answer.
    pub mcu_latency: Duration,
    /// `FW_START_REQ` to `FW_N9_RDY`.
    pub boot_latency: Duration,
    /// The ROM patch is already applied (`PATCH_IS_DL`), as after a warm
    /// reboot; a subsystem reset keeps it.
    pub patch_preloaded: bool,
    /// Echo data frames from transmit ring 0 to the data receive ring.
    pub echo: bool,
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
        }
    }
}

/// A fault to inject. Faults stay until [`Mt76Model::clear_faults`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `OWN_SYNC` never follows a request.
    OwnStuck,
    /// `WFSYS_SW_INIT_DONE` never sets.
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
    /// `FW_N9_RDY` never sets.
    NeverReady,
    /// The firmware answers this many commands, then goes silent.
    SilentAfter(u32),
}

/// What the firmware has been sent.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FwLog {
    /// Every command: `(cmd id, ext id, seq, uni)`.
    pub commands: Vec<(u16, u8, u8, bool)>,
    /// Completed downloads, in order: `(address, bytes, mode)`.
    pub downloads: Vec<(u32, Vec<u8>, u32)>,
    /// `FW_START_REQ`'s `(option, addr)`.
    pub started: Option<(u32, u32)>,
    /// Download data that arrived with no download open, or beyond the
    /// announced length.
    pub stray_scatter: usize,
    /// Data frames seen on transmit ring 0.
    pub frames: Vec<Vec<u8>>,
}

#[derive(Debug, Clone, Copy, Default)]
struct RingRegs {
    base: u32,
    size: u32,
    cpu: u32,
    dma: u32,
}

#[derive(Debug, Clone)]
struct Download {
    addr: u32,
    len: u32,
    mode: u32,
    data: Vec<u8>,
}

/// The firmware's state.
#[derive(Debug, Clone, Default)]
struct Firmware {
    sem: bool,
    patch_applied: bool,
    open: Option<Download>,
    /// `FW_N9_RDY` from this time.
    ready_at: Option<Instant>,
    answered: u32,
    wrong_seq_sent: bool,
    /// Asserted: consumes commands, answers nothing, until a subsystem
    /// reset.
    asserted: bool,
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
    /// `OWN_SYNC` (firmware owns) and when it changes next.
    own: (bool, Option<(Instant, bool)>),
    /// `FW_OWN` of `MT_TOP_LPCR_HOST_BAND0`.
    band_fw_own: (bool, Option<Instant>),
    /// `SW_RST_B` and when `INIT_DONE` sets.
    wfsys: (bool, Option<Instant>),
    glo_cfg: u32,
    int_sta: u32,
    int_ena: u32,
    mcu_cmd: u32,
    dummy_cr: u32,
    tx: [RingRegs; 32],
    rx: [RingRegs; 8],
    fw: Firmware,
    /// Messages for receive rings, waiting for their time.
    scheduled: VecDeque<(Instant, u8, Vec<u8>)>,
    /// Messages for receive rings, waiting for a posted buffer.
    pending: [VecDeque<Vec<u8>>; 8],
    log: FwLog,
}

const BAR: usize = regs::BAR_SIZE;

/// The PCI configuration space of the function `cfg` describes.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    ConfigBytes::new()
        .with_id(hw::PciId::new(vendor::MEDIATEK, cfg.device_id))
        .with_class(0x02_8000)
}

impl Mt76Model {
    /// A powered chip, owned by its firmware, nothing configured.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let chip = chip::ALL
            .iter()
            .copied()
            .find(|c| c.chip_id == cfg.chip_id && c.family == chip::Family::Mt792x)
            .unwrap_or(&chip::MT7921);
        let fw = Firmware {
            patch_applied: cfg.patch_preloaded,
            ..Firmware::default()
        };
        Self {
            chip,
            presence: Presence::new(BAR),
            faults: Vec::new(),
            regs: HashMap::new(),
            chip_regs: HashMap::new(),
            l1: 0,
            own: (true, None),
            band_fw_own: (true, None),
            wfsys: (true, Some(Instant::ZERO)),
            glo_cfg: 0,
            int_sta: 0,
            int_ena: 0,
            mcu_cmd: 0,
            dummy_cr: 0,
            tx: [RingRegs::default(); 32],
            rx: [RingRegs::default(); 8],
            fw,
            scheduled: VecDeque::new(),
            pending: Default::default(),
            log: FwLog::default(),
            cfg,
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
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
    /// Lose the WFDMA configuration (as after a deep power state):
    /// `MT_WFDMA_NEED_REINIT` reads clear.
    pub fn lose_config(&mut self) {
        self.dummy_cr &= !regs::MT_WFDMA_NEED_REINIT;
    }

    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }

    /// The firmware asserts: it streams a core dump of `bytes` in
    /// `MCU_EVENT_COREDUMP` events of up to `chunk` bytes each.
    pub fn assert_fw(&mut self, cx: &mut Ctx, bytes: &[u8], chunk: usize) {
        for part in bytes.chunks(chunk.max(1)) {
            let ev = event(eid::COREDUMP, 0, 0, 0, part);
            self.schedule(cx, self.event_ring(cx.now()), ev);
        }
        self.fw.asserted = true;
    }

    /// The firmware sends an event with `eid`, sequence 0 (unsolicited).
    pub fn unsolicited(&mut self, cx: &mut Ctx, event_id: u8, body: &[u8]) {
        let ev = event(event_id, 0, 0, 0, body);
        self.schedule(cx, self.event_ring(cx.now()), ev);
    }

    /// Raise `MT_MCU_CMD` bits and their interrupt.
    pub fn mcu_cmd(&mut self, bits: u32) {
        self.mcu_cmd |= bits;
        self.int_sta |= int::MCU_CMD;
    }

    fn event_ring(&self, now: Instant) -> u8 {
        let l = self.chip.layout;
        match l.rx_mcu_wa {
            Some(r) if self.running(now) => r.ring,
            _ => l.rx_mcu.ring,
        }
    }

    fn schedule(&mut self, cx: &mut Ctx, ring: u8, msg: Vec<u8>) {
        let at = cx.now() + self.cfg.mcu_latency;
        self.scheduled.push_back((at, ring, msg));
        cx.wake_at(at);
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

    fn band_fw_own(&mut self, now: Instant) -> bool {
        if let Some(t) = self.band_fw_own.1
            && now >= t
        {
            self.band_fw_own = (false, None);
        }
        self.band_fw_own.0
    }

    fn init_done(&self, now: Instant) -> bool {
        self.wfsys.0 && self.wfsys.1.is_some_and(|t| now >= t)
    }

    fn fw_state(&self, now: Instant) -> u32 {
        if self.running(now) {
            regs::MT_TOP_MISC2_FW_N9_RDY
        } else if self.init_done(now) {
            regs::MT_TOP_MISC2_FW_PWR_ON
        } else {
            0
        }
    }

    /// `WFSYS_SW_RST_B` low: the subsystem forgets its configuration and
    /// its firmware (a preloaded patch survives).
    fn subsystem_reset(&mut self) {
        self.tx = [RingRegs::default(); 32];
        self.rx = [RingRegs::default(); 8];
        self.glo_cfg = 0;
        self.int_sta = 0;
        self.dummy_cr = 0;
        self.mcu_cmd = 0;
        self.scheduled.clear();
        for p in &mut self.pending {
            p.clear();
        }
        self.fw = Firmware {
            patch_applied: self.cfg.patch_preloaded,
            ..Firmware::default()
        };
    }

    // ------------------------------------------------------------------
    // Chip space
    // ------------------------------------------------------------------

    fn chip_read(&mut self, cx: &mut Ctx, addr: u32) -> u32 {
        let now = cx.now();
        match addr {
            chipaddr::MT_HW_CHIPID => u32::from(self.cfg.chip_id),
            chipaddr::MT_HW_REV => u32::from(self.cfg.rev),
            chipaddr::MT_HW_BOUND => self.cfg.hw_bound,
            a if a == self.chip.wfsys_rst => {
                u32::from(self.wfsys.0) | (u32::from(self.init_done(now)) << 4)
            }
            chipaddr::MT_TOP_LPCR_HOST_BAND0 => u32::from(self.band_fw_own(now)),
            a => self.chip_regs.get(&a).copied().unwrap_or(0),
        }
    }

    fn chip_write(&mut self, cx: &mut Ctx, addr: u32, v: u32) {
        let now = cx.now();
        match addr {
            a if a == self.chip.wfsys_rst => {
                let rst_b = v & 1 != 0;
                if !rst_b && self.wfsys.0 {
                    self.subsystem_reset();
                    self.wfsys = (false, None);
                } else if rst_b && !self.wfsys.0 {
                    let done = (!self.has(Fault::WfsysStuck)).then(|| now + self.cfg.wfsys_latency);
                    self.wfsys = (true, done);
                }
            }
            chipaddr::MT_TOP_LPCR_HOST_BAND0 => {
                if v & 0b10 != 0 && !self.has(Fault::OwnStuck) {
                    self.band_fw_own.1 = Some(now + self.cfg.own_latency);
                }
                if v & 0b01 != 0 {
                    self.band_fw_own = (true, None);
                }
            }
            a => {
                self.chip_regs.insert(a, v);
            }
        }
    }

    // ------------------------------------------------------------------
    // Rings
    // ------------------------------------------------------------------

    fn tx_enabled(&self) -> bool {
        self.glo_cfg & 1 != 0
    }
    fn rx_enabled(&self) -> bool {
        self.glo_cfg & (1 << 2) != 0
    }

    fn read_desc(cx: &Ctx, base: u32, i: u32) -> Desc {
        let mut b = [0u8; 16];
        cx.read(hw::BusAddr(u64::from(base) + u64::from(i) * 16), &mut b);
        Desc::from_bytes(&b)
    }

    fn write_ctrl(cx: &mut Ctx, base: u32, i: u32, ctrl: u32) {
        cx.write_u32_le(hw::BusAddr(u64::from(base) + u64::from(i) * 16 + 4), ctrl);
    }

    /// Consume transmit ring `n` up to its `cpu_idx`.
    fn process_tx(&mut self, cx: &mut Ctx, n: usize) {
        if !self.tx_enabled() {
            return;
        }
        let mut frame: Vec<u8> = Vec::new();
        loop {
            let r = self.tx[n];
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
            self.tx[n].dma = (r.dma + 1) % r.size;
            self.int_sta |= int::tx_done(n as u8);
            if desc::tx_last(&d) {
                let msg = std::mem::take(&mut frame);
                self.consume(cx, n as u8, msg);
            }
        }
    }

    /// What the device does with one message from transmit ring `n`.
    fn consume(&mut self, cx: &mut Ctx, n: u8, msg: Vec<u8>) {
        let l = self.chip.layout;
        if n == l.fwdl.ring {
            self.scatter(&msg);
        } else if n == l.mcu_wm.ring {
            self.command(cx, &msg);
        } else if n == l.tx_data.ring {
            if self.cfg.echo {
                self.schedule(cx, l.rx_data.ring, msg.clone());
            }
            self.log.frames.push(msg);
        }
    }

    /// Fill receive ring `n` from its pending messages.
    fn deliver(&mut self, cx: &mut Ctx, n: usize) {
        if !self.rx_enabled() {
            return;
        }
        while let Some(msg) = self.pending[n].front() {
            let r = self.rx[n];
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
            let msg = self.pending[n].pop_front().unwrap_or_default();
            let mut off = 0;
            loop {
                let r = self.rx[n];
                let d = Self::read_desc(cx, r.base, r.dma);
                let cap = desc::rx_done(&d).len as usize;
                let take = (msg.len() - off).min(cap);
                cx.write(desc::rx_addr(&d), &msg[off..off + take]);
                off += take;
                let last = off >= msg.len();
                let ctrl = ((take as u32) << 16) | (u32::from(last) << 30) | (1 << 31);
                Self::write_ctrl(cx, r.base, r.dma, ctrl);
                self.rx[n].dma = (r.dma + 1) % r.size;
                if last {
                    break;
                }
            }
            self.int_sta |= Self::rx_int(n as u8);
        }
    }

    fn buf_len(cx: &Ctx, base: u32, i: u32) -> u32 {
        desc::rx_done(&Self::read_desc(cx, base, i)).len
    }

    const fn rx_int(n: u8) -> u32 {
        match n {
            0 => int::RX_DONE_0,
            1 => int::RX_DONE_1,
            2 => int::RX_DONE_2,
            3 => int::RX_DONE_3,
            4 => int::RX_DONE_4,
            5 => int::RX_DONE_5,
            _ => 0,
        }
    }

    fn run_schedule(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        while let Some((t, _, _)) = self.scheduled.front() {
            if *t > now {
                break;
            }
            let Some((_, ring, msg)) = self.scheduled.pop_front() else {
                break;
            };
            self.pending[ring as usize].push_back(msg);
        }
        for n in 0..8 {
            self.deliver(cx, n);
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
            self.log.downloads.push((d.addr, d.data, d.mode));
        }
    }

    fn answer(&mut self, cx: &mut Ctx, txd: &Txd, event_id: u8, ext: u8, body: &[u8]) {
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
        let ring = self.event_ring(cx.now());
        if self.has(Fault::WrongSeqFirst) && !self.fw.wrong_seq_sent {
            self.fw.wrong_seq_sent = true;
            let wrong = if txd.seq == 15 { 1 } else { txd.seq + 1 };
            let ev = event(event_id, wrong, ext, 0, body);
            self.schedule(cx, ring, ev);
        }
        let ev = event(event_id, txd.seq, ext, 0, body);
        self.schedule(cx, ring, ev);
    }

    /// The legacy answer layout: the status where Linux reads it
    /// (`sizeof(rxd) - 4`), the rest after the header.
    fn answer_status(&mut self, cx: &mut Ctx, txd: &Txd, event_id: u8, status: u8) {
        let mut body = [0u8; 4];
        body[0] = status;
        // event() puts the body at RXD_LEN; the status byte belongs at
        // LEGACY_EVENT_HDR, which is the ext_eid byte of the header.
        self.answer(cx, txd, event_id, status, &body);
    }

    fn command(&mut self, cx: &mut Ctx, msg: &[u8]) {
        let Some(txd) = Txd::decode(msg) else {
            return;
        };
        let body = msg.get(txd.header_len()..).unwrap_or(&[]);
        self.log
            .commands
            .push((txd.cid, txd.ext_cid, txd.seq, txd.uni));
        let le32 = |o: usize| {
            body.get(o..o + 4)
                .map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        };
        if txd.uni {
            // struct mt76_connac_mcu_uni_event: cid, pad, status 0.
            let mut ev = [0u8; 8];
            ev[0] = txd.cid as u8;
            self.answer(cx, &txd, mcu::eid::GENERIC, 0, &ev);
            return;
        }
        let cmd = Cmd(u32::from(txd.cid as u8) | (u32::from(txd.ext_cid) << 8));
        match txd.cid as u8 {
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
                self.answer_status(cx, &txd, eid::PATCH_SEM, status);
            }
            0x01 | 0x05 => {
                // TARGET_ADDRESS_LEN_REQ / PATCH_START_REQ
                let (addr, len, mode) = (le32(0), le32(4), le32(8));
                self.fw.open = Some(Download {
                    addr,
                    len,
                    mode,
                    data: Vec::new(),
                });
                if len == 0 {
                    self.scatter(&[]);
                }
                if mode & dl_mode::NEED_RSP != 0 {
                    self.answer_status(cx, &txd, eid::GENERIC, 0);
                }
            }
            0x07 => {
                // PATCH_FINISH_REQ
                let ok = self.fw.sem && self.fw.open.is_none() && !self.has(Fault::PatchFails);
                if ok {
                    self.fw.patch_applied = true;
                }
                self.answer_status(cx, &txd, eid::GENERIC, u8::from(!ok));
            }
            0x02 => {
                // FW_START_REQ
                self.log.started = Some((le32(0), le32(4)));
                if !self.has(Fault::NeverReady) {
                    self.fw.ready_at = Some(cx.now() + self.cfg.boot_latency);
                }
                self.answer_status(cx, &txd, eid::GENERIC, 0);
            }
            0x04 => {
                // NIC_POWER_CTRL: restart into the ROM, no answer.
                self.fw.ready_at = None;
                self.fw.open = None;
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
                self.answer(cx, &txd, eid::ACCESS_REG, 0, &ev);
            }
            0xc0 => {
                // CE_CMD(REG_WRITE): no answer.
                self.chip_regs.insert(le32(0), le32(4));
            }
            mcu::MCU_CMD_EXT_CID => {
                self.answer(cx, &txd, eid::EXT, txd.ext_cid, &[0; 8]);
            }
            _ => self.answer(cx, &txd, eid::GENERIC, 0, &[0; 4]),
        }
    }
}

/// An MCU event: the header, then `body`.
fn event(event_id: u8, seq: u8, ext: u8, option: u8, body: &[u8]) -> Vec<u8> {
    let total = mcu::RXD_LEN + body.len();
    let rxd = Rxd {
        rx_len: total as u16,
        pkt_flag: 0,
        pkt_type: pkt_type::RX_EVENT,
        len: (total - 24) as u16,
        pkt_type_id: 0,
        eid: event_id,
        seq,
        option,
        ext_eid: ext,
        s2d: 0,
    };
    let mut hdr = [0u8; mcu::RXD_LEN];
    rxd.encode(&mut hdr);
    let mut v = hdr.to_vec();
    v.extend_from_slice(body);
    v
}

impl Device for Mt76Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.run_schedule(cx);
        let now = cx.now();
        let l1_window = regs::MT_HIF_REMAP_BASE_L1;
        let v = match offset {
            o if (l1_window..l1_window + 0x1_0000).contains(&o) => {
                let addr = ((self.l1 & 0xffff) << 16) | (o - l1_window) as u32;
                self.chip_read(cx, addr)
            }
            o if o == regs::MT_HIF_REMAP_L1.offset => self.l1,
            o if o == regs::MT_CONN_ON_LPCTL.offset => u32::from(self.own_sync(now)) << 2,
            o if o == regs::MT_CONN_ON_MISC.offset => self.fw_state(now),
            o if o == regs::MT_WFDMA0_GLO_CFG.offset => {
                let busy = if self.has(Fault::DmaBusy) { 0b1010 } else { 0 };
                self.glo_cfg | busy
            }
            o if o == regs::MT_WFDMA0_HOST_INT_STA.offset => self.int_sta,
            o if o == regs::MT_WFDMA0_HOST_INT_ENA.offset => self.int_ena,
            o if o == regs::MT_MCU_CMD.offset => self.mcu_cmd,
            o if o == regs::MT_WFDMA_DUMMY_CR.offset => self.dummy_cr,
            o if (regs::MT_TX_RING_BASE..regs::MT_TX_RING_BASE + 32 * 0x10).contains(&o) => {
                let r = &self.tx[(o - regs::MT_TX_RING_BASE) / 0x10];
                [r.base, r.size, r.cpu, r.dma][(o & 0xf) / 4]
            }
            o if (regs::MT_RX_EVENT_RING_BASE..regs::MT_RX_EVENT_RING_BASE + 8 * 0x10)
                .contains(&o) =>
            {
                let r = &self.rx[(o - regs::MT_RX_EVENT_RING_BASE) / 0x10];
                [r.base, r.size, r.cpu, r.dma][(o & 0xf) / 4]
            }
            o => self.regs.get(&o).copied().unwrap_or(0),
        };
        u64::from(v) & width.mask()
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.run_schedule(cx);
        let v = value as u32;
        let now = cx.now();
        let l1_window = regs::MT_HIF_REMAP_BASE_L1;
        match offset {
            o if (l1_window..l1_window + 0x1_0000).contains(&o) => {
                let addr = ((self.l1 & 0xffff) << 16) | (o - l1_window) as u32;
                self.chip_write(cx, addr, v);
            }
            o if o == regs::MT_HIF_REMAP_L1.offset => self.l1 = v,
            o if o == regs::MT_CONN_ON_LPCTL.offset => {
                if !self.has(Fault::OwnStuck) {
                    let at = now + self.cfg.own_latency;
                    if v & 1 != 0 {
                        self.own.1 = Some((at, true));
                    } else if v & 2 != 0 {
                        self.own.1 = Some((at, false));
                    }
                }
            }
            o if o == regs::MT_WFDMA0_GLO_CFG.offset => {
                let was = self.glo_cfg;
                self.glo_cfg = v & !0b1010;
                if was & 1 == 0 && self.tx_enabled() {
                    for n in 0..32 {
                        self.process_tx(cx, n);
                    }
                }
                if was & 4 == 0 && self.rx_enabled() {
                    for n in 0..8 {
                        self.deliver(cx, n);
                    }
                }
            }
            o if o == regs::MT_WFDMA0_HOST_INT_STA.offset => self.int_sta &= !v,
            o if o == regs::MT_WFDMA0_HOST_INT_ENA.offset => self.int_ena = v,
            o if o == regs::MT_MCU_CMD.offset => self.mcu_cmd &= !v,
            o if o == regs::MT_WFDMA_DUMMY_CR.offset => self.dummy_cr = v,
            o if o == regs::MT_WFDMA0_RST_DTX_PTR.offset => {
                for (i, r) in self.tx.iter_mut().enumerate() {
                    if v & (1 << i) != 0 {
                        r.dma = 0;
                    }
                }
            }
            o if o == regs::MT_WFDMA0_RST_DRX_PTR.offset => {
                for (i, r) in self.rx.iter_mut().enumerate() {
                    if v & (1 << i) != 0 {
                        r.dma = 0;
                    }
                }
            }
            o if (regs::MT_TX_RING_BASE..regs::MT_TX_RING_BASE + 32 * 0x10).contains(&o) => {
                let n = (o - regs::MT_TX_RING_BASE) / 0x10;
                let r = &mut self.tx[n];
                match (o & 0xf) / 4 {
                    0 => r.base = v,
                    1 => r.size = v & 0xfff,
                    2 => {
                        r.cpu = v;
                        self.process_tx(cx, n);
                    }
                    _ => r.dma = v,
                }
            }
            o if (regs::MT_RX_EVENT_RING_BASE..regs::MT_RX_EVENT_RING_BASE + 8 * 0x10)
                .contains(&o) =>
            {
                let n = (o - regs::MT_RX_EVENT_RING_BASE) / 0x10;
                let r = &mut self.rx[n];
                match (o & 0xf) / 4 {
                    0 => r.base = v,
                    1 => r.size = v & 0xfff,
                    2 => {
                        r.cpu = v;
                        self.deliver(cx, n);
                    }
                    _ => r.dma = v,
                }
            }
            o => {
                self.regs.insert(o, v);
            }
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.run_schedule(cx);
        self.scheduled.front().map(|(t, _, _)| *t)
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.int_sta & self.int_ena != 0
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
    }
}
