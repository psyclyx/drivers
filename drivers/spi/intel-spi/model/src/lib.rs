//! # halos-intel-spi-model
//!
//! An Intel PCH SPI flash controller, implementing [`sim::Device`], with a
//! [`spi_nor_model::Chip`] behind it:
//!
//! * the register block of the generation (`intel_spi::Kind`, offsets
//!   from `intel_spi::regs`): `HSFSTS_CTL` with write-1-to-clear status,
//!   `FSMIE`, a write-once `FLOCKDN`; `FADDR`; the 64-byte `FDATA` FIFO;
//!   `FRACC`, `FREG`, `PR`, `BFPREG`; `LVSCC`/`UVSCC`; on Baytrail, Lynx
//!   Point and Broxton the software sequencer (`SSFSTS_CTL`,
//!   `PREOP_OPTYPE`, `OPMENU`), frozen by `FLOCKDN`;
//! * the hardware sequencer: `FGO` runs read, write, 4 KiB / 64 KiB
//!   erase, RDSFDP, RDID, RDSR and WRSR cycles on the chip (sending WREN
//!   itself), `SCIP` set until the chip finishes (at least
//!   [`ModelConfig::t_cycle`]), then `FDONE`;
//! * the software sequencer: `SCGO` runs `OPMENU[COP]` with its `OPTYPE`,
//!   prefixed by `PREOP[SPOP]` when `ACS` is set, through the chip's
//!   opcode interpreter (a program without WREN is silently dropped, as
//!   a real part drops it);
//! * protection: a cycle into a region the host may not read or write
//!   (`FRACC`) sets `AEL`; into a protected range (`PR` `WPE`/`RPE`), or a
//!   write to the BIOS region while `BCR.WPD` is clear, sets `FCERR`.
//!   `BCR` lives in [`SpiConfig`], the function's configuration space,
//!   which refuses `WPD` when the firmware set `BLE`;
//! * a flash descriptor written into the chip at reset (signature,
//!   `FLMAP0`, `FLCOMP` for the chip's size).
//!
//! Faults ([`Fault`]): a cycle that never finishes, `FCERR` on the next
//! cycle, and [`IntelSpiModel::vanish`].
//!
//! Behaviour is written from the PCH datasheets' register descriptions,
//! independently of the driver; only the register layout is shared.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::cell::Cell;
use std::rc::Rc;
use std::time::Duration;

use hw::{Instant, PciConfig, PciId};
use intel_spi::Kind;
use intel_spi::regs::{
    BCR, BCR_WPD, FLVALSIG_MAGIC, HSFSTS_CTL, LVSCC, OPMENU0, OPMENU1, PREOP_OPTYPE, UVSCC,
};
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};
use spi_nor_model::{Chip, ChipConfig, Data};

/// `BCR.BLE`: BIOS lock enable (the firmware's SMM handler clears `WPD`).
pub const BCR_BLE: u32 = 1 << 1;

/// A flash region the firmware describes: base and limit in 4 KiB units
/// (an unused region is `base > limit`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegionCfg {
    /// Base (4 KiB units).
    pub base: u32,
    /// Limit, inclusive (4 KiB units).
    pub limit: u32,
}

impl RegionCfg {
    /// An unused region (`FREG` = `0x7fff`).
    pub const UNUSED: Self = Self {
        base: 0x7fff,
        limit: 0,
    };
}

/// A protected range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PrCfg {
    /// Base (4 KiB units).
    pub base: u32,
    /// Limit, inclusive (4 KiB units).
    pub limit: u32,
    /// Writes and erases refused.
    pub write: bool,
    /// Reads refused.
    pub read: bool,
}

/// What the controller and its firmware setup are.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The register layout generation.
    pub kind: Kind,
    /// The flash.
    pub chip: ChipConfig,
    /// `FREG(n)`; missing ones are unused.
    pub regions: Vec<RegionCfg>,
    /// `FRACC.BRRA`: regions the host may read.
    pub read_access: u8,
    /// `FRACC.BRWA`: regions the host may write.
    pub write_access: u8,
    /// `PR(n)`.
    pub prs: Vec<PrCfg>,
    /// `FLOCKDN` set by the firmware.
    pub locked: bool,
    /// The firmware's `OPMENU` (index 0..8).
    pub opmenu: [u8; 8],
    /// The firmware's `PREOP` (two prefix opcodes).
    pub preop: u16,
    /// The firmware's `OPTYPE` (two bits per `OPMENU` entry).
    pub optype: u16,
    /// `LVSCC`.
    pub lvscc: u32,
    /// `UVSCC`.
    pub uvscc: u32,
    /// `BCR` at reset (`WPD` clear: BIOS writes blocked).
    pub bcr: u32,
    /// Write a flash descriptor at reset.
    pub descriptor: bool,
    /// Two flash components (`FLMAP0.NC = 1`).
    pub two_components: bool,
    /// The shortest cycle.
    pub t_cycle: Duration,
}

impl ModelConfig {
    /// A Cannon Lake-and-later PCH with a 16 MiB part: descriptor at 0,
    /// ME at 4 KiB..1 MiB, BIOS from 1 MiB, the host allowed to read the
    /// descriptor and the BIOS and write the BIOS, no protected range, the
    /// configuration locked, 4 KiB and 64 KiB erase opcodes in the VSCCs.
    #[must_use]
    pub fn cnl() -> Self {
        Self {
            kind: Kind::Cnl,
            chip: ChipConfig::w25q128(),
            regions: vec![
                RegionCfg { base: 0, limit: 0 },
                RegionCfg {
                    base: 0x100,
                    limit: 0xfff,
                },
                RegionCfg {
                    base: 0x1,
                    limit: 0xff,
                },
            ],
            read_access: 0b011,
            write_access: 0b010,
            prs: Vec::new(),
            locked: true,
            opmenu: [0; 8],
            preop: 0,
            optype: 0,
            lvscc: (0xd8 << 16) | (0x20 << 8) | 0b0101,
            uvscc: (0xd8 << 16) | (0x20 << 8) | 0b0101,
            bcr: 0,
            descriptor: true,
            two_components: false,
            t_cycle: Duration::from_micros(15),
        }
    }

    /// The same setup on a Lynx Point PCH: the software sequencer for
    /// register commands, with the firmware's usual locked opcode menu
    /// (RDSR, RDID, READ, RDSFDP, WREN, PP, 4K erase, 64K erase) and WREN
    /// as the first prefix. Linux's spi-nor core only writes when WREN is
    /// in the menu (`intel_spi_supports_mem_op` checks every opcode).
    #[must_use]
    pub fn lpt() -> Self {
        Self {
            kind: Kind::Lpt,
            opmenu: [0x05, 0x9f, 0x03, 0x5a, 0x06, 0x02, 0x20, 0xd8],
            preop: 0x5006,
            // RDSR/RDID read no addr (0), READ/RDSFDP read with addr (2),
            // WREN write no addr (1), PP/erases write with addr (3).
            optype: 0b11_11_11_01_10_10_00_00,
            ..Self::cnl()
        }
    }

    /// The same on Broxton.
    #[must_use]
    pub fn bxt() -> Self {
        Self {
            kind: Kind::Bxt,
            ..Self::lpt()
        }
    }

    /// `FLCOMP.C0DEN` for the chip.
    #[must_use]
    pub fn c0den(&self) -> u32 {
        (self.chip.size / (512 * 1024)).trailing_zeros()
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::cnl()
    }
}

/// A fault to inject.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Every cycle from now on stays in progress (`SCIP` never clears).
    StuckBusy,
    /// The next cycle ends with `FCERR` (one-shot).
    CycleError,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Hardware sequencer cycles started.
    pub hw_cycles: u64,
    /// Software sequencer cycles started.
    pub sw_cycles: u64,
    /// Cycles that ended with `FCERR`.
    pub fcerr: u64,
    /// Cycles that ended with `AEL`.
    pub ael: u64,
    /// `FGO`/`SCGO` written while a cycle was in progress.
    pub overlapping: u64,
    /// Atomic (prefixed) software cycles.
    pub atomic: u64,
}

/// The configuration space of the SPI function: `BCR` with the BIOS
/// lock, the rest a plain byte array. Shares `BCR` with the model.
#[derive(Debug, Clone)]
pub struct SpiConfig {
    bytes: ConfigBytes,
    bcr: Rc<Cell<u32>>,
}

impl PciConfig for SpiConfig {
    fn read32(&self, offset: u16) -> u32 {
        if offset == BCR {
            self.bcr.get()
        } else {
            self.bytes.read32(offset)
        }
    }
    fn write32(&self, offset: u16, value: u32) {
        if offset == BCR {
            let cur = self.bcr.get();
            // BLE: the SMM handler clears WPD again; BLE itself is
            // write-once.
            let mut v = (value & BCR_WPD) | (cur & BCR_BLE) | (value & BCR_BLE);
            if cur & BCR_BLE != 0 {
                v &= !BCR_WPD;
            }
            self.bcr.set(v);
        } else {
            self.bytes.write32(offset, value);
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Pending {
    end: Option<Instant>,
    fcerr: bool,
    ael: bool,
}

/// The controller.
#[derive(Debug)]
pub struct IntelSpiModel {
    cfg: ModelConfig,
    chip: Chip,
    presence: Presence,
    bcr: Rc<Cell<u32>>,
    // HSFSTS_CTL state.
    status: u32,
    fsmie: bool,
    flockdn: bool,
    fcycle: u32,
    fdbc: u32,
    hw: Option<Pending>,
    faddr: u32,
    fdata: [u32; 16],
    // Software sequencer.
    ssfsts: u32,
    sw: Option<Pending>,
    preop_optype: u32,
    opmenu: [u32; 2],
    stuck: bool,
    error_next: bool,
    stats: Stats,
}

/// The size of the register window.
pub const REGS_LEN: usize = 0x200;

const HS_FDONE: u32 = 1 << 0;
const HS_FCERR: u32 = 1 << 1;
const HS_AEL: u32 = 1 << 2;
const HS_SCIP: u32 = 1 << 5;
const HS_FDV: u32 = 1 << 14;
const HS_FLOCKDN: u32 = 1 << 15;
const HS_FGO: u32 = 1 << 16;
const HS_FSMIE: u32 = 1 << 31;
const SS_SCIP: u32 = 1 << 0;
const SS_FDONE: u32 = 1 << 2;
const SS_FCERR: u32 = 1 << 3;
const SS_AEL: u32 = 1 << 4;
const SS_SCGO: u32 = 1 << 9;
const SS_ACS: u32 = 1 << 10;
const SS_SPOP: u32 = 1 << 11;
const SS_DS: u32 = 1 << 22;

impl IntelSpiModel {
    /// A controller in its post-firmware state, with an erased chip (plus
    /// the descriptor when configured).
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut chip = Chip::new(cfg.chip.clone());
        if cfg.descriptor {
            let m = chip.mem_mut();
            m[0x10..0x14].copy_from_slice(&FLVALSIG_MAGIC.to_le_bytes());
            let flmap0: u32 = 0x03 | (u32::from(cfg.two_components) << 8);
            m[0x14..0x18].copy_from_slice(&flmap0.to_le_bytes());
            m[0x30..0x34].copy_from_slice(&cfg.c0den().to_le_bytes());
        }
        let bcr = Rc::new(Cell::new(cfg.bcr));
        Self {
            chip,
            presence: Presence::new(REGS_LEN),
            bcr,
            status: if cfg.descriptor { HS_FDV } else { 0 },
            fsmie: true,
            flockdn: cfg.locked,
            fcycle: 0,
            fdbc: 0,
            hw: None,
            faddr: 0,
            fdata: [0; 16],
            ssfsts: 1 << 23,
            sw: None,
            preop_optype: u32::from(cfg.preop) | u32::from(cfg.optype) << 16,
            opmenu: [
                u32::from_le_bytes([cfg.opmenu[0], cfg.opmenu[1], cfg.opmenu[2], cfg.opmenu[3]]),
                u32::from_le_bytes([cfg.opmenu[4], cfg.opmenu[5], cfg.opmenu[6], cfg.opmenu[7]]),
            ],
            stuck: false,
            error_next: false,
            stats: Stats::default(),
            cfg,
        }
    }

    /// The function's configuration space (`BCR` shared with the model).
    #[must_use]
    pub fn pci_config(&self) -> SpiConfig {
        SpiConfig {
            bytes: ConfigBytes::new().with_id(PciId::new(0x8086, 0x51a4)),
            bcr: Rc::clone(&self.bcr),
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The flash.
    #[must_use]
    pub fn chip(&self) -> &Chip {
        &self.chip
    }
    /// The flash, for a test to preload or inspect.
    pub fn chip_mut(&mut self) -> &mut Chip {
        &mut self.chip
    }
    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }
    /// `HSFSTS_CTL.FSMIE`.
    #[must_use]
    pub fn smi_enabled(&self) -> bool {
        self.fsmie
    }
    /// `BCR`.
    #[must_use]
    pub fn bcr(&self) -> u32 {
        self.bcr.get()
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::StuckBusy => self.stuck = true,
            Fault::CycleError => self.error_next = true,
        }
    }
    /// Leave the bus: every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn layout(&self) -> intel_spi::Layout {
        self.cfg.kind.layout()
    }

    fn freg(&self, i: usize) -> u32 {
        let r = self
            .cfg
            .regions
            .get(i)
            .copied()
            .unwrap_or(RegionCfg::UNUSED);
        r.base | r.limit << 16
    }

    fn pr(&self, i: usize) -> u32 {
        self.cfg.prs.get(i).map_or(0, |p| {
            p.base | p.limit << 16 | u32::from(p.read) << 15 | u32::from(p.write) << 31
        })
    }

    fn region_of(&self, addr: u64) -> Option<usize> {
        self.cfg.regions.iter().position(|r| {
            r.base <= r.limit
                && addr >= u64::from(r.base) << 12
                && addr < (u64::from(r.limit) + 1) << 12
        })
    }

    /// The protection verdict for `len` bytes at `addr`: (`FCERR`, `AEL`).
    fn check(&self, addr: u64, len: u64, write: bool) -> (bool, bool) {
        let last = addr + len.max(1) - 1;
        for a in [addr, last] {
            if let Some(i) = self.region_of(a) {
                let allowed = if write {
                    i < 8 && self.cfg.write_access & (1 << i) != 0
                } else {
                    i < 8 && self.cfg.read_access & (1 << i) != 0
                };
                if !allowed {
                    return (false, true);
                }
                if write && i == 1 && self.bcr.get() & BCR_WPD == 0 {
                    return (true, false);
                }
            }
        }
        let blocked = self.cfg.prs.iter().take(self.layout().pr_num).any(|p| {
            (if write { p.write } else { p.read })
                && last >= u64::from(p.base) << 12
                && addr < (u64::from(p.limit) + 1) << 12
        });
        (blocked, false)
    }

    fn fifo_bytes(&self, n: usize) -> Vec<u8> {
        self.fdata
            .iter()
            .flat_map(|w| w.to_le_bytes())
            .take(n)
            .collect()
    }

    fn fill_fifo(&mut self, b: &[u8]) {
        for (i, c) in b.chunks(4).enumerate() {
            let mut w = [0u8; 4];
            w[..c.len()].copy_from_slice(c);
            self.fdata[i] = u32::from_le_bytes(w);
        }
    }

    /// Bring both sequencers up to `now`.
    fn settle(&mut self, now: Instant) {
        if let Some(p) = self.hw
            && p.end.is_some_and(|e| now >= e)
        {
            self.status |= HS_FDONE;
            if p.fcerr {
                self.status |= HS_FCERR;
                self.stats.fcerr += 1;
            }
            if p.ael {
                self.status |= HS_AEL;
                self.stats.ael += 1;
            }
            self.hw = None;
        }
        if let Some(p) = self.sw
            && p.end.is_some_and(|e| now >= e)
        {
            self.ssfsts |= SS_FDONE;
            if p.fcerr {
                self.ssfsts |= SS_FCERR;
                self.stats.fcerr += 1;
            }
            if p.ael {
                self.ssfsts |= SS_AEL;
                self.stats.ael += 1;
            }
            self.sw = None;
        }
    }

    fn busy(&self) -> bool {
        self.hw.is_some() || self.sw.is_some()
    }

    fn finish(&mut self, now: Instant, fcerr: bool, ael: bool) -> Pending {
        let fcerr = fcerr || std::mem::take(&mut self.error_next);
        let chip_done = self.chip.busy_until().max(now);
        let end = (!self.stuck).then(|| chip_done.max(now + self.cfg.t_cycle));
        Pending { end, fcerr, ael }
    }

    /// `FGO`: run the hardware cycle programmed in `HSFSTS_CTL`.
    fn hw_cycle(&mut self, now: Instant) {
        self.stats.hw_cycles += 1;
        let addr = u64::from(self.faddr & 0x07ff_ffff);
        let n = self.fdbc as usize + 1;
        let (mut fcerr, mut ael) = (false, false);
        match self.fcycle {
            0 => {
                (fcerr, ael) = self.check(addr, n as u64, false);
                if !fcerr && !ael {
                    let mut b = vec![0u8; n];
                    fcerr = self.chip.read(now, addr, &mut b).is_err();
                    self.fill_fifo(&b);
                }
            }
            2 => {
                (fcerr, ael) = self.check(addr, n as u64, true);
                if !fcerr && !ael {
                    let b = self.fifo_bytes(n);
                    fcerr = self.chip.program(now, addr, &b).is_err();
                }
            }
            3 | 4 => {
                let size = if self.fcycle == 3 { 4096 } else { 65536 };
                let base = addr & !(u64::from(size) - 1);
                (fcerr, ael) = self.check(base, u64::from(size), true);
                if !fcerr && !ael {
                    fcerr = self.chip.erase(now, base, size).is_err();
                }
            }
            5 => {
                let mut b = vec![0u8; n];
                fcerr = self.chip.read_sfdp(now, addr as u32, &mut b).is_err();
                self.fill_fifo(&b);
            }
            6 => {
                let mut b = vec![0u8; n];
                fcerr = self
                    .chip
                    .exec(now, spi_nor::opcode::SPINOR_OP_RDID, None, Data::In(&mut b))
                    .is_err();
                self.fill_fifo(&b);
            }
            8 => {
                let s = self.chip.status(now);
                self.fill_fifo(&[s; 4]);
            }
            7 => {
                let b = self.fifo_bytes(n);
                let _ = self
                    .chip
                    .exec(now, spi_nor::opcode::SPINOR_OP_WREN, None, Data::None);
                fcerr = self
                    .chip
                    .exec(now, spi_nor::opcode::SPINOR_OP_WRSR, None, Data::Out(&b))
                    .is_err();
            }
            _ => fcerr = true,
        }
        self.hw = Some(self.finish(now, fcerr, ael));
    }

    /// `SCGO`: run `OPMENU[COP]` through the software sequencer.
    fn sw_cycle(&mut self, now: Instant, ctl: u32) {
        self.stats.sw_cycles += 1;
        let cop = ((ctl >> 12) & 7) as usize;
        let opcode = (self.opmenu[cop / 4] >> ((cop % 4) * 8)) as u8;
        let optype = (self.preop_optype >> (16 + 2 * cop)) & 3;
        let n = if ctl & SS_DS != 0 {
            ((ctl >> 16) & 0x3f) as usize + 1
        } else {
            0
        };
        let addr = u64::from(self.faddr & 0x07ff_ffff);
        let with_addr = optype & 2 != 0;
        let write = optype & 1 != 0;
        let (mut fcerr, mut ael) = (false, false);
        if with_addr {
            (fcerr, ael) = self.check(addr, n.max(1) as u64, write);
        }
        if !fcerr && !ael {
            if ctl & SS_ACS != 0 {
                self.stats.atomic += 1;
                let pre = if ctl & SS_SPOP != 0 {
                    (self.preop_optype >> 8) as u8
                } else {
                    self.preop_optype as u8
                };
                let _ = self.chip.exec(now, pre, None, Data::None);
            }
            let a = with_addr.then_some(addr);
            if write {
                let b = self.fifo_bytes(n);
                let data = if n == 0 { Data::None } else { Data::Out(&b) };
                // A real part silently drops what it refuses (no WEL);
                // only a busy part is an error the controller sees.
                if let Err(spi_nor_model::Refused::Busy) = self.chip.exec(now, opcode, a, data) {
                    fcerr = true;
                }
            } else {
                let mut b = vec![0u8; n.max(1)];
                fcerr = self.chip.exec(now, opcode, a, Data::In(&mut b)).is_err();
                self.fill_fifo(&b);
            }
        }
        self.sw = Some(self.finish(now, fcerr, ael));
    }
}

impl DwordRegs for IntelSpiModel {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        self.settle(cx.now());
        let l = self.layout();
        let sregs = l.sregs.unwrap_or(usize::MAX);
        match off {
            0x00 => self.freg(1),
            0x04 => {
                let scip = if self.hw.is_some() { HS_SCIP } else { 0 };
                self.status
                    | scip
                    | (u32::from(self.flockdn) * HS_FLOCKDN)
                    | (u32::from(self.fsmie) * HS_FSMIE)
                    | self.fcycle << 17
                    | self.fdbc << 24
            }
            0x08 => self.faddr,
            0x0c => 0,
            0x10..=0x4c => self.fdata[(off - 0x10) / 4],
            0x50 => u32::from(self.cfg.read_access) | u32::from(self.cfg.write_access) << 8,
            o if o >= 0x54 && o < 0x54 + 4 * l.nregions => self.freg((o - 0x54) / 4),
            o if o >= l.pregs && o < l.pregs + 4 * l.pr_num => self.pr((o - l.pregs) / 4),
            o if o == sregs => {
                let scip = if self.sw.is_some() { SS_SCIP } else { 0 };
                self.ssfsts | scip
            }
            o if o == sregs.wrapping_add(PREOP_OPTYPE) => self.preop_optype,
            o if o == sregs.wrapping_add(OPMENU0) => self.opmenu[0],
            o if o == sregs.wrapping_add(OPMENU1) => self.opmenu[1],
            o if o == LVSCC.offset => self.cfg.lvscc,
            o if o == UVSCC.offset => self.cfg.uvscc,
            _ => 0,
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let now = cx.now();
        self.settle(now);
        let l = self.layout();
        let sregs = l.sregs.unwrap_or(usize::MAX);
        match off {
            o if o == HSFSTS_CTL.offset => {
                self.status &= !(v & (HS_FDONE | HS_FCERR | HS_AEL));
                self.fsmie = v & HS_FSMIE != 0;
                if v & HS_FLOCKDN != 0 {
                    self.flockdn = true;
                }
                if v & HS_FGO != 0 {
                    if self.busy() {
                        self.stats.overlapping += 1;
                        self.status |= HS_FCERR;
                    } else {
                        self.fcycle = (v >> 17) & 0xf;
                        self.fdbc = (v >> 24) & 0x3f;
                        self.status &= !(HS_FDONE | HS_FCERR | HS_AEL);
                        self.hw_cycle(now);
                    }
                } else {
                    self.fcycle = (v >> 17) & 0xf;
                    self.fdbc = (v >> 24) & 0x3f;
                }
            }
            0x08 => self.faddr = v,
            0x10..=0x4c => self.fdata[(off - 0x10) / 4] = v,
            o if o == sregs => {
                self.ssfsts &= !(v & (SS_FDONE | SS_FCERR | SS_AEL));
                self.ssfsts = (self.ssfsts & !(1 << 23)) | (v & (1 << 23));
                if v & SS_SCGO != 0 {
                    if self.busy() {
                        self.stats.overlapping += 1;
                        self.ssfsts |= SS_FCERR;
                    } else {
                        self.ssfsts &= !(SS_FDONE | SS_FCERR | SS_AEL);
                        self.sw_cycle(now, v);
                    }
                }
            }
            o if o == sregs.wrapping_add(PREOP_OPTYPE) && !self.flockdn => self.preop_optype = v,
            o if o == sregs.wrapping_add(OPMENU0) && !self.flockdn => self.opmenu[0] = v,
            o if o == sregs.wrapping_add(OPMENU1) && !self.flockdn => self.opmenu[1] = v,
            _ => {}
        }
    }
}

impl Device for IntelSpiModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.settle(cx.now());
        [self.hw, self.sw]
            .into_iter()
            .flatten()
            .filter_map(|p| p.end)
            .min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bcr_honours_ble() {
        let m = IntelSpiModel::new(ModelConfig::cnl());
        let c = m.pci_config();
        c.write32(BCR, BCR_WPD);
        assert_eq!(m.bcr() & BCR_WPD, BCR_WPD);
        let m = IntelSpiModel::new(ModelConfig {
            bcr: BCR_BLE,
            ..ModelConfig::cnl()
        });
        let c = m.pci_config();
        c.write32(BCR, BCR_WPD | BCR_BLE);
        assert_eq!(m.bcr(), BCR_BLE);
    }

    #[test]
    fn descriptor_in_flash() {
        let m = IntelSpiModel::new(ModelConfig::cnl());
        assert_eq!(&m.chip().mem()[0x10..0x14], &FLVALSIG_MAGIC.to_le_bytes());
        assert_eq!(m.config().c0den(), 5);
        assert_eq!(m.check(0x10_0000, 64, false), (false, false));
        assert_eq!(m.check(0x1000, 64, false), (false, true));
        assert_eq!(m.check(0x10_0000, 64, true), (true, false));
    }
}
