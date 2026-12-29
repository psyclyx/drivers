//! # halos-ahci-model
//!
//! A software AHCI HBA with SATA disks behind it, implementing
//! [`sim::Device`], derived from AHCI 1.3.1 (§3 registers, §5 port
//! state machines, §10 software initialisation) and SATA 3.x FIS rules,
//! for exercising `halos-ahci` against something that behaves like silicon:
//!
//! * the generic host registers (`CAP`, `GHC` with `HR` self-clear and
//!   `AE`, RW1C `IS`, `PI`, `VS`, `CAP2`, `BOHC` with a BIOS that may hold
//!   the semaphore) and per-port registers with their RO / RW1C /
//!   write-sets-bits semantics (`PxIS`, `PxSERR`, `PxSACT`, `PxCI`);
//! * the `PxCMD.ST/CR` and `FRE/FR` engines with latencies, `CLO`, and the
//!   `PxSCTL.DET` COMRESET sequence (`SStatus` → `DET = 3`, `SError.X/N`,
//!   `PxIS.PRCS`, then the signature D2H FIS after a configurable spin-up,
//!   updating `PxTFD`/`PxSIG`);
//! * a command-list consumer honouring `PxCI` and `PxSACT`: one non-NCQ
//!   command at a time, NCQ commands queued and completed (optionally out
//!   of order) through Set Device Bits FISes; PRDT walking for data in and
//!   out; `PRDBC`; D2H and PIO Setup FISes into the received-FIS area with
//!   the matching `PxIS` bits; the engine halting on a task file error as
//!   the spec requires;
//! * a [`Disk`] executing IDENTIFY, READ/WRITE DMA (EXT), READ/WRITE FPDMA
//!   QUEUED, FLUSH, TRIM, SET FEATURES, READ LOG (DMA) EXT (including the
//!   NCQ error log) and SMART against a `Vec<u8>`;
//! * fault injection: task file errors on a given opcode or tag, interface
//!   and host bus errors, dropped and delayed completions, device
//!   disconnect and hotplug, a device that never clears `BSY`, a slow
//!   spin-up, an HBA reset that hangs, an HBA that vanishes from the bus.
//!
//! The model decodes FISes and headers with `ahci::wire`, pure data
//! code shared with the driver; everything about *behaviour* is written
//! here independently, so the two check each other.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

mod disk;
pub mod pci;

use std::time::Duration;

use ahci::regs::{self, Bohc, Cap, Cap2, Ghc, PortCmd, PortIrq, SControl, SError, SStatus};
use ahci::wire::cmd::{
    CMD_HDR_SIZE, CMD_TBL_PRDT, CmdHeader, CmdHeaderFields, PRDT_ENTRY_SIZE, PrdtEntry,
};
use ahci::wire::fis::{D2hFis, H2D_FIS_LEN, H2dFis, PioSetupFis, SdbFis, rx_fis};
use ahci::wire::taskfile::{Status, Taskfile};
use hw::{Bits, BusAddr, Instant};
use sim::{Bus, Ctx, Device, Presence, Width};

/// Register offsets, from the driver's map (`ahci::regs::AHCI`); the
/// port registers as port 0's, which is how the model decodes every port.
mod off {
    use ahci::regs::{
        HOST_BOHC, HOST_CAP, HOST_CAP2, HOST_CTL, HOST_IRQ_STAT, HOST_PORTS_IMPL, HOST_VERSION,
        PORT_CMD, PORT_CMD_ISSUE, PORT_DEVSLP, PORT_FBS, PORT_FIS_ADDR, PORT_FIS_ADDR_HI,
        PORT_IRQ_MASK, PORT_IRQ_STAT, PORT_LST_ADDR, PORT_LST_ADDR_HI, PORT_SCR_ACT, PORT_SCR_CTL,
        PORT_SCR_ERR, PORT_SCR_NTF, PORT_SCR_STAT, PORT_SIG, PORT_TFDATA,
    };
    pub(super) const CAP: usize = HOST_CAP.offset;
    pub(super) const GHC: usize = HOST_CTL.offset;
    pub(super) const IS: usize = HOST_IRQ_STAT.offset;
    pub(super) const PI: usize = HOST_PORTS_IMPL.offset;
    pub(super) const VS: usize = HOST_VERSION.offset;
    pub(super) const CAP2: usize = HOST_CAP2.offset;
    pub(super) const BOHC: usize = HOST_BOHC.offset;
    pub(super) const CLB: usize = PORT_LST_ADDR.offset;
    pub(super) const CLBU: usize = PORT_LST_ADDR_HI.offset;
    pub(super) const FB: usize = PORT_FIS_ADDR.offset;
    pub(super) const FBU: usize = PORT_FIS_ADDR_HI.offset;
    pub(super) const PIS: usize = PORT_IRQ_STAT.offset;
    pub(super) const PIE: usize = PORT_IRQ_MASK.offset;
    pub(super) const CMD: usize = PORT_CMD.offset;
    pub(super) const TFD: usize = PORT_TFDATA.offset;
    pub(super) const SIG: usize = PORT_SIG.offset;
    pub(super) const SSTS: usize = PORT_SCR_STAT.offset;
    pub(super) const SCTL: usize = PORT_SCR_CTL.offset;
    pub(super) const SERR: usize = PORT_SCR_ERR.offset;
    pub(super) const SACT: usize = PORT_SCR_ACT.offset;
    pub(super) const CI: usize = PORT_CMD_ISSUE.offset;
    pub(super) const SNTF: usize = PORT_SCR_NTF.offset;
    pub(super) const FBS: usize = PORT_FBS.offset;
    pub(super) const DEVSLP: usize = PORT_DEVSLP.offset;
}

pub use disk::{Disk, DiskConfig, Outcome, Xfer};
pub use pci::HbaConfig;

/// Static HBA properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Ports implemented (`CAP.NP + 1`), 1..=32.
    pub ports: u8,
    /// `PI`, or `None` for the low `ports` bits.
    pub port_map: Option<u32>,
    /// Command slots per port (`CAP.NCS + 1`), 1..=32.
    pub slots: u8,
    /// `CAP.S64A`.
    pub s64a: bool,
    /// `CAP.SSS`: devices are detected only after `PxCMD.SUD`.
    pub sss: bool,
    /// `CAP.SNCQ`.
    pub ncq: bool,
    /// `CAP.SCLO`.
    pub clo: bool,
    /// `CAP.SSNTF`.
    pub sntf: bool,
    /// `CAP.SALP`.
    pub alpm: bool,
    /// `CAP.PSC` / `CAP.SSC`.
    pub partial_slumber: bool,
    /// `CAP.SAM`: AHCI-only, `GHC.AE` read-only 1.
    pub sam: bool,
    /// `CAP2.SDS | SADM` and `PxDEVSLP.DSP`.
    pub devslp: bool,
    /// `VS`.
    pub version: u32,
    /// `CAP2.BOH` present.
    pub boh: bool,
    /// BIOS holds the semaphore at start.
    pub bios_owned: bool,
    /// BIOS sets `BB` and takes `bios_release_latency` to release.
    pub bios_busy: bool,
    /// Time from `OOS` to `BOS` clearing.
    pub bios_release_latency: Duration,
    /// `GHC.HR` to self-clear.
    pub reset_latency: Duration,
    /// `PxCMD.ST` → `CR` and `FRE` → `FR` transitions.
    pub engine_latency: Duration,
    /// `PxCMD.CLO` to take effect.
    pub clo_latency: Duration,
    /// COMRESET release to `SStatus.DET = 3`.
    pub comreset_latency: Duration,
    /// Link up to the signature D2H FIS (device "spin-up").
    pub sig_latency: Duration,
    /// Command fetch to completion.
    pub cmd_latency: Duration,
    /// Complete NCQ batches in reverse tag order (out-of-order test).
    pub ncq_reverse: bool,
    /// The disk on each port (index = port), `None` for an empty port.
    pub disks: Vec<Option<DiskConfig>>,
    /// A Marvell 6121/6145 PATA port at this index: in `PI`, but not an
    /// AHCI port. It holds an interrupt pending with every enable set,
    /// and `GHC.HR` leaves it so.
    pub pata_port: Option<u8>,
    /// Intel RST remapping: `Some(classes)` sets `VSCAP` bit 0 and, for
    /// each nonzero class code, the device's `REMAP_CAP` bit and its
    /// device class register (`0x880 + 0x80 * i`).
    pub remap: Option<[u32; 3]>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            ports: 6,
            port_map: None,
            slots: 32,
            s64a: true,
            sss: false,
            ncq: true,
            clo: true,
            sntf: true,
            alpm: true,
            partial_slumber: true,
            sam: false,
            devslp: false,
            version: regs::version(1, 0x0300),
            boh: false,
            bios_owned: false,
            bios_busy: false,
            bios_release_latency: Duration::from_millis(5),
            reset_latency: Duration::from_millis(1),
            engine_latency: Duration::from_micros(100),
            clo_latency: Duration::from_micros(100),
            comreset_latency: Duration::from_millis(2),
            sig_latency: Duration::from_millis(5),
            cmd_latency: Duration::from_micros(10),
            ncq_reverse: false,
            disks: vec![Some(DiskConfig::default()), None, None, None, None, None],
            pata_port: None,
            remap: None,
        }
    }
}

/// A fault to apply to one command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Complete with this status/error instead of executing (a task file
    /// error: `PxIS.TFES`, engine halts; NCQ: the error log names the tag).
    TaskfileError {
        /// Status register (`ERR` or `DF` should be set).
        status: u8,
        /// Error register.
        error: u8,
    },
    /// Interface fatal error (`PxIS.IFS`, `SError` CRC/handshake bits);
    /// the command never completes and the engine halts.
    InterfaceError,
    /// Host bus fatal error (`PxIS.HBFS`); same consequences.
    HostBusError,
    /// Never complete (the host must time out).
    Drop,
    /// Complete `Duration` later than normal.
    Delay(Duration),
}

/// Which command a [`Fault`] applies to: the first fetched command that
/// matches every `Some` field on `port`. Rules are consumed once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultRule {
    /// Port.
    pub port: u8,
    /// Opcode, or any.
    pub opcode: Option<u8>,
    /// Slot / tag, or any.
    pub tag: Option<u8>,
    /// What to do.
    pub fault: Fault,
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Commands fetched from command lists.
    pub fetched: u64,
    /// Commands completed (any outcome).
    pub completed: u64,
    /// NCQ commands fetched.
    pub ncq: u64,
    /// Set Device Bits FISes posted.
    pub sdb_fises: u64,
    /// NCQ commands issued through `PxCI` without their `PxSACT` bit.
    pub ncq_without_sact: u64,
    /// `PxCMD.ST` set while `FRE` was clear (spec violation).
    pub st_without_fre: u64,
    /// Register accesses of a width other than 32 bits.
    pub bad_width: u64,
    /// Writes to read-only registers or reserved offsets.
    pub bad_writes: u64,
    /// Non-NCQ commands fetched while another was in progress.
    pub overlapping: u64,
}

/// Snapshot of a port's registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct PortRegs {
    pub clb: u32,
    pub clbu: u32,
    pub fb: u32,
    pub fbu: u32,
    pub is: u32,
    pub ie: u32,
    pub cmd: u32,
    pub tfd: u32,
    pub sig: u32,
    pub ssts: u32,
    pub sctl: u32,
    pub serr: u32,
    pub sact: u32,
    pub ci: u32,
    pub sntf: u32,
    pub fbs: u32,
    pub devslp: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Link {
    /// No device, or PHY disabled.
    Down,
    /// COMRESET released; PHY coming up at `at`.
    Coming { at: Instant },
    /// PHY ready; the signature FIS lands at `sig_at` if pending.
    Up { sig_at: Option<Instant> },
}

#[derive(Debug, Clone)]
struct Pending {
    slot: u8,
    tf: Taskfile,
    hdr: CmdHeaderFields,
    ready_at: Instant,
    ncq: bool,
    fault: Option<Fault>,
}

#[derive(Debug, Clone)]
struct PortState {
    r: PortRegs,
    disk: Option<Disk>,
    link: Link,
    cr_at: Option<(Instant, bool)>,
    fr_at: Option<(Instant, bool)>,
    clo_at: Option<Instant>,
    halted: bool,
    fetched: u32,
    pending: Vec<Pending>,
    never_ready: bool,
    spinup: Duration,
    present: bool,
}

impl PortState {
    fn new(disk: Option<DiskConfig>, cap_bits: u32) -> Self {
        let present = disk.is_some();
        Self {
            r: PortRegs {
                cmd: cap_bits,
                tfd: 0x7f,
                ..PortRegs::default()
            },
            disk: disk.map(Disk::new),
            link: Link::Down,
            cr_at: None,
            fr_at: None,
            clo_at: None,
            halted: false,
            fetched: 0,
            pending: Vec::new(),
            never_ready: false,
            spinup: Duration::ZERO,
            present,
        }
    }

    fn cmd(&self) -> PortCmd {
        PortCmd(self.r.cmd)
    }
    fn set_cmd(&mut self, c: PortCmd) {
        self.r.cmd = c.raw();
    }
    fn fre(&self) -> bool {
        self.cmd().is_set(PortCmd::FRE)
    }
    fn fis_base(&self) -> BusAddr {
        BusAddr(u64::from(self.r.fb) | u64::from(self.r.fbu) << 32)
    }
    fn cmd_list_base(&self) -> BusAddr {
        BusAddr(u64::from(self.r.clb) | u64::from(self.r.clbu) << 32)
    }
    fn set_tfd(&mut self, status: u8, error: u8) {
        self.r.tfd = u32::from(status) | u32::from(error) << 8;
    }
    fn raise(&mut self, bits: PortIrq) {
        self.r.is |= bits.raw();
    }
}

/// The HBA model.
#[derive(Debug)]
pub struct AhciModel {
    cfg: ModelConfig,
    cap: u32,
    ghc: u32,
    is: u32,
    pi: u32,
    cap2: u32,
    bohc: u32,
    bios_release_at: Option<Instant>,
    hr_at: Option<Instant>,
    hr_hangs: bool,
    presence: Presence,
    ports: Vec<PortState>,
    faults: Vec<FaultRule>,
    now: Instant,
    /// A FIS produced by code that has no `Bus` in hand (the signature
    /// path); written out by the next `tick`/`mmio_write`.
    post_fis: Option<(BusAddr, Vec<u8>)>,
    /// Counters.
    pub stats: Stats,
}

impl AhciModel {
    /// A model with `cfg`.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let n = usize::from(cfg.ports.clamp(1, 32));
        let pi = cfg.port_map.unwrap_or(u32::low_mask(n as u32));
        let mut m = Self {
            cap: 0,
            ghc: 0,
            is: 0,
            pi,
            cap2: 0,
            bohc: 0,
            bios_release_at: None,
            hr_at: None,
            hr_hangs: false,
            presence: Presence::new(regs::ABAR_SIZE),
            ports: Vec::new(),
            faults: Vec::new(),
            now: Instant::ZERO,
            post_fis: None,
            stats: Stats::default(),
            cfg,
        };
        m.cap = m.build_cap();
        m.cap2 = m.build_cap2();
        if m.cfg.sam {
            m.ghc = Ghc(0).with(Ghc::AE, 1).raw();
        }
        if m.cfg.boh && m.cfg.bios_owned {
            m.bohc = Bohc(0).with(Bohc::BOS, 1).raw();
        }
        for i in 0..n {
            let disk = m.cfg.disks.get(i).cloned().flatten();
            // HwInit: hot plug capable on every port.
            let cap_bits = PortCmd(0).with(PortCmd::HPCP, 1).raw();
            let mut p = PortState::new(disk, cap_bits);
            p.r.devslp = if m.cfg.devslp { 1 << 1 } else { 0 };
            m.ports.push(p);
        }
        let now = m.now;
        for i in 0..n {
            m.start_link(i, now);
        }
        m.assert_pata();
        m
    }

    /// The Marvell PATA port (if any): one interrupt pending, every enable
    /// set, whatever `GHC.HR` did to the AHCI ports.
    fn assert_pata(&mut self) {
        if let Some(p) = self
            .cfg
            .pata_port
            .and_then(|n| self.ports.get_mut(usize::from(n)))
        {
            p.r.is = PortIrq(0).with(PortIrq::DHRS, 1).raw();
            p.r.ie = u32::MAX;
        }
    }

    /// The Intel RST remap registers, if `offset` is one and remapping is
    /// configured.
    fn read_remap(&self, offset: usize) -> Option<u32> {
        use ahci::quirks::remap;
        let classes = self.cfg.remap?;
        match offset {
            remap::AHCI_VSCAP => Some(1),
            remap::AHCI_REMAP_CAP => Some(
                classes
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| **c != 0)
                    .fold(0, |m, (i, _)| m | 1 << i),
            ),
            o if (remap::dcc(0)..remap::dcc(remap::AHCI_MAX_REMAP)).contains(&o)
                && (o - remap::dcc(0)).is_multiple_of(0x80) =>
            {
                Some(classes[(o - remap::dcc(0)) / 0x80])
            }
            _ => None,
        }
    }

    fn build_cap(&self) -> u32 {
        let c = &self.cfg;
        let mut cap = Cap(0)
            .with(Cap::NP, u32::from(c.ports.clamp(1, 32)) - 1)
            .with(Cap::NCS, u32::from(c.slots.clamp(1, 32)) - 1)
            .with(Cap::ISS, 3)
            .with(Cap::S64A, u32::from(c.s64a))
            .with(Cap::SSS, u32::from(c.sss))
            .with(Cap::SNCQ, u32::from(c.ncq))
            .with(Cap::SCLO, u32::from(c.clo))
            .with(Cap::SSNTF, u32::from(c.sntf))
            .with(Cap::SALP, u32::from(c.alpm))
            .with(Cap::SAM, u32::from(c.sam))
            .with(Cap::SAL, 1);
        if c.partial_slumber {
            cap = cap.with(Cap::PSC, 1).with(Cap::SSC, 1);
        }
        cap.raw()
    }

    fn build_cap2(&self) -> u32 {
        let c = &self.cfg;
        let mut cap2 = Cap2(0).with(Cap2::BOH, u32::from(c.boh));
        if c.devslp {
            cap2 = cap2.with(Cap2::SDS, 1).with(Cap2::SADM, 1);
        }
        cap2.raw()
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Port `n`'s registers.
    #[must_use]
    pub fn port_regs(&self, n: u8) -> PortRegs {
        self.ports[usize::from(n)].r
    }
    /// The disk on port `n`.
    #[must_use]
    pub fn disk(&self, n: u8) -> Option<&Disk> {
        self.ports[usize::from(n)].disk.as_ref()
    }
    /// The disk on port `n`, mutable.
    pub fn disk_mut(&mut self, n: u8) -> Option<&mut Disk> {
        self.ports[usize::from(n)].disk.as_mut()
    }
    /// Is the HBA asserting its interrupt line (`GHC.IE` and a pending
    /// `IS` bit)?
    #[must_use]
    pub fn irq(&self) -> bool {
        Ghc(self.ghc).is_set(Ghc::IE) && self.is & self.pi != 0
    }
    /// `GHC`.
    #[must_use]
    pub fn ghc(&self) -> u32 {
        self.ghc
    }
    /// Commands in flight on port `n` (fetched, not completed).
    #[must_use]
    pub fn in_flight(&self, n: u8) -> usize {
        self.ports[usize::from(n)].pending.len()
    }

    // -----------------------------------------------------------------------
    // Fault injection
    // -----------------------------------------------------------------------

    /// Add a fault rule.
    pub fn inject(&mut self, rule: FaultRule) {
        self.faults.push(rule);
    }
    /// Pull the device off port `n`: link down, `SError.N`, `PxIS.PRCS`;
    /// commands in flight never complete.
    pub fn disconnect(&mut self, n: u8) {
        let p = &mut self.ports[usize::from(n)];
        p.disk = None;
        p.present = false;
        p.link = Link::Down;
        p.pending.clear();
        p.r.ssts = 0;
        p.r.serr |= SError::PHYRDY_CHG.raw() | (1 << 26);
        p.raise(PortIrq(0).with(PortIrq::PRCS, 1));
        p.r.tfd = 0x7f;
        self.latch_is(usize::from(n));
    }
    /// Plug `disk` into port `n`; the link comes up as after a COMRESET.
    pub fn connect(&mut self, n: u8, disk: DiskConfig) {
        let now = self.now;
        {
            let p = &mut self.ports[usize::from(n)];
            p.disk = Some(Disk::new(disk));
            p.present = true;
        }
        self.start_link(usize::from(n), now);
    }
    /// The device on port `n` never clears `BSY` after a reset.
    pub fn set_never_ready(&mut self, n: u8, never: bool) {
        self.ports[usize::from(n)].never_ready = never;
    }
    /// Extra time before the signature FIS after link-up on port `n`.
    pub fn set_spinup(&mut self, n: u8, d: Duration) {
        self.ports[usize::from(n)].spinup = d;
    }
    /// `GHC.HR` never clears.
    pub fn set_hba_reset_hangs(&mut self, hangs: bool) {
        self.hr_hangs = hangs;
    }
    /// The HBA falls off the bus: every register reads all ones and writes
    /// are ignored, from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Reorder NCQ completions.
    pub fn set_ncq_reverse(&mut self, reverse: bool) {
        self.cfg.ncq_reverse = reverse;
    }

    // -----------------------------------------------------------------------
    // Link and reset sequencing
    // -----------------------------------------------------------------------

    fn start_link(&mut self, n: usize, now: Instant) {
        let sss = self.cfg.sss;
        let latency = self.cfg.comreset_latency;
        let p = &mut self.ports[n];
        let sctl = SControl(p.r.sctl);
        if !p.present || sctl.get(SControl::DET) != 0 || (sss && !p.cmd().is_set(PortCmd::SUD)) {
            p.link = Link::Down;
            p.r.ssts = if p.present && sctl.get(SControl::DET) == SControl::DET_DISABLE {
                SStatus::DET_OFFLINE
            } else {
                0
            };
            return;
        }
        p.link = Link::Coming { at: now + latency };
        p.r.ssts = SStatus(0).with(SStatus::DET, SStatus::DET_PRESENT).raw();
        p.r.tfd = 0x7f;
    }

    fn link_tick(&mut self, n: usize, now: Instant) {
        let sig_latency = self.cfg.sig_latency;
        let p = &mut self.ports[n];
        match p.link {
            Link::Coming { at } if now >= at => {
                let spd = SControl(p.r.sctl).get(SControl::SPD);
                let spd = if spd == 0 { 3 } else { spd.min(3) };
                p.r.ssts = SStatus(0)
                    .with(SStatus::DET, SStatus::DET_ONLINE)
                    .with(SStatus::SPD, spd)
                    .with(SStatus::IPM, 1)
                    .raw();
                p.r.serr |= SError::PHYRDY_CHG.raw() | (1 << 26) | (1 << 18);
                p.raise(PortIrq(0).with(PortIrq::PRCS, 1));
                if let Some(d) = p.disk.as_mut() {
                    d.reset();
                }
                p.set_tfd(Status::BSY, 0);
                let sig_at = (!p.never_ready).then_some(now + sig_latency + p.spinup);
                p.link = Link::Up { sig_at };
                self.latch_is(n);
            }
            Link::Up { sig_at: Some(at) } if now >= at => {
                self.deliver_signature(n);
            }
            _ => {}
        }
    }

    /// The first D2H Register FIS after a reset: `PxTFD` and `PxSIG`
    /// update always (AHCI §5.3.2 P:RegFisUpdate), memory only with `FRE`.
    fn deliver_signature(&mut self, n: usize) {
        let p = &mut self.ports[n];
        p.link = Link::Up { sig_at: None };
        let mut tf = Taskfile::ZERO;
        tf.command = Status::DRDY | Status::DSC;
        tf.nsect = 1;
        tf.lbal = 1;
        let fis = D2hFis::encode(&tf, 0, true);
        p.r.sig = fis.signature();
        p.set_tfd(tf.command, 0);
        p.raise(PortIrq(0).with(PortIrq::DHRS, 1));
        let post = p.fre();
        let fb = p.fis_base();
        if post {
            self.post_fis = Some((fb.offset(rx_fis::D2H_REG as u64), fis.0.to_vec()));
        }
        self.latch_is(n);
    }

    fn hba_reset(&mut self, now: Instant) {
        self.ghc = if self.cfg.sam {
            Ghc(0).with(Ghc::AE, 1).raw()
        } else {
            0
        };
        self.is = 0;
        for p in &mut self.ports {
            let cap_bits = p.r.cmd & PortCmd::CAP_MASK;
            p.r = PortRegs {
                cmd: cap_bits,
                tfd: 0x7f,
                devslp: if self.cfg.devslp { 1 << 1 } else { 0 },
                ..PortRegs::default()
            };
            p.pending.clear();
            p.fetched = 0;
            p.halted = false;
            p.cr_at = None;
            p.fr_at = None;
            p.clo_at = None;
        }
        for i in 0..self.ports.len() {
            self.start_link(i, now);
        }
        self.assert_pata();
    }

    fn latch_is(&mut self, n: usize) {
        let p = &self.ports[n];
        if p.r.is & p.r.ie != 0 {
            self.is |= 1 << n;
        }
    }

    // -----------------------------------------------------------------------
    // Command processing
    // -----------------------------------------------------------------------

    /// Consume the rules matching this command, in order: delays add up
    /// until the first non-delay fault, which is taken and ends the scan.
    /// So `[Delay, TaskfileError]` both apply to one command, while
    /// `[Drop, Drop, Drop]` apply to three successive commands.
    fn take_faults(&mut self, port: u8, opcode: u8, tag: u8) -> (Duration, Option<Fault>) {
        let mut delay = Duration::ZERO;
        let mut i = 0;
        while i < self.faults.len() {
            let r = &self.faults[i];
            let matches = r.port == port
                && r.opcode.is_none_or(|o| o == opcode)
                && r.tag.is_none_or(|t| t == tag);
            if !matches {
                i += 1;
                continue;
            }
            let r = self.faults.remove(i);
            match r.fault {
                Fault::Delay(d) => delay += d,
                f => return (delay, Some(f)),
            }
        }
        (delay, None)
    }

    fn fetch(&mut self, n: usize, bus: &mut Bus, now: Instant) {
        let slots = u32::from(self.cfg.slots);
        let (ci, fetched, fre) = {
            let p = &self.ports[n];
            if !p.cmd().is_set(PortCmd::ST) || !p.cmd().is_set(PortCmd::CR) || p.halted {
                return;
            }
            (p.r.ci & u32::low_mask(slots), p.fetched, p.fre())
        };
        let mut todo = ci & !fetched;
        while todo != 0 {
            let slot = todo.trailing_zeros() as u8;
            todo &= !(1 << slot);
            // One non-NCQ command at a time: wait if one is in progress.
            let non_ncq_busy = self.ports[n].pending.iter().any(|q| !q.ncq);
            let base = self.ports[n]
                .cmd_list_base()
                .offset(u64::from(slot) * CMD_HDR_SIZE as u64);
            let mut hb = [0u8; CMD_HDR_SIZE];
            bus.read(base, &mut hb);
            let hdr = CmdHeader(hb).decode();
            let mut fb = [0u8; H2D_FIS_LEN];
            bus.read(hdr.ctba, &mut fb);
            let fis = H2dFis(fb);
            let tf = fis.decode();
            self.stats.fetched += 1;
            {
                let p = &mut self.ports[n];
                p.fetched |= 1 << slot;
                p.set_cmd(p.cmd().with(PortCmd::CCS, u32::from(slot)));
            }
            if !fis.is_valid() {
                // Not a Register H2D FIS: the HBA transmits garbage; the
                // device ignores it. Nothing completes.
                continue;
            }
            if !fis.is_command() {
                self.control_fis(n, slot, &tf, &hdr, now);
                continue;
            }
            if !fre {
                self.stats.st_without_fre += 1;
            }
            let ncq = Disk::is_ncq(&tf);
            if ncq {
                self.stats.ncq += 1;
                let p = &mut self.ports[n];
                if p.r.sact & (1 << slot) == 0 {
                    self.stats.ncq_without_sact += 1;
                }
                // The device accepts the queued command: BSY clears, CI
                // clears (AHCI §5.3.8 P:CleanCI for NCQ).
                p.r.ci &= !(1 << slot);
                p.set_tfd(Status::DRDY | Status::DSC, 0);
            } else if non_ncq_busy {
                self.stats.overlapping += 1;
                // Leave it un-fetched for the next tick.
                self.ports[n].fetched &= !(1 << slot);
                continue;
            }
            let (delay, fault) = self.take_faults(n as u8, tf.command, slot);
            let ready_at = now + self.cfg.cmd_latency + delay;
            self.ports[n].pending.push(Pending {
                slot,
                tf,
                hdr,
                ready_at,
                ncq,
                fault,
            });
            if !ncq {
                // Only one non-NCQ at a time; the rest wait.
                break;
            }
        }
    }

    /// A Register H2D FIS with the C bit clear: a Device Control write
    /// (software reset). `R` in the header means the HBA clears `PxCI`
    /// once the FIS is sent; `C` (clear busy) clears `BSY`/`DRQ`.
    fn control_fis(
        &mut self,
        n: usize,
        slot: u8,
        tf: &Taskfile,
        hdr: &CmdHeaderFields,
        now: Instant,
    ) {
        let sig_latency = self.cfg.sig_latency;
        let p = &mut self.ports[n];
        p.r.ci &= !(1 << slot);
        p.fetched &= !(1 << slot);
        if hdr.clear_busy {
            let st = (p.r.tfd as u8) & !(Status::BSY | Status::DRQ);
            p.set_tfd(st, p.r.tfd.to_le_bytes()[1]);
        }
        if tf.ctl & ahci::wire::taskfile::control::SRST != 0 {
            if let Some(d) = p.disk.as_mut() {
                d.reset();
            }
            p.pending.clear();
            p.halted = false;
            p.set_tfd(Status::BSY, 0);
        } else if p.present && matches!(p.link, Link::Up { .. }) && !p.never_ready {
            // SRST released: the device sends its signature.
            p.link = Link::Up {
                sig_at: Some(now + sig_latency),
            };
        }
    }

    fn complete(&mut self, n: usize, bus: &mut Bus, now: Instant) {
        let due: Vec<usize> = self.ports[n]
            .pending
            .iter()
            .enumerate()
            .filter(|(_, q)| q.ready_at <= now)
            .map(|(i, _)| i)
            .collect();
        if due.is_empty() {
            return;
        }
        let mut items: Vec<Pending> = Vec::new();
        for &i in due.iter().rev() {
            items.push(self.ports[n].pending.remove(i));
        }
        // `items` is now in reverse order; restore ascending unless the
        // model is asked to complete out of order.
        if !self.cfg.ncq_reverse {
            items.reverse();
        }
        let mut sdb_done = 0u32;
        let mut sdb_status: Option<(u8, u8)> = None;
        for q in items {
            if self.ports[n].halted {
                // An earlier item in this batch halted the engine; the rest
                // stay in flight (and are dropped when ST is cleared).
                self.ports[n].pending.push(q);
                continue;
            }
            self.stats.completed += 1;
            match q.fault {
                Some(Fault::Drop) => {
                    // Stays "fetched" so it is never re-fetched; PxCI (or
                    // PxSACT) keeps the bit until the engine is stopped.
                    continue;
                }
                Some(Fault::InterfaceError) => {
                    let p = &mut self.ports[n];
                    p.r.serr |= (1 << 21) | (1 << 22); // CRC, handshake
                    p.raise(PortIrq(0).with(PortIrq::IFS, 1));
                    p.halted = true;
                    self.latch_is(n);
                    continue;
                }
                Some(Fault::HostBusError) => {
                    let p = &mut self.ports[n];
                    p.raise(PortIrq(0).with(PortIrq::HBFS, 1));
                    p.halted = true;
                    self.latch_is(n);
                    continue;
                }
                _ => {}
            }
            // Data out: gather the PRDT.
            let xfer = self.ports[n].disk.as_ref().and_then(|d| d.xfer(&q.tf));
            let out = match xfer {
                Some(Xfer::Out(len)) => prdt_read(bus, &q.hdr, len),
                _ => Vec::new(),
            };
            let outcome = match q.fault {
                Some(Fault::TaskfileError { status, error }) => {
                    let mut tf = q.tf;
                    tf.command = status;
                    tf.feature = error;
                    if let Some(d) = self.ports[n].disk.as_mut() {
                        d.executed.push(q.tf);
                        if q.ncq {
                            d.set_ncq_error(q.slot, tf);
                        }
                    }
                    Outcome {
                        tf,
                        data: Vec::new(),
                        pio_in: false,
                    }
                }
                _ => match self.ports[n].disk.as_mut() {
                    Some(d) => {
                        let o = d.execute(&q.tf, &out);
                        if q.ncq && o.is_error() {
                            d.set_ncq_error(q.slot, o.tf);
                        }
                        o
                    }
                    None => {
                        // No device: nothing ever answers.
                        continue;
                    }
                },
            };
            // Data in: scatter into the PRDT.
            let transferred = if outcome.data.is_empty() {
                if let Some(Xfer::Out(len)) = xfer {
                    out.len().min(len) as u32
                } else {
                    0
                }
            } else {
                prdt_write(bus, &q.hdr, &outcome.data)
            };
            // PRDBC
            let hdr_addr = self.ports[n]
                .cmd_list_base()
                .offset(u64::from(q.slot) * CMD_HDR_SIZE as u64 + CmdHeader::PRDBC_OFFSET as u64);
            bus.write_u32_le(hdr_addr, transferred);

            let status = outcome.tf.command;
            let error = outcome.tf.feature;
            let p = &mut self.ports[n];
            p.fetched &= !(1 << q.slot);
            if q.ncq {
                if outcome.is_error() {
                    // SDB FIS with ERR; SActive untouched for the failed tag;
                    // engine halts (AHCI §5.3.12 ERR:FatalTaskfile).
                    let fis = SdbFis::encode(status, error, 0, true, false);
                    if p.fre() {
                        bus.write(p.fis_base().offset(rx_fis::SDB as u64), &fis.0);
                    }
                    self.stats.sdb_fises += 1;
                    p.set_tfd(status, error);
                    p.raise(PortIrq(0).with(PortIrq::SDBS, 1).with(PortIrq::TFES, 1));
                    p.halted = true;
                    self.latch_is(n);
                } else {
                    sdb_done |= 1 << q.slot;
                    sdb_status = Some((status, error));
                }
            } else if outcome.is_error() {
                let fis = D2hFis::encode(&outcome.tf, 0, true);
                if p.fre() {
                    bus.write(p.fis_base().offset(rx_fis::D2H_REG as u64), &fis.0);
                }
                p.set_tfd(status, error);
                p.raise(PortIrq(0).with(PortIrq::DHRS, 1).with(PortIrq::TFES, 1));
                // PxCI stays set; the engine halts.
                p.halted = true;
                self.latch_is(n);
            } else if outcome.pio_in {
                let fis = PioSetupFis::encode(&q.tf, true, status, transferred as u16);
                if p.fre() {
                    bus.write(p.fis_base().offset(rx_fis::PIO_SETUP as u64), &fis.0);
                }
                p.set_tfd(status, error);
                p.r.ci &= !(1 << q.slot);
                p.raise(PortIrq(0).with(PortIrq::PSS, 1));
                self.latch_is(n);
            } else {
                let fis = D2hFis::encode(&outcome.tf, 0, true);
                if p.fre() {
                    bus.write(p.fis_base().offset(rx_fis::D2H_REG as u64), &fis.0);
                }
                p.set_tfd(status, error);
                p.r.ci &= !(1 << q.slot);
                p.raise(PortIrq(0).with(PortIrq::DHRS, 1));
                self.latch_is(n);
            }
        }
        if sdb_done != 0 {
            let (status, error) = sdb_status.unwrap_or((Status::DRDY | Status::DSC, 0));
            let p = &mut self.ports[n];
            let fis = SdbFis::encode(status, error, sdb_done, true, false);
            if p.fre() {
                bus.write(p.fis_base().offset(rx_fis::SDB as u64), &fis.0);
            }
            self.stats.sdb_fises += 1;
            p.r.sact &= !sdb_done;
            p.set_tfd(status, error);
            p.raise(PortIrq(0).with(PortIrq::SDBS, 1));
            self.latch_is(n);
        }
    }

    fn engine_tick(&mut self, n: usize, now: Instant) {
        let p = &mut self.ports[n];
        if let Some((at, target)) = p.cr_at
            && now >= at
        {
            p.cr_at = None;
            p.set_cmd(p.cmd().with(PortCmd::CR, u32::from(target)));
            if !target {
                // AHCI §3.3.14: clearing ST clears PxCI (and PxSACT).
                p.r.ci = 0;
                p.r.sact = 0;
                p.pending.clear();
                p.fetched = 0;
                p.halted = false;
                p.set_cmd(p.cmd().with(PortCmd::CCS, 0));
            }
        }
        if let Some((at, target)) = p.fr_at
            && now >= at
        {
            p.fr_at = None;
            p.set_cmd(p.cmd().with(PortCmd::FR, u32::from(target)));
        }
        if let Some(at) = p.clo_at
            && now >= at
        {
            p.clo_at = None;
            let st = (p.r.tfd as u8) & !(Status::BSY | Status::DRQ);
            p.set_tfd(st, p.r.tfd.to_le_bytes()[1]);
            p.set_cmd(p.cmd().without(PortCmd::CLO));
        }
    }

    fn next_event(&self) -> Option<Instant> {
        let mut next: Option<Instant> = None;
        let mut consider = |t: Option<Instant>| {
            if let Some(t) = t {
                next = Some(next.map_or(t, |n| n.min(t)));
            }
        };
        consider(self.hr_at);
        consider(self.bios_release_at);
        for p in &self.ports {
            consider(p.cr_at.map(|(t, _)| t));
            consider(p.fr_at.map(|(t, _)| t));
            consider(p.clo_at);
            match p.link {
                Link::Coming { at } => consider(Some(at)),
                Link::Up { sig_at } => consider(sig_at),
                Link::Down => {}
            }
            for q in &p.pending {
                consider(Some(q.ready_at));
            }
            // Commands waiting to be fetched (ST set, CI bits unfetched).
            if p.cmd().is_set(PortCmd::ST)
                && p.cmd().is_set(PortCmd::CR)
                && !p.halted
                && p.r.ci & !p.fetched != 0
            {
                consider(Some(self.now));
            }
        }
        next
    }

    // -----------------------------------------------------------------------
    // Register access
    // -----------------------------------------------------------------------

    fn read_host(&self, off: usize) -> u32 {
        match off {
            off::CAP => self.cap,
            off::GHC => self.ghc,
            off::IS => self.is,
            off::PI => self.pi,
            off::VS => self.cfg.version,
            off::CAP2 => self.cap2,
            off::BOHC if self.cfg.boh => self.bohc,
            _ => 0,
        }
    }

    fn write_host(&mut self, off: usize, v: u32, now: Instant) {
        match off {
            off::CAP => {
                // HwInit SSS/MPS are writable; the rest is read-only.
                let hw = Cap(0).with(Cap::SSS, 1).with(Cap::SMPS, 1).raw();
                self.cap = (self.cap & !hw) | (v & hw);
            }
            off::GHC => {
                let new = Ghc(v);
                let mut ghc = Ghc(self.ghc);
                ghc = ghc.with(Ghc::IE, new.get(Ghc::IE));
                if self.cfg.sam {
                    ghc = ghc.with(Ghc::AE, 1);
                } else {
                    ghc = ghc.with(Ghc::AE, new.get(Ghc::AE));
                }
                if new.is_set(Ghc::HR) && !ghc.is_set(Ghc::HR) {
                    ghc = ghc.with(Ghc::HR, 1);
                    self.hr_at = (!self.hr_hangs).then_some(now + self.cfg.reset_latency);
                }
                self.ghc = ghc.raw();
            }
            off::IS => self.is &= !v, // RW1C
            off::PI => self.pi = v,   // write-once in hardware; accepted here
            off::CAP2 => {}
            off::BOHC if self.cfg.boh => {
                let w = Bohc(v);
                let mut b = Bohc(self.bohc);
                b = b.with(Bohc::SOOE, w.get(Bohc::SOOE));
                if w.is_set(Bohc::OOC) {
                    b = b.without(Bohc::OOC);
                }
                if w.is_set(Bohc::OOS) && !b.is_set(Bohc::OOS) {
                    b = b.with(Bohc::OOS, 1);
                    if b.is_set(Bohc::BOS) {
                        if self.cfg.bios_busy {
                            b = b.with(Bohc::BB, 1);
                        }
                        self.bios_release_at = Some(now + self.cfg.bios_release_latency);
                    }
                }
                self.bohc = b.raw();
            }
            _ => self.stats.bad_writes += 1,
        }
    }

    fn read_port(&self, n: usize, off: usize) -> u32 {
        let r = &self.ports[n].r;
        match off {
            off::CLB => r.clb,
            off::CLBU => r.clbu,
            off::FB => r.fb,
            off::FBU => r.fbu,
            off::PIS => r.is,
            off::PIE => r.ie,
            off::CMD => r.cmd,
            off::TFD => r.tfd,
            off::SIG => r.sig,
            off::SSTS => r.ssts,
            off::SCTL => r.sctl,
            off::SERR => r.serr,
            off::SACT => r.sact,
            off::CI => r.ci,
            off::SNTF => r.sntf,
            off::FBS => r.fbs,
            off::DEVSLP => r.devslp,
            _ => 0,
        }
    }

    fn write_port(&mut self, n: usize, off: usize, v: u32, now: Instant) {
        let engine = self.cfg.engine_latency;
        let clo_latency = self.cfg.clo_latency;
        let has_clo = self.cfg.clo;
        let s64a = self.cfg.s64a;
        let p = &mut self.ports[n];
        match off {
            off::CLB => p.r.clb = v & !0x3ff,
            off::CLBU => p.r.clbu = if s64a { v } else { 0 },
            off::FB => p.r.fb = v & !0xff,
            off::FBU => p.r.fbu = if s64a { v } else { 0 },
            off::PIS => {
                p.r.is &= !v;
            }
            off::PIE => p.r.ie = v,
            off::CMD => {
                let old = p.cmd();
                let new = PortCmd(v);
                // Read-only: CR, FR, CCS, MPSS, CPS and the HwInit caps.
                let ro = PortCmd(0)
                    .with(PortCmd::CR, 1)
                    .with(PortCmd::FR, 1)
                    .with(PortCmd::CCS, 0x1f)
                    .with(PortCmd::MPSS, 1)
                    .with(PortCmd::CPS, 1)
                    .raw()
                    | PortCmd::CAP_MASK;
                let mut merged = PortCmd((old.raw() & ro) | (v & !ro));
                if new.is_set(PortCmd::ST) != old.is_set(PortCmd::ST) {
                    if new.is_set(PortCmd::ST) && !old.is_set(PortCmd::FRE) {
                        self.stats.st_without_fre += 1;
                    }
                    p.cr_at = Some((now + engine, new.is_set(PortCmd::ST)));
                }
                if new.is_set(PortCmd::FRE) != old.is_set(PortCmd::FRE) {
                    p.fr_at = Some((now + engine, new.is_set(PortCmd::FRE)));
                }
                if new.is_set(PortCmd::CLO) && !old.is_set(PortCmd::CLO) {
                    if has_clo {
                        p.clo_at = Some(now + clo_latency);
                    } else {
                        merged = merged.without(PortCmd::CLO);
                    }
                }
                // ICC: writes of 1/2/6/8 request a transition; the field
                // reads back 0 once done (immediately here).
                merged = merged.without(PortCmd::ICC);
                let sud_rose = new.is_set(PortCmd::SUD) && !old.is_set(PortCmd::SUD);
                p.set_cmd(merged);
                if sud_rose {
                    self.start_link(n, now);
                }
            }
            off::SCTL => {
                let old = SControl(p.r.sctl);
                let new = SControl(v);
                p.r.sctl = v & 0x0fff;
                let od = old.get(SControl::DET);
                let nd = new.get(SControl::DET);
                if nd == SControl::DET_COMRESET && od != nd {
                    // COMRESET asserted: link held down.
                    p.link = Link::Down;
                    p.pending.clear();
                    p.r.ssts = if p.present { SStatus::DET_PRESENT } else { 0 };
                    p.r.tfd = 0x7f;
                } else if nd == SControl::DET_NONE && od != nd {
                    self.start_link(n, now);
                } else if nd == SControl::DET_DISABLE {
                    p.link = Link::Down;
                    p.r.ssts = SStatus::DET_OFFLINE;
                }
            }
            off::SERR => p.r.serr &= !v,
            off::SACT => p.r.sact |= v,
            off::CI => p.r.ci |= v,
            off::SNTF => p.r.sntf &= !v,
            off::FBS => p.r.fbs = v & 0x3,
            off::DEVSLP => {
                // DSP is read-only.
                p.r.devslp = (v & !(1 << 1)) | (p.r.devslp & (1 << 1));
            }
            // PxTFD, PxSIG, PxSSTS are read-only, like every other offset.
            _ => self.stats.bad_writes += 1,
        }
    }
}

impl AhciModel {
    /// Write out a FIS the signature path produced without a `Bus`.
    fn flush_post(&mut self, bus: &mut Bus) {
        if let Some((addr, bytes)) = self.post_fis.take() {
            bus.write(addr, &bytes);
        }
    }
}

impl Device for AhciModel {
    fn mmio_read(&mut self, _cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        if width != Width::W32 {
            self.stats.bad_width += 1;
            return 0;
        }
        let v = if let Some(v) = self.read_remap(offset) {
            v
        } else if offset < regs::PORT_BASE {
            self.read_host(offset)
        } else {
            let n = (offset - regs::PORT_BASE) / regs::PORT_STRIDE;
            let off = offset - n * regs::PORT_STRIDE;
            if n < self.ports.len() {
                self.read_port(n, off)
            } else {
                0
            }
        };
        u64::from(v)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        if width != Width::W32 {
            self.stats.bad_width += 1;
            return;
        }
        let now = self.now;
        let v = value as u32;
        if offset < regs::PORT_BASE {
            self.write_host(offset, v, now);
        } else {
            let n = (offset - regs::PORT_BASE) / regs::PORT_STRIDE;
            let off = offset - n * regs::PORT_STRIDE;
            if n < self.ports.len() {
                self.write_port(n, off, v, now);
                // A PxCI/PxSACT write is a doorbell: look at the command
                // list now rather than at the next scheduled tick.
                self.engine_tick(n, now);
                self.fetch(n, cx, now);
            }
        }
        self.flush_post(cx);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        self.now = now;
        if !self.presence.is_present() {
            return None;
        }
        if let Some(at) = self.hr_at
            && now >= at
        {
            self.hr_at = None;
            self.hba_reset(now);
        }
        if let Some(at) = self.bios_release_at
            && now >= at
        {
            self.bios_release_at = None;
            let b = Bohc(self.bohc)
                .without(Bohc::BOS)
                .without(Bohc::BB)
                .with(Bohc::OOC, 1);
            self.bohc = b.raw();
        }
        for n in 0..self.ports.len() {
            self.engine_tick(n, now);
            self.link_tick(n, now);
            self.flush_post(cx);
            self.fetch(n, cx, now);
            self.complete(n, cx, now);
        }
        self.next_event()
    }

    fn irq_asserted(&self) -> bool {
        self.irq()
    }
}

/// Walk the PRDT and gather up to `len` bytes.
fn prdt_read(bus: &Bus, hdr: &CmdHeaderFields, len: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(len);
    let mut addr = hdr.ctba.offset(CMD_TBL_PRDT as u64);
    for _ in 0..hdr.prdtl {
        if out.len() >= len {
            break;
        }
        let mut e = [0u8; PRDT_ENTRY_SIZE];
        bus.read(addr, &mut e);
        let e = PrdtEntry(e);
        let n = (e.byte_count() as usize).min(len - out.len());
        let mut chunk = vec![0u8; n];
        bus.read(e.addr(), &mut chunk);
        out.extend_from_slice(&chunk);
        addr = addr.offset(PRDT_ENTRY_SIZE as u64);
    }
    out
}

/// Walk the PRDT and scatter `data`; returns the bytes written.
fn prdt_write(bus: &mut Bus, hdr: &CmdHeaderFields, data: &[u8]) -> u32 {
    let mut done = 0usize;
    let mut addr = hdr.ctba.offset(CMD_TBL_PRDT as u64);
    for _ in 0..hdr.prdtl {
        if done >= data.len() {
            break;
        }
        let mut e = [0u8; PRDT_ENTRY_SIZE];
        bus.read(addr, &mut e);
        let e = PrdtEntry(e);
        let n = (e.byte_count() as usize).min(data.len() - done);
        bus.write(e.addr(), &data[done..done + n]);
        done += n;
        addr = addr.offset(PRDT_ENTRY_SIZE as u64);
    }
    done as u32
}

#[cfg(test)]
mod tests {
    use super::*;
    use ahci::regs::port_base;
    use hw::Mmio;
    use sim::Sim;

    #[test]
    fn registers_and_reset() {
        let sim = Sim::new(AhciModel::new(ModelConfig::default()), sim::DMA_BASE);
        let m = sim.mmio();
        let cap = Cap(m.read32(0));
        assert_eq!(cap.nr_ports(), 6);
        assert_eq!(cap.nr_cmd_slots(), 32);
        assert!(cap.is_set(Cap::SNCQ) && cap.is_set(Cap::S64A));
        assert_eq!(m.read32(0x0c), 0x3f);
        assert_eq!(m.read32(0x10), 0x0001_0300);
        // AE and HR
        m.write32(0x04, 1 << 31);
        assert_eq!(m.read32(0x04), 1 << 31);
        m.write32(0x04, (1 << 31) | 1);
        assert_eq!(m.read32(0x04) & 1, 1);
        sim.advance(Duration::from_millis(2));
        assert_eq!(m.read32(0x04) & 1, 0, "HR self-clears");
        // The link on port 0 comes up by itself and the signature lands.
        sim.advance(Duration::from_millis(20));
        let p0 = port_base(0);
        assert!(SStatus(m.read32(p0 + 0x28)).is_online());
        assert_eq!(m.read32(p0 + 0x24), 0x0000_0101);
        assert_eq!(m.read32(p0 + 0x20) & 0xff, 0x50);
        // port 1 is empty
        assert_eq!(m.read32(port_base(1) + 0x28), 0);
        // PxSERR RW1C
        let serr = m.read32(p0 + 0x30);
        assert!(serr & (1 << 16) != 0);
        m.write32(p0 + 0x30, serr);
        assert_eq!(m.read32(p0 + 0x30), 0);
        // CI write ORs
        m.write32(p0 + 0x38, 0x5);
        m.write32(p0 + 0x38, 0x8);
        assert_eq!(m.read32(p0 + 0x38), 0xd);
    }
}
