//! The control path: configuration, attach, the probe-time setup Linux
//! does (`intel_spi_init`, `intel_spi_pci_set_writeable`) and the
//! firmware's layout (`intel_spi_read_desc`, `intel_spi_fill_partition`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::for_pci`], [`Config::platform`] | `intel_spi_pci_ids[]`, `spi-intel-platform` + `lpc_ich` |
//! | [`Controller::new`] | `intel_spi_init`'s reads: lock status, `LVSCC`/`UVSCC`, the locked `OPMENU` |
//! | [`Controller::init_pci`] | `intel_spi_set_writeable` → `intel_spi_pci_set_writeable` (`BCR.WPD`) |
//! | [`Controller::init`] | `intel_spi_init`'s writes: `#SMI` off for both sequencers |
//! | [`Controller::probe_layout`] | `intel_spi_read_desc` + `intel_spi_fill_partition` (+ the `FREG`/`PR`/`FRACC` reads of `intel_spi_dump_regs`) |
//! | [`Controller::probe_flash`] | the spi-nor core's `spi_nor_scan` through this controller: RDID, SFDP, read and erase selection |
//! | [`Controller::exec`], [`Controller::supports`] | `intel_spi_exec_mem_op`, `intel_spi_supports_mem_op` |
//! | [`Controller::read`], [`Controller::write`], [`Controller::erase`] | `spi_nor_read`/`spi_nor_write`/`spi_nor_erase` over `intel_spi_read`/`_write`/`_erase` |

use hw::time::{ms, s, us};
use hw::{Bound, Diag, Mmio, PciConfig, PciKey, lifecycle, log};
use spi_nor::{EraseType, Params, ReadCmd};

use crate::error::{Error, Result, Unsupported};
use crate::quirks::{self, Kind, Layout};
use crate::regs::{
    self, BCR, BCR_WPD, FRACC, FREG, Fracc, HSFSTS_CTL, HsfstsCtl, LVSCC, OPMENU0, OPMENU1, PR_MAX,
    Pr, SsfstsCtl, UVSCC, Vscc,
};
use crate::wire::{self, Access, Descriptor, Partition, ProtectedRange, Region};

/// Every bounded wait the driver performs, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// A sequencer cycle (`INTEL_SPI_TIMEOUT`: 5 s). Linux spins
    /// (`readl_poll_timeout(.., 0, ..)`); the poll here is a latency
    /// bound: a 64-byte read cycle at 50 MHz takes about 12 µs.
    pub cycle: Bound,
    /// The flash's `WIP` after a program or erase
    /// (`spi_nor_wait_till_ready`: `DEFAULT_READY_WAIT_JIFFIES`, 40 s).
    pub ready: Bound,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        cycle: Bound::new(ms(5000), us(10)),
        ready: Bound::new(s(40), us(100)),
    };
}

/// Caller-supplied configuration: the generation and Linux's module
/// parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The register layout generation.
    pub kind: Kind,
    /// `writeable` (module parameter, default off): try to lift the BIOS
    /// write protection and allow writes and erases at all.
    pub writeable: bool,
    /// `ignore_protection_status` (default off): allow writes even when a
    /// protected range lies in a region.
    pub ignore_protection_status: bool,
    /// `MTD_SPI_NOR_USE_4K_SECTORS` (Kconfig, default on): erase in 4 KiB
    /// sectors when the flash has them.
    pub use_4k_sectors: bool,
    /// The wait bounds.
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults for a generation (read-only, 4 KiB sectors).
    #[must_use]
    pub const fn platform(kind: Kind) -> Self {
        Self {
            kind,
            writeable: false,
            ignore_protection_status: false,
            use_4k_sectors: true,
            timeouts: Timeouts::LINUX,
        }
    }

    /// Linux's configuration for the PCI function `key`
    /// (`intel_spi_pci_ids[]`); `None` if `spi-intel-pci` does not bind it.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        quirks::board_for(key).map(Self::platform)
    }

    /// With writes allowed (`spi_intel.writeable=1`).
    #[must_use]
    pub const fn writeable(self) -> Self {
        Self {
            writeable: true,
            ..self
        }
    }
}

/// Where the controller is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached: read, nothing written.
    New,
    /// `#SMI` generation off: cycles may run.
    Configured,
    /// The descriptor and the flash are known: reads, writes and erases.
    Ready,
}

hw::staged! {
    State {
        New => Attached,
        Configured => Configured,
        Ready => Running,
    }
}

/// What the flash said about itself and what was chosen for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Flash {
    /// The JEDEC ID (RDID): manufacturer, type, capacity.
    pub id: [u8; 3],
    /// SFDP's parameters, with the erase types the controller cannot
    /// issue masked out.
    pub params: Params,
    /// The erase used for whole-flash-uniform erases
    /// (`spi_nor_select_uniform_erase`), if the flash is uniform.
    pub erase: Option<EraseType>,
    /// The read command (`spi_nor_select_read`) the spi-nor core would
    /// issue; the hardware sequencer reads with its own.
    pub read: ReadCmd,
}

/// What attach and the probes discovered at run time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// `HSFSTS_CTL.FLOCKDN`: the firmware locked the configuration.
    pub locked: bool,
    /// Register commands use the software sequencer.
    pub swseq_reg: bool,
    /// Erases use the software sequencer (no erase opcode in
    /// `LVSCC`/`UVSCC`).
    pub swseq_erase: bool,
    /// The 64 KiB erase cycle is usable.
    pub erase_64k: bool,
    /// The opcodes the firmware locked into `OPMENU` (zero when unlocked
    /// or unreadable).
    pub opcodes: [u8; 8],
    /// `ispi->bios_locked`: the BIOS write protection is still on.
    pub bios_locked: bool,
    /// `LVSCC`.
    pub lvscc: Vscc,
    /// `UVSCC`.
    pub uvscc: Vscc,
    /// The flash descriptor ([`Controller::probe_layout`]).
    pub descriptor: Option<Descriptor>,
    /// Regions, permissions, protected ranges.
    pub layout: Option<wire::Layout>,
    /// Linux's "BIOS" partition and its write protection.
    pub partition: Option<Partition>,
    /// The flash ([`Controller::probe_flash`]).
    pub flash: Option<Flash>,
}

/// One Intel SPI flash controller: its registers, configuration, what it
/// discovered, and the pending atomic prefix opcode. Exclusive: every
/// method takes `&mut self` (Linux's `spi_controller` bus lock).
#[derive(Debug)]
pub struct Controller<M> {
    pub(crate) regs: M,
    pub(crate) cfg: Config,
    pub(crate) layout: Layout,
    pub(crate) detected: Detected,
    /// `ispi->atomic_preopcode`: a WREN to send as the next software
    /// cycle's prefix.
    pub(crate) atomic_preop: Option<u8>,
    pub(crate) state: State,
}

/// `LVSCC` and `UVSCC` → (`swseq_erase`, `erase_64k`), `intel_spi_init`:
/// without an erase opcode in both, erases need the software sequencer;
/// on Broxton the 64 KiB cycle also needs its opcode in both.
#[must_use]
pub fn erase_mode(kind: Kind, lvscc: Vscc, uvscc: Vscc) -> (bool, bool) {
    let swseq_erase = lvscc.get(Vscc::ERASE_OPCODE) == 0 || uvscc.get(Vscc::ERASE_OPCODE) == 0;
    let mut erase_64k = kind.layout().erase_64k;
    if kind == Kind::Bxt
        && !swseq_erase
        && (lvscc.get(Vscc::ERASE_64K_OPCODE) == 0 || uvscc.get(Vscc::ERASE_64K_OPCODE) == 0)
    {
        erase_64k = false;
    }
    (swseq_erase, erase_64k)
}

impl<M: Mmio> Controller<M> {
    /// Attach: read the lock status, `LVSCC`/`UVSCC` and (when locked) the
    /// firmware's opcode menu, and decide which sequencer does what
    /// (`intel_spi_init` without its writes). Writes nothing.
    // linux: intel_spi_init()
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        let layout = cfg.kind.layout();
        let hsfsts = regs.read(HSFSTS_CTL);
        if hsfsts.0 == u32::MAX {
            return Err(Error::Gone);
        }
        let lvscc = regs.read(LVSCC);
        let uvscc = regs.read(UVSCC);
        let (swseq_erase, erase_64k) = erase_mode(cfg.kind, lvscc, uvscc);
        if layout.sregs.is_none() && (layout.swseq_reg || swseq_erase) {
            return Err(Unsupported::SwSequencerRequired.into());
        }
        let locked = hsfsts.is_set(HsfstsCtl::FLOCKDN);
        let opcodes = match layout.sregs {
            Some(s) if locked => {
                wire::cycle::opmenu(regs.read32(s + OPMENU0), regs.read32(s + OPMENU1))
            }
            _ => [0; 8],
        };
        Ok(Self {
            regs,
            cfg,
            layout,
            detected: Detected {
                locked,
                swseq_reg: layout.swseq_reg,
                swseq_erase,
                erase_64k,
                opcodes,
                bios_locked: true,
                lvscc,
                uvscc,
                descriptor: None,
                layout: None,
                partition: None,
                flash: None,
            },
            atomic_preop: None,
            state: State::New,
        })
    }

    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The generation's layout.
    #[inline]
    pub const fn layout(&self) -> &Layout {
        &self.layout
    }
    /// What attach and the probes found.
    #[inline]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The lifecycle state.
    #[inline]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The register handle.
    #[inline]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// Give the register handle back.
    pub fn into_mmio(self) -> M {
        self.regs
    }

    /// `intel_spi_pci_set_writeable`, when [`Config::writeable`] asks for
    /// it: set `BCR.WPD` in the function's configuration space and read it
    /// back (firmware with `BLE` set refuses it). Returns whether the BIOS
    /// is writable; a refusal is logged and leaves it locked.
    // linux: intel_spi_init() -> intel_spi_set_writeable() -> intel_spi_pci_set_writeable()
    pub fn init_pci<H: Diag + ?Sized, C: PciConfig + ?Sized>(&mut self, hal: &H, pci: &C) -> bool {
        if !self.cfg.writeable {
            return false;
        }
        let mut bcr = pci.read32(BCR);
        if bcr & BCR_WPD == 0 {
            pci.write32(BCR, bcr | BCR_WPD);
            bcr = pci.read32(BCR);
        }
        let ok = bcr != u32::MAX && bcr & BCR_WPD != 0;
        self.detected.bios_locked = !ok;
        if !ok {
            log!(hal, Warn, "can't disable chip write protection");
        }
        ok
    }

    /// The writes of `intel_spi_init`: `#SMI` generation off for the
    /// hardware sequencer, and for the software sequencer when register
    /// commands use it. Re-reads the lock status after.
    // linux: intel_spi_init()
    pub fn init<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let v = self.hsfsts()?;
        self.regs.write(HSFSTS_CTL, v.without(HsfstsCtl::FSMIE));
        if self.detected.swseq_reg
            && let Some(s) = self.layout.sregs
        {
            let r = hw::Reg::<SsfstsCtl>::new(s);
            let v = self.regs.read(r);
            if v.0 == u32::MAX {
                return Err(Error::Gone);
            }
            self.regs.write(r, v.without(SsfstsCtl::FSMIE));
        }
        self.detected.locked = self.hsfsts()?.is_set(HsfstsCtl::FLOCKDN);
        lifecycle::enter(hal, &mut self.state, State::Configured);
        Ok(())
    }

    /// `HSFSTS_CTL`, or `Gone` when it reads all ones.
    pub(crate) fn hsfsts(&self) -> Result<HsfstsCtl> {
        let v = self.regs.read(HSFSTS_CTL);
        if v.0 == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }

    /// Read the firmware's regions, access permissions and protected
    /// ranges (registers only).
    pub fn read_layout(&self) -> wire::Layout {
        let mut regions = [Region { base: 0, limit: 0 }; regs::FREG_MAX];
        for (i, r) in regions.iter_mut().enumerate().take(self.layout.nregions) {
            *r = Region::decode(self.regs.read(FREG.at(i, 4)));
        }
        let mut prs = [ProtectedRange::decode(Pr(0)); PR_MAX];
        for (i, p) in prs.iter_mut().enumerate().take(self.layout.pr_num) {
            *p = ProtectedRange::decode(
                self.regs
                    .read(hw::Reg::<Pr>::new(self.layout.pregs + 4 * i)),
            );
        }
        let fracc: Fracc = self.regs.read(FRACC);
        wire::Layout {
            regions,
            nregions: self.layout.nregions,
            prs,
            pr_num: self.layout.pr_num,
            access: Access::decode(fracc),
        }
    }

    /// `intel_spi_read_desc` + `intel_spi_fill_partition`: read the
    /// descriptor's signature and map at flash 0x10 and its component
    /// section, the regions and protected ranges, and decide Linux's
    /// "BIOS" partition and whether it is writable.
    // linux: intel_spi_populate_chip(), intel_spi_read_desc(), intel_spi_fill_partition()
    pub async fn probe_layout<H: hw::Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<Partition> {
        let layout = self.read_layout();
        let mut b = [0u8; 8];
        self.read_cycles(hal, regs::FLVALSIG_ADDR, &mut b).await?;
        let flvalsig = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let flmap0 = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        if let Err(e) = Descriptor::check_signature(flvalsig) {
            log!(hal, Warn, "descriptor signature not valid");
            return Err(Unsupported::Descriptor(e).into());
        }
        let mut c = [0u8; 4];
        self.read_cycles(hal, Descriptor::fcba(flmap0), &mut c)
            .await?;
        let desc =
            Descriptor::decode(flmap0, u32::from_le_bytes(c)).map_err(Unsupported::Descriptor)?;
        let part = wire::desc::partition(
            &layout,
            desc.chip0_size,
            self.cfg.writeable,
            self.cfg.ignore_protection_status,
        );
        self.detected.descriptor = Some(desc);
        self.detected.layout = Some(layout);
        self.detected.partition = Some(part);
        Ok(part)
    }

    /// Bytes behind the controller once the descriptor is known: the
    /// first component's size per component (a second component is
    /// assumed to be the same part).
    #[must_use]
    pub fn flash_size(&self) -> Option<u64> {
        let d = self.detected.descriptor?;
        Some(d.chip0_size * u64::from(d.components))
    }

    /// May `len` bytes at `addr` be written or erased? Inside the first
    /// component only within Linux's partition, and only when it is not
    /// read-only; the second component (Linux's "BIOS1") when writes are
    /// on at all ([`Config::writeable`]).
    #[must_use]
    pub fn may_write(&self, addr: u64, len: u64) -> bool {
        let (Some(p), Some(d)) = (self.detected.partition, self.detected.descriptor) else {
            return false;
        };
        let end = addr.saturating_add(len);
        if addr >= d.chip0_size {
            return d.components == 2 && self.cfg.writeable;
        }
        !p.read_only && p.size.is_none_or(|size| end <= size)
    }
}
