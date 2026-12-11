//! The data path: one SATA port, owned exclusively by whoever submits on
//! it (AHCI 1.3.1 §5.5 "Command Issue", §5.3 "Port Operation"; Linux
//! `ahci_qc_prep()`, `ahci_fill_cmd_slot()`, `ahci_fill_sg()`,
//! `ahci_qc_issue()`, `ahci_qc_complete()`, `ahci_qc_fill_rtf()`,
//! `ahci_qc_ncq_fill_rtf()`, `ahci_port_intr()`).
//!
//! A [`Port`] is the command list (32 headers), the received-FIS area, a
//! command table per slot, and the handle to the ABAR its register block
//! lives in. Everything in this module is synchronous, `#[inline]`, never
//! waits, never formats and never takes a `Duration`. The control-path
//! operations on a port (`init`, `hardreset`, `identify`, `recover`, ...)
//! are `async` and live in [`crate::ctrl`]; they take `&mut Port` too.
//!
//! ## Slots and tags
//!
//! AHCI has up to 32 command slots per port, and an NCQ command's tag is
//! its slot (`qc->hw_tag`). The driver owns the slot set (an
//! [`hw::tags::TagSet`]): [`Port::reserve`]
//! hands out the lowest free slot, [`Port::issue`] fills it and publishes
//! it, and the slot returns to the pool when [`Port::completions`] yields it
//! (or [`Port::abort_all`] flushes it). The caller keeps its own tag →
//! request table, as blk-mq does.
//!
//! ## Protocol exclusivity
//!
//! ATA does not allow NCQ and non-NCQ commands to be outstanding at the
//! same time (the device aborts); Linux `ata_std_qc_defer()` defers the
//! odd one out. [`Port::issue`] refuses it with
//! [`IssueError::ProtocolMix`] and the caller queues it until the port
//! drains.
//!
//! ## Completion
//!
//! The HBA clears a slot's `PxCI` bit when a non-NCQ command finishes and
//! its `PxSACT` bit when the device's Set Device Bits FIS reports an NCQ
//! tag done (`PxCI` clears early for NCQ, when the FIS is accepted). So a
//! completion scan is one register read: `PxSACT` while NCQ commands are
//! in flight, `PxCI` otherwise (`ahci_qc_complete()`), then the result
//! status: shared from the SDB FIS for NCQ (`ahci_qc_ncq_fill_rtf()`), from
//! the D2H FIS otherwise, from the PIO Setup FIS for PIO data-in
//! (`ahci_qc_fill_rtf()`).
//!
//! ## Memory ordering
//!
//! * Before `PxSACT`/`PxCI`: the table and header must be visible to the
//!   HBA, so [`Port::issue`] syncs them and issues
//!   [`Fence::DmaWrite`] (Linux: `writel()` ordering).
//! * After observing a cleared bit: the FIS area must be read after the
//!   register, so [`Port::completions`] issues [`Fence::DmaRead`] before
//!   it (Linux reads `rx_fis` after `readl(PORT_SCR_ACT)`).

use hw::tags::{Drain, TagSet};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Window};

use crate::ctrl::{LpmPolicy, Retries, Timeouts};
use crate::error::{Invalid, IssueError};
use crate::quirks::{HardresetVariant, Quirks};
use crate::regs::{
    PORT_CMD, PORT_CMD_ISSUE, PORT_IRQ_MASK, PORT_IRQ_STAT, PORT_SCR_ACT, PORT_SCR_ERR,
    PORT_SCR_STAT, PORT_TFDATA, PortCmd, PortIrq, SError, SStatus, Tfd, port_offset,
};
use crate::wire::ata::Command;
use crate::wire::cmd::{
    CMD_HDR_SIZE, CMD_LIST_ALIGN, CMD_LIST_SIZE, CMD_TBL_ACMD, CMD_TBL_ACMD_LEN, CMD_TBL_ALIGN,
    CMD_TBL_CFIS, CMD_TBL_PRDT, CmdHeader, CmdHeaderFields, MAX_CMDS, PRDT_ENTRY_SIZE, PrdtEntry,
    cmd_table_size, prdt_capacity,
};
use crate::wire::fis::{
    D2H_FIS_LEN, D2hFis, H2D_FIS_DWORDS, H2D_FIS_LEN, H2dFis, PIO_SETUP_FIS_LEN, PioSetupFis,
    SDB_FIS_LEN, SdbFis, rx_fis,
};
use crate::wire::taskfile::{AtaError, Status};

/// A command slot / NCQ tag, `0..32`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(transparent)]
pub struct Slot(pub u8);

impl Slot {
    /// `1 << slot`.
    #[inline(always)]
    #[must_use]
    pub const fn bit(self) -> u32 {
        1 << self.0
    }
}

/// One piece of a data transfer that becomes one PRDT entry: word aligned,
/// an even number of bytes, at most 4 MiB ([`PrdtEntry::new`] checks).
pub use hw::Segment;

/// Geometry of a port's DMA memory, decided from the HBA's capabilities
/// (`ahci_port_start()`): how many slots and how big each command table
/// is. Build one with [`PortLayout::new`], allocate the three buffers it
/// asks for, then [`Port::new`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortLayout {
    /// Command slots in use (`CAP.NCS + 1`, at most 32).
    pub slots: u8,
    /// PRDT entries per command table.
    pub prdt_entries: u16,
}

impl PortLayout {
    /// `slots` slots (1..=32) with room for `prdt_entries` segments per
    /// command (Linux uses 168, `AHCI_MAX_SG`).
    pub const fn new(slots: u32, prdt_entries: u16) -> Result<Self, Invalid> {
        if slots == 0 || slots > MAX_CMDS as u32 {
            return Err(Invalid::SlotCount(slots));
        }
        Ok(Self {
            slots: slots as u8,
            prdt_entries,
        })
    }
    /// Bytes of one command table, rounded up to the 128-byte alignment the
    /// next table needs.
    #[must_use]
    pub const fn table_size(&self) -> usize {
        let raw = cmd_table_size(self.prdt_entries as usize);
        raw.next_multiple_of(CMD_TBL_ALIGN as usize)
    }
    /// Bytes of command-table memory (`AHCI_CMD_TBL_AR_SZ` for 32 slots).
    #[must_use]
    pub const fn cmd_tables_bytes(&self) -> usize {
        self.table_size() * self.slots as usize
    }
    /// Bytes of command list memory: always the full 1 KiB (the HBA may
    /// fetch any header up to `CAP.NCS`).
    #[must_use]
    pub const fn cmd_list_bytes(&self) -> usize {
        CMD_LIST_SIZE
    }
    /// Bytes of received-FIS memory (256; FBS would need 4 KiB and is not
    /// supported).
    #[must_use]
    pub const fn rx_fis_bytes(&self) -> usize {
        rx_fis::SIZE
    }
}

/// What a port needs to know about its HBA, taken from
/// [`Controller::port_config`](crate::ctrl::Controller::port_config).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortConfig {
    /// Port number (register block at `0x100 + 0x80 * port`).
    pub port: u8,
    /// `CAP.S64A` after quirks: 64-bit addresses allowed.
    pub s64a: bool,
    /// `CAP.SSS`: staggered spin-up, so `PxCMD.SUD` must be set.
    pub sss: bool,
    /// `CAP.SCLO`: Command List Override available for `ahci_kick_engine()`.
    pub clo: bool,
    /// `CAP.SNCQ` after quirks.
    pub ncq: bool,
    /// `CAP.SALP` after quirks: `ahci_set_lpm()` may touch `ALPE`/`ASP`.
    pub alpm: bool,
    /// `CAP.PSC`.
    pub partial: bool,
    /// `CAP.SSC`.
    pub slumber: bool,
    /// `CAP2.SDS && CAP2.SADM` after quirks: aggressive DevSlp.
    pub devslp: bool,
    /// HBA quirks.
    pub quirks: Quirks,
    /// `ATA_LFLAG_NO_DEBOUNCE_DELAY`: skip the 200 ms pause in `sata_link_resume()`.
    pub no_debounce_delay: bool,
    /// `ATA_FLAG_NO_DIPM`.
    pub no_dipm: bool,
    /// Which hardreset the board needs.
    pub hardreset: HardresetVariant,
    /// The wait bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// Memory geometry.
    pub layout: PortLayout,
}

/// One completed command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The slot / tag.
    pub slot: Slot,
    /// Status register (from the SDB, D2H or PIO Setup FIS as the protocol
    /// dictates).
    pub status: Status,
    /// Error register.
    pub error: AtaError,
}

impl Completion {
    /// Did the command succeed (`ERR` and `DF` clear)?
    #[inline(always)]
    #[must_use]
    pub const fn is_ok(&self) -> bool {
        !self.status.is_error()
    }
}

/// What the port's registers say when something went wrong: the input to
/// [`crate::ctrl::Recovery::analyze`]. Taken by [`Port::error_snapshot`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ErrorSnapshot {
    /// `PxIS`.
    pub irq: PortIrq,
    /// `PxSERR` (not cleared: the control path clears it).
    pub serror: SError,
    /// `PxTFD`.
    pub tfd: Tfd,
    /// `PxSSTS`.
    pub sstatus: SStatus,
    /// `PxCI`.
    pub ci: u32,
    /// `PxSACT`.
    pub sact: u32,
    /// `PxCMD.CCS`: the slot the HBA is (or was last) executing.
    pub ccs: u8,
    /// Slots the driver has issued and not yet seen complete.
    pub in_flight: u32,
    /// Of those, the NCQ ones.
    pub ncq_in_flight: u32,
}

/// A SATA port: registers, DMA memory, slot state.
///
/// See the [crate docs](crate) for the ownership and concurrency contract.
pub struct Port<M: Mmio, D: DmaBuffer> {
    mmio: M,
    /// `port_offset(port)`: the window base for the `PORT_*` constants.
    base: usize,
    cmd_list: D,
    rx_fis: D,
    cmd_tables: D,
    cfg: PortConfig,
    table_size: usize,
    prdt_capacity: u16,
    /// Slots handed out by `reserve` and not yet released.
    tags: TagSet,
    /// Of `reserved`, the slots written to `PxCI` and not yet observed complete.
    issued: u32,
    /// Of `in_flight`, the NCQ ones (completion by `PxSACT`).
    ncq_in_flight: u32,
    /// Of `in_flight`, the PIO data-in ones (result from the PIO Setup FIS).
    pio_in: u32,
    /// `PxCMD.ST` as the driver last set it.
    running: bool,
    /// Interrupts the driver wants enabled (`pp->intr_mask`).
    intr_mask: PortIrq,
    /// Port is frozen (`ATA_PFLAG_FROZEN`): `PxIE` is zero until thawed.
    frozen: bool,
    /// The link power management policy last applied (`link->lpm_policy`).
    pub(crate) lpm_policy: LpmPolicy,
}

impl<M: Mmio, D: DmaBuffer> Port<M, D> {
    /// Assemble a port over caller-provided memory. Reads nothing and
    /// writes nothing to the hardware; [`init`](crate::ctrl) does.
    ///
    /// `cmd_list` must be 1 KiB aligned and hold 1 KiB; `rx_fis` 256-byte
    /// aligned and 256 bytes; `cmd_tables` 128-byte aligned and
    /// [`PortLayout::cmd_tables_bytes`] long. Without `CAP.S64A` all three
    /// must be below 4 GiB.
    pub fn new(
        cfg: PortConfig,
        mmio: M,
        cmd_list: D,
        rx_fis: D,
        cmd_tables: D,
    ) -> Result<Self, Invalid> {
        let layout = cfg.layout;
        check_buffer(&cmd_list, layout.cmd_list_bytes(), CMD_LIST_ALIGN, cfg.s64a)?;
        check_buffer(&rx_fis, layout.rx_fis_bytes(), rx_fis::ALIGN, cfg.s64a)?;
        check_buffer(
            &cmd_tables,
            layout.cmd_tables_bytes(),
            CMD_TBL_ALIGN,
            cfg.s64a,
        )?;
        Ok(Self {
            mmio,
            base: port_offset(cfg.port as usize),
            cmd_list,
            rx_fis,
            cmd_tables,
            cfg,
            table_size: layout.table_size(),
            prdt_capacity: prdt_capacity(layout.table_size()).min(u16::MAX as usize) as u16,
            tags: TagSet::with_count(u32::from(layout.slots)),
            issued: 0,
            ncq_in_flight: 0,
            pio_in: 0,
            running: false,
            intr_mask: PortIrq::DEFAULT,
            frozen: true,
            lpm_policy: LpmPolicy::Unknown,
        })
    }

    // -----------------------------------------------------------------------
    // Accessors
    // -----------------------------------------------------------------------

    /// The port's register block.
    #[inline(always)]
    pub fn regs(&self) -> Window<&M> {
        Window::new(&self.mmio, self.base)
    }
    /// The whole ABAR (for the control path's `IS` writes).
    #[inline(always)]
    pub fn mmio(&self) -> &M {
        &self.mmio
    }
    /// Port number.
    #[inline(always)]
    #[must_use]
    pub const fn number(&self) -> u8 {
        self.cfg.port
    }
    /// The configuration this port was built with.
    #[inline(always)]
    #[must_use]
    pub const fn config(&self) -> &PortConfig {
        &self.cfg
    }
    /// Command slots in use.
    #[inline(always)]
    #[must_use]
    pub const fn slots(&self) -> u8 {
        self.cfg.layout.slots
    }
    /// PRDT entries each command may use.
    #[inline(always)]
    #[must_use]
    pub const fn max_segments(&self) -> u16 {
        self.prdt_capacity
    }
    /// Bus address of the command list (what goes in PxCLB).
    #[inline]
    #[must_use]
    pub fn cmd_list_addr(&self) -> BusAddr {
        self.cmd_list.bus_addr()
    }
    /// Bus address of the received-FIS area (PxFB).
    #[inline]
    #[must_use]
    pub fn rx_fis_addr(&self) -> BusAddr {
        self.rx_fis.bus_addr()
    }
    /// Bus address of `slot`'s command table.
    #[inline(always)]
    #[must_use]
    pub fn table_addr(&self, slot: Slot) -> BusAddr {
        self.cmd_tables
            .bus_addr_at(slot.0 as usize * self.table_size)
    }
    /// Slots issued to the HBA and not yet seen complete.
    #[inline(always)]
    #[must_use]
    pub const fn in_flight(&self) -> u32 {
        self.issued
    }
    /// Slots reserved (issued or not) and not yet released.
    #[inline(always)]
    #[must_use]
    pub fn reserved(&self) -> u32 {
        self.tags.reserved()
    }
    /// Of those, the NCQ slots.
    #[inline(always)]
    #[must_use]
    pub const fn ncq_in_flight(&self) -> u32 {
        self.ncq_in_flight
    }
    /// Nothing reserved or outstanding.
    #[inline(always)]
    #[must_use]
    pub fn is_idle(&self) -> bool {
        self.tags.is_empty()
    }
    /// Has the driver started the command engine (`PxCMD.ST`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.running
    }
    /// Is the port frozen (`PxIE` cleared, errors pending recovery)?
    #[inline(always)]
    #[must_use]
    pub const fn is_frozen(&self) -> bool {
        self.frozen
    }
    /// The interrupt mask the driver programs when thawed.
    #[inline(always)]
    #[must_use]
    pub const fn intr_mask(&self) -> PortIrq {
        self.intr_mask
    }
    /// The received-FIS buffer (models and tests write FISes through it).
    pub fn rx_fis_mut(&mut self) -> &mut D {
        &mut self.rx_fis
    }
    /// The command list buffer.
    pub fn cmd_list(&self) -> &D {
        &self.cmd_list
    }
    /// The command tables buffer.
    pub fn cmd_tables(&self) -> &D {
        &self.cmd_tables
    }

    /// Take the port apart and return its memory, command list, received-FIS
    /// area and command tables (D5.6). Stop the engine and FIS receive
    /// first ([`stop_engine`](Self::stop_engine),
    /// [`stop_fis_rx`](Self::stop_fis_rx)): the HBA must no longer reach
    /// the buffers when the caller reuses them.
    pub fn into_buffers(self) -> (D, D, D) {
        (self.cmd_list, self.rx_fis, self.cmd_tables)
    }

    // -----------------------------------------------------------------------
    // Slot management
    // -----------------------------------------------------------------------

    /// Claim the lowest free slot, or `None` if all `slots()` are in use.
    /// Nothing is written until [`issue`](Self::issue).
    #[inline(always)]
    pub fn reserve(&mut self) -> Option<Slot> {
        self.tags.reserve().map(Slot)
    }

    /// Give back a reserved slot that was never issued (or whose issue
    /// failed).
    #[inline(always)]
    pub fn release(&mut self, slot: Slot) {
        let b = slot.bit();
        self.tags.release(slot.0);
        self.issued &= !b;
        self.ncq_in_flight &= !b;
        self.pio_in &= !b;
    }

    /// Forget every in-flight slot and return the mask. For after the
    /// engine has been stopped (which clears `PxCI`/`PxSACT`, AHCI §3.3.14):
    /// the caller fails or retries those requests (`ata_port_abort()`).
    #[inline]
    pub fn abort_all(&mut self) -> u32 {
        let m = self.issued;
        self.tags.take_all();
        self.issued = 0;
        self.ncq_in_flight = 0;
        self.pio_in = 0;
        m
    }

    // -----------------------------------------------------------------------
    // Issue
    // -----------------------------------------------------------------------

    /// Write `cmd` and its PRDT into `slot`'s table and header, then issue
    /// it: `PxSACT` first for NCQ, then `PxCI` (`ahci_qc_prep()` +
    /// `ahci_qc_issue()`). `slot` must come from [`reserve`](Self::reserve).
    /// For NCQ the tag is written into the FIS here. On error the slot
    /// stays reserved; [`release`](Self::release) it or retry.
    #[inline]
    pub fn issue<B: Barrier + ?Sized>(
        &mut self,
        hal: &B,
        slot: Slot,
        cmd: &Command,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let bit = slot.bit();
        if slot.0 >= self.cfg.layout.slots {
            return Err(IssueError::SlotOutOfRange);
        }
        if !self.tags.is_reserved(slot.0) {
            return Err(IssueError::NotReserved);
        }
        if self.issued & bit != 0 {
            return Err(IssueError::SlotBusy);
        }
        if !self.running {
            return Err(IssueError::NotRunning);
        }
        let ncq = cmd.protocol.is_ncq();
        // ata_std_qc_defer(): NCQ and non-NCQ never share the queue.
        let others = self.issued;
        if others != 0 && (ncq != (self.ncq_in_flight == others)) {
            return Err(IssueError::ProtocolMix);
        }
        if segments.len() > self.prdt_capacity as usize {
            return Err(IssueError::TooManySegments);
        }

        self.write_table(slot, cmd, segments)?;
        self.write_header(slot, cmd, segments.len() as u16);

        self.issued |= bit;
        if ncq {
            self.ncq_in_flight |= bit;
        }
        if cmd.protocol.result_from_pio_setup() {
            self.pio_in |= bit;
        }
        // ahci_qc_issue(): writel(1 << tag, PORT_SCR_ACT) then writel(1 << tag, PORT_CMD_ISSUE).
        hal.fence(Fence::DmaWrite);
        let regs = self.regs();
        if ncq {
            regs.write(PORT_SCR_ACT, bit);
        }
        regs.write(PORT_CMD_ISSUE, bit);
        Ok(())
    }

    /// Fill the command table: CFIS, ACMD for ATAPI, PRDT.
    #[inline]
    fn write_table(
        &mut self,
        slot: Slot,
        cmd: &Command,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let base = slot.0 as usize * self.table_size;
        let tf = cmd.with_tag(slot.0).tf;
        let fis = H2dFis::encode(&tf, 0, true);
        self.cmd_tables
            .write_bytes(base + CMD_TBL_CFIS, fis.as_bytes());
        if cmd.protocol.is_atapi() {
            self.cmd_tables
                .write_bytes(base + CMD_TBL_ACMD, &cmd.cdb[..CMD_TBL_ACMD_LEN]);
        }
        let s64a = self.cfg.s64a;
        let mut off = base + CMD_TBL_PRDT;
        for seg in segments {
            let e = PrdtEntry::new(seg.addr, seg.len, false, s64a)?;
            self.cmd_tables.write_bytes(off, e.as_bytes());
            off += PRDT_ENTRY_SIZE;
        }
        self.cmd_tables.sync_for_device(base, off - base);
        Ok(())
    }

    /// Fill the command header (`ahci_fill_cmd_slot()`).
    #[inline]
    fn write_header(&mut self, slot: Slot, cmd: &Command, prdtl: u16) {
        let f = CmdHeaderFields {
            cfl: H2D_FIS_DWORDS,
            atapi: cmd.protocol.is_atapi(),
            write: cmd.protocol.is_write(),
            prefetch: cmd.protocol.is_atapi(),
            reset: false,
            bist: false,
            clear_busy: false,
            pmp: 0,
            prdtl,
            prdbc: 0,
            ctba: self.table_addr(slot),
        };
        let off = slot.0 as usize * CMD_HDR_SIZE;
        self.cmd_list
            .write_bytes(off, CmdHeader::encode(&f).as_bytes());
        self.cmd_list.sync_for_device(off, CMD_HDR_SIZE);
    }

    /// Write a header with explicit flags (the softreset FIS needs `R` and
    /// `C` set and `cfl` without a command bit) and the FIS; no PRDT. Used
    /// by the control path's `ahci_exec_polled_cmd()` equivalent.
    pub(crate) fn write_raw(&mut self, slot: Slot, fis: &H2dFis, mut f: CmdHeaderFields) {
        let base = slot.0 as usize * self.table_size;
        self.cmd_tables
            .write_bytes(base + CMD_TBL_CFIS, fis.as_bytes());
        self.cmd_tables.sync_for_device(base, H2D_FIS_LEN);
        f.ctba = self.table_addr(slot);
        f.cfl = H2D_FIS_DWORDS;
        let off = slot.0 as usize * CMD_HDR_SIZE;
        self.cmd_list
            .write_bytes(off, CmdHeader::encode(&f).as_bytes());
        self.cmd_list.sync_for_device(off, CMD_HDR_SIZE);
    }

    /// Fence and write `PxCI` for `slot` only (control path).
    pub(crate) fn kick<B: Barrier + ?Sized>(&self, hal: &B, slot: Slot) {
        hal.fence(Fence::DmaWrite);
        self.regs().write(PORT_CMD_ISSUE, slot.bit());
    }

    /// Bytes the HBA transferred for `slot` (header `PRDBC`), valid after
    /// completion.
    #[inline]
    #[must_use]
    pub fn bytes_transferred(&self, slot: Slot) -> u32 {
        let off = slot.0 as usize * CMD_HDR_SIZE + CmdHeader::PRDBC_OFFSET;
        self.cmd_list.sync_for_cpu(off, 4);
        self.cmd_list.read_u32_le(off)
    }

    // -----------------------------------------------------------------------
    // Completion
    // -----------------------------------------------------------------------

    /// Slots the HBA reports done: one read of `PxSACT` (NCQ in flight) or
    /// `PxCI`, masked with what the driver issued (`ahci_qc_complete()`).
    /// Does not consume them.
    #[inline(always)]
    #[must_use]
    pub fn done_mask(&self) -> u32 {
        if self.issued == 0 {
            return 0;
        }
        let regs = self.regs();
        let active = if self.ncq_in_flight != 0 {
            regs.read(PORT_SCR_ACT)
        } else {
            regs.read(PORT_CMD_ISSUE)
        };
        self.issued & !active
    }

    /// Is anything done? One 32-bit load and a compare.
    #[inline(always)]
    #[must_use]
    pub fn has_completions(&self) -> bool {
        self.done_mask() != 0
    }

    /// Drain completions. Reads the active register once, fences, then
    /// yields each finished slot with its status/error from the right FIS
    /// and releases it.
    #[inline]
    pub fn completions<B: Barrier + ?Sized>(&mut self, hal: &B) -> Completions<'_, M, D> {
        let done = self.done_mask();
        if done != 0 {
            hal.fence(Fence::DmaRead);
        }
        Completions {
            port: self,
            done: Drain::of(done),
            sdb: None,
        }
    }

    /// Status/error from the SDB FIS area (`ahci_qc_ncq_fill_rtf()`:
    /// shared by every tag completed in the same FIS).
    #[inline]
    fn read_sdb(&self) -> (Status, AtaError) {
        self.rx_fis.sync_for_cpu(rx_fis::SDB, SDB_FIS_LEN);
        let mut b = [0u8; SDB_FIS_LEN];
        self.rx_fis.read_bytes(rx_fis::SDB, &mut b);
        let f = SdbFis(b);
        (f.status(), AtaError(f.error()))
    }

    /// Status/error from the D2H register FIS area (`ata_tf_from_fis()`).
    #[inline]
    fn read_d2h(&self) -> (Status, AtaError) {
        self.rx_fis.sync_for_cpu(rx_fis::D2H_REG, D2H_FIS_LEN);
        let mut b = [0u8; D2H_FIS_LEN];
        self.rx_fis.read_bytes(rx_fis::D2H_REG, &mut b);
        let f = D2hFis(b);
        (f.status(), AtaError(f.error()))
    }

    /// Status/error from the PIO Setup FIS area, `E_Status` as status.
    #[inline]
    fn read_pio_setup(&self) -> (Status, AtaError) {
        self.rx_fis
            .sync_for_cpu(rx_fis::PIO_SETUP, PIO_SETUP_FIS_LEN);
        let mut b = [0u8; PIO_SETUP_FIS_LEN];
        self.rx_fis.read_bytes(rx_fis::PIO_SETUP, &mut b);
        let f = PioSetupFis(b);
        (f.e_status(), AtaError(f.0[3]))
    }

    /// The whole D2H FIS (control path: result task file of an internal
    /// command, the signature after a reset).
    pub(crate) fn d2h_fis(&self) -> D2hFis {
        self.rx_fis.sync_for_cpu(rx_fis::D2H_REG, D2H_FIS_LEN);
        let mut b = [0u8; D2H_FIS_LEN];
        self.rx_fis.read_bytes(rx_fis::D2H_REG, &mut b);
        D2hFis(b)
    }

    /// The whole PIO Setup FIS.
    pub(crate) fn pio_setup_fis(&self) -> PioSetupFis {
        self.rx_fis
            .sync_for_cpu(rx_fis::PIO_SETUP, PIO_SETUP_FIS_LEN);
        let mut b = [0u8; PIO_SETUP_FIS_LEN];
        self.rx_fis.read_bytes(rx_fis::PIO_SETUP, &mut b);
        PioSetupFis(b)
    }

    /// Overwrite the D2H FIS area (`ahci_do_hardreset()`: "clear D2H
    /// reception area to properly wait for D2H FIS", with `BSY` set).
    pub(crate) fn clear_d2h_area(&mut self, fis: &D2hFis) {
        self.rx_fis.write_bytes(rx_fis::D2H_REG, &fis.0);
        self.rx_fis.sync_for_device(rx_fis::D2H_REG, D2H_FIS_LEN);
    }

    // -----------------------------------------------------------------------
    // Interrupts and errors (sync; no recovery)
    // -----------------------------------------------------------------------

    /// Read `PxIS` without clearing it (`ahci_port_intr()` first half).
    #[inline(always)]
    #[must_use]
    pub fn irq_status(&self) -> PortIrq {
        self.regs().read(PORT_IRQ_STAT)
    }

    /// Clear the given `PxIS` bits (RW1C), for the control path. The
    /// interrupt context uses
    /// [`IrqHandle::take_irq`](crate::ctrl::IrqHandle::take_irq), which
    /// clears `IS` after the port bits ("it should be cleared after all the
    /// port events are cleared", `ahci_single_level_irq_intr()`).
    #[inline(always)]
    pub fn ack_irq(&self, irq: PortIrq) {
        self.regs().write(PORT_IRQ_STAT, irq);
    }

    /// `PxTFD`.
    #[inline(always)]
    #[must_use]
    pub fn tfd(&self) -> Tfd {
        self.regs().read(PORT_TFDATA)
    }

    /// `PxSERR`.
    #[inline(always)]
    #[must_use]
    pub fn serror(&self) -> SError {
        self.regs().read(PORT_SCR_ERR)
    }

    /// Clear `PxSERR` bits (RW1C). "AHCI needs SError cleared; otherwise,
    /// it might lock up" (`ahci_error_intr()`).
    #[inline(always)]
    pub fn clear_serror(&self, serror: SError) {
        self.regs().write(PORT_SCR_ERR, serror);
    }

    /// `PxCMD`.
    #[inline(always)]
    #[must_use]
    pub fn cmd(&self) -> PortCmd {
        self.regs().read(PORT_CMD)
    }

    /// Everything recovery needs to decide what to do, read once. Clears
    /// nothing.
    #[inline]
    #[must_use]
    pub fn error_snapshot(&self) -> ErrorSnapshot {
        let regs = self.regs();
        ErrorSnapshot {
            irq: regs.read(PORT_IRQ_STAT),
            serror: regs.read(PORT_SCR_ERR),
            tfd: regs.read(PORT_TFDATA),
            sstatus: regs.read(PORT_SCR_STAT),
            ci: regs.read(PORT_CMD_ISSUE),
            sact: regs.read(PORT_SCR_ACT),
            ccs: regs.read(PORT_CMD).get(PortCmd::CCS) as u8,
            in_flight: self.issued,
            ncq_in_flight: self.ncq_in_flight,
        }
    }

    /// `ahci_freeze()`: mask every port interrupt. Completions still
    /// happen; nothing is signalled until [`thaw`](Self::thaw).
    #[inline]
    pub fn freeze(&mut self) {
        self.regs().write(PORT_IRQ_MASK, PortIrq(0));
        self.frozen = true;
    }

    /// `ahci_thaw()`: acknowledge whatever is pending in `PxIS` and the
    /// HBA `IS` bit for this port, then program `PxIE` with the saved
    /// mask.
    #[inline]
    pub fn thaw(&mut self) {
        let regs = self.regs();
        let pending = regs.read(PORT_IRQ_STAT);
        regs.write(PORT_IRQ_STAT, pending);
        self.mmio
            .write(crate::regs::HOST_IRQ_STAT, 1u32 << self.cfg.port);
        regs.write(PORT_IRQ_MASK, self.intr_mask);
        self.frozen = false;
    }

    /// Apply this port's share of an [`Irq`](crate::ctrl::Irq) (its `PxIS`,
    /// already acknowledged by
    /// [`IrqHandle::take_irq`](crate::ctrl::IrqHandle::take_irq)): the
    /// first half of `ahci_handle_port_interrupt()`. On an error the port is
    /// frozen if the error needs it (`ahci_error_intr()`) and the snapshot
    /// for [`Recovery::analyze`](crate::ctrl::Recovery::analyze) is
    /// returned; otherwise `None`, and the owner drains
    /// [`completions`](Self::completions).
    #[inline]
    pub fn on_irq(&mut self, irq: PortIrq) -> Option<ErrorSnapshot> {
        if !irq.has_error() {
            return None;
        }
        if irq.needs_freeze() {
            self.freeze();
        }
        Some(ErrorSnapshot {
            irq,
            ..self.error_snapshot()
        })
    }

    /// Change the interrupts to enable (`pp->intr_mask`); written now
    /// unless frozen (`ahci_pmp_attach()`/`ahci_set_lpm()` convention).
    #[inline]
    pub fn set_intr_mask(&mut self, mask: PortIrq) {
        self.intr_mask = mask;
        if !self.frozen {
            self.regs().write(PORT_IRQ_MASK, mask);
        }
    }

    /// Record the engine state (control path, after `PxCMD.ST` changes).
    pub(crate) fn set_running(&mut self, running: bool) {
        self.running = running;
    }

    pub(crate) fn set_frozen(&mut self, frozen: bool) {
        self.frozen = frozen;
    }
}

fn check_buffer<D: DmaBuffer>(buf: &D, need: usize, align: u64, s64a: bool) -> Result<(), Invalid> {
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        });
    }
    if !buf.bus_addr().is_aligned(align) {
        return Err(Invalid::BufferMisaligned { align });
    }
    if !s64a && (buf.bus_addr().0 + need as u64 - 1) >> 32 != 0 {
        return Err(Invalid::Address64);
    }
    Ok(())
}

/// Iterator over newly completed slots; see [`Port::completions`].
pub struct Completions<'a, M: Mmio, D: DmaBuffer> {
    port: &'a mut Port<M, D>,
    done: Drain<u32>,
    /// The SDB status/error, read once for the whole batch.
    sdb: Option<(Status, AtaError)>,
}

impl<M: Mmio, D: DmaBuffer> Iterator for Completions<'_, M, D> {
    type Item = Completion;

    #[inline]
    fn next(&mut self) -> Option<Completion> {
        let s = self.done.next()?;
        let bit = 1u32 << s;
        let slot = Slot(s);
        let (status, error) = if self.port.ncq_in_flight & bit != 0 {
            *self.sdb.get_or_insert_with(|| self.port.read_sdb())
        } else if self.port.pio_in & bit != 0 {
            self.port.read_pio_setup()
        } else {
            self.port.read_d2h()
        };
        self.port.release(slot);
        Some(Completion {
            slot,
            status,
            error,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::{PORT_CMD_ISSUE, PORT_SCR_ACT};
    use crate::wire::ata;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use std::vec;
    use std::vec::Vec;

    type M = ArrayMmio<1088>;
    type D = HostDma<Vec<u8>>;
    type TestHal = NopHal<M, D>;
    type P = Port<M, D>;

    fn cfg(slots: u32) -> PortConfig {
        PortConfig {
            port: 2,
            s64a: true,
            sss: false,
            clo: true,
            ncq: true,
            alpm: false,
            partial: false,
            slumber: false,
            devslp: false,
            quirks: Quirks::NONE,
            no_debounce_delay: false,
            no_dipm: false,
            hardreset: HardresetVariant::Standard,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            layout: PortLayout::new(slots, 8).unwrap(),
        }
    }

    fn port(slots: u32) -> P {
        let c = cfg(slots);
        let l = c.layout;
        let mut p = Port::new(
            c,
            ArrayMmio::new(),
            HostDma::new(vec![0; l.cmd_list_bytes()], BusAddr(0x10_0000)),
            HostDma::new(vec![0; l.rx_fis_bytes()], BusAddr(0x20_0000)),
            HostDma::new(vec![0; l.cmd_tables_bytes()], BusAddr(0x30_0000)),
        )
        .unwrap();
        p.set_running(true);
        p
    }

    #[test]
    fn layout_sizes() {
        let l = PortLayout::new(32, 168).unwrap();
        assert_eq!(l.table_size(), 2816);
        assert_eq!(l.cmd_tables_bytes(), 2816 * 32);
        assert_eq!(l.cmd_list_bytes(), 1024);
        assert_eq!(l.rx_fis_bytes(), 256);
        // 7 entries -> 0x80 + 112 = 240, rounded up to 256
        assert_eq!(PortLayout::new(1, 7).unwrap().table_size(), 256);
        assert!(matches!(PortLayout::new(0, 1), Err(Invalid::SlotCount(0))));
        assert!(matches!(
            PortLayout::new(33, 1),
            Err(Invalid::SlotCount(33))
        ));
    }

    #[test]
    fn new_checks_buffers() {
        let c = cfg(32);
        let l = c.layout;
        let bad_align = P::new(
            c,
            ArrayMmio::new(),
            HostDma::new(vec![0; 1024], BusAddr(0x10_0200)),
            HostDma::new(vec![0; 256], BusAddr(0x20_0000)),
            HostDma::new(vec![0; l.cmd_tables_bytes()], BusAddr(0x30_0000)),
        );
        assert!(matches!(
            bad_align,
            Err(Invalid::BufferMisaligned { align: 1024 })
        ));
        let small = P::new(
            c,
            ArrayMmio::new(),
            HostDma::new(vec![0; 1024], BusAddr(0x10_0000)),
            HostDma::new(vec![0; 128], BusAddr(0x20_0000)),
            HostDma::new(vec![0; l.cmd_tables_bytes()], BusAddr(0x30_0000)),
        );
        assert!(matches!(
            small,
            Err(Invalid::BufferTooSmall {
                need: 256,
                have: 128
            })
        ));
        let mut c32 = c;
        c32.s64a = false;
        let high = P::new(
            c32,
            ArrayMmio::new(),
            HostDma::new(vec![0; 1024], BusAddr(1 << 32)),
            HostDma::new(vec![0; 256], BusAddr(0x20_0000)),
            HostDma::new(vec![0; l.cmd_tables_bytes()], BusAddr(0x30_0000)),
        );
        assert!(matches!(high, Err(Invalid::Address64)));
    }

    #[test]
    fn issue_writes_header_table_and_registers() {
        let hal = TestHal::new();
        let mut p = port(32);
        let slot = p.reserve().unwrap();
        assert_eq!(slot, Slot(0));
        let cmd = ata::read_fpdma(0x1000, 16).unwrap();
        p.issue(&hal, slot, &cmd, &[Segment::new(BusAddr(0x4000), 8192)])
            .unwrap();
        // PxSACT then PxCI, bit 0, at port 2's block.
        let base = port_offset(2);
        assert_eq!(p.mmio.word(base + PORT_SCR_ACT.offset), 1);
        assert_eq!(p.mmio.word(base + PORT_CMD_ISSUE.offset), 1);
        // Header: cfl 5, read, 1 PRDT entry, CTBA = table 0.
        let hdr = CmdHeader(p.cmd_list().bytes()[..32].try_into().unwrap()).decode();
        assert_eq!(hdr.cfl, 5);
        assert!(!hdr.write);
        assert_eq!(hdr.prdtl, 1);
        assert_eq!(hdr.ctba, BusAddr(0x30_0000));
        // FIS carries the tag.
        let fis = H2dFis(p.cmd_tables().bytes()[..20].try_into().unwrap());
        assert!(fis.is_command());
        assert_eq!(fis.decode().ncq_tag(), 0);
        assert_eq!(fis.decode().command, ata::opcode::FPDMA_READ);
        // PRDT entry at 0x80.
        let e = PrdtEntry(p.cmd_tables().bytes()[0x80..0x90].try_into().unwrap());
        assert_eq!(e.addr(), BusAddr(0x4000));
        assert_eq!(e.byte_count(), 8192);
        assert_eq!(p.in_flight(), 1);
        assert_eq!(p.ncq_in_flight(), 1);
        // Second NCQ gets slot 1 and its tag.
        let s1 = p.reserve().unwrap();
        assert_eq!(s1, Slot(1));
        p.issue(&hal, s1, &ata::write_fpdma(0, 1, false).unwrap(), &[])
            .unwrap();
        let fis = H2dFis(
            p.cmd_tables().bytes()[p.table_size..p.table_size + 20]
                .try_into()
                .unwrap(),
        );
        assert_eq!(fis.decode().ncq_tag(), 1);
        // ArrayMmio is a plain array: the last store is visible, not the OR.
        assert_eq!(p.mmio.word(base + PORT_CMD_ISSUE.offset), 1 << 1);
        // A non-NCQ command now is a protocol mix.
        let s2 = p.reserve().unwrap();
        assert_eq!(
            p.issue(&hal, s2, &ata::flush_cache(true), &[]),
            Err(IssueError::ProtocolMix)
        );
        p.release(s2);
        assert_eq!(p.in_flight(), 0b11);
        // Reserving ahead does not count as a protocol mix.
        let s3 = p.reserve().unwrap();
        let s4 = p.reserve().unwrap();
        p.issue(&hal, s4, &ata::read_fpdma(8, 8).unwrap(), &[])
            .unwrap();
        p.issue(&hal, s3, &ata::read_fpdma(16, 8).unwrap(), &[])
            .unwrap();
        assert_eq!(p.in_flight(), 0b1111);
    }

    #[test]
    fn issue_rejections() {
        let hal = TestHal::new();
        let mut p = port(4);
        let s = p.reserve().unwrap();
        assert_eq!(
            p.issue(&hal, Slot(4), &ata::flush_cache(true), &[]),
            Err(IssueError::SlotOutOfRange)
        );
        assert_eq!(
            p.issue(&hal, Slot(3), &ata::flush_cache(true), &[]),
            Err(IssueError::NotReserved)
        );
        let segs: Vec<Segment> = (0..9)
            .map(|i| Segment::new(BusAddr(0x1000 * i), 512))
            .collect();
        assert_eq!(
            p.issue(&hal, s, &ata::read_dma(0, 8, true).unwrap(), &segs),
            Err(IssueError::TooManySegments)
        );
        assert_eq!(
            p.issue(
                &hal,
                s,
                &ata::read_dma(0, 8, true).unwrap(),
                &[Segment::new(BusAddr(1), 512)]
            ),
            Err(IssueError::Prdt(crate::wire::cmd::PrdtError::Misaligned(
                BusAddr(1)
            )))
        );
        p.set_running(false);
        assert_eq!(
            p.issue(&hal, s, &ata::flush_cache(true), &[]),
            Err(IssueError::NotRunning)
        );
        p.set_running(true);
        p.issue(&hal, s, &ata::flush_cache(true), &[]).unwrap();
        assert_eq!(
            p.issue(&hal, s, &ata::flush_cache(true), &[]),
            Err(IssueError::SlotBusy)
        );
        // all four slots
        for _ in 0..3 {
            p.reserve().unwrap();
        }
        assert_eq!(p.reserve(), None);
        assert_eq!(p.abort_all(), 0b0001);
        assert!(p.is_idle());
    }

    #[test]
    fn completions_ncq_out_of_order() {
        let hal = TestHal::new();
        let mut p = port(32);
        let base = port_offset(2);
        let mut slots = Vec::new();
        for i in 0..5u64 {
            let s = p.reserve().unwrap();
            p.issue(&hal, s, &ata::read_fpdma(i * 8, 8).unwrap(), &[])
                .unwrap();
            slots.push(s);
        }
        assert_eq!(p.mmio.word(base + PORT_SCR_ACT.offset), 1 << 4);
        p.mmio.set_word(base + PORT_SCR_ACT.offset, 0x1f);
        assert!(!p.has_completions());
        // Device completes tags 3 and 1: SDB FIS with SActive bits, then the
        // HBA clears them in PxSACT. PxCI already cleared.
        p.rx_fis_mut().write_bytes(
            rx_fis::SDB,
            &SdbFis::encode(0x50, 0, (1 << 3) | (1 << 1), true, false).0,
        );
        p.mmio
            .set_word(base + PORT_SCR_ACT.offset, 0x1f & !((1 << 3) | (1 << 1)));
        p.mmio.set_word(base + PORT_CMD_ISSUE.offset, 0);
        assert!(p.has_completions());
        let c: Vec<_> = p.completions(&hal).collect();
        assert_eq!(c.len(), 2);
        assert_eq!(c[0].slot, Slot(1));
        assert_eq!(c[1].slot, Slot(3));
        assert!(c.iter().all(|c| c.is_ok() && c.status == Status(0x50)));
        assert_eq!(p.in_flight(), 0b10101);
        // Reusing the freed slots hands out 1 first.
        assert_eq!(p.reserve(), Some(Slot(1)));
        p.release(Slot(1));
        // Rest complete with an error status shared across the batch.
        p.rx_fis_mut().write_bytes(
            rx_fis::SDB,
            &SdbFis::encode(0x51, 0x04, 0b10101, true, false).0,
        );
        p.mmio.set_word(base + PORT_SCR_ACT.offset, 0);
        let c: Vec<_> = p.completions(&hal).collect();
        assert_eq!(c.iter().map(|c| c.slot.0).collect::<Vec<_>>(), [0, 2, 4]);
        assert!(c.iter().all(|c| !c.is_ok() && c.error.is_aborted()));
        assert!(p.is_idle());
        assert!(p.completions(&hal).next().is_none());
    }

    #[test]
    fn completions_non_ncq_and_pio() {
        let hal = TestHal::new();
        let mut p = port(32);
        let base = port_offset(2);
        let s0 = p.reserve().unwrap();
        p.issue(
            &hal,
            s0,
            &ata::identify_device(),
            &[Segment::new(BusAddr(0x5000), 512)],
        )
        .unwrap();
        let s1 = p.reserve().unwrap();
        p.issue(&hal, s1, &ata::flush_cache(true), &[]).unwrap();
        assert_eq!(p.mmio.word(base + PORT_SCR_ACT.offset), 0);
        assert_eq!(p.mmio.word(base + PORT_CMD_ISSUE.offset), 1 << 1);
        // PIO Setup FIS for identify with E_Status 0x50, D2H for flush with ERR.
        let tf = crate::wire::Taskfile::new(0xec);
        p.rx_fis_mut().write_bytes(
            rx_fis::PIO_SETUP,
            &PioSetupFis::encode(&tf, true, 0x50, 512).0,
        );
        let mut rtf = crate::wire::Taskfile::ZERO;
        rtf.command = 0x51;
        rtf.feature = 0x04;
        p.rx_fis_mut()
            .write_bytes(rx_fis::D2H_REG, &D2hFis::encode(&rtf, 0, true).0);
        p.mmio.set_word(base + PORT_CMD_ISSUE.offset, 0);
        let c: Vec<_> = p.completions(&hal).collect();
        assert_eq!(
            c[0],
            Completion {
                slot: Slot(0),
                status: Status(0x50),
                error: AtaError(0)
            }
        );
        assert_eq!(
            c[1],
            Completion {
                slot: Slot(1),
                status: Status(0x51),
                error: AtaError(0x04)
            }
        );
        // Header PRDBC readable.
        p.cmd_list.bytes_mut()[4..8].copy_from_slice(&512u32.to_le_bytes());
        assert_eq!(p.bytes_transferred(Slot(0)), 512);
    }

    #[test]
    fn into_buffers_returns_the_memory() {
        let p = port(4);
        let (cl, fis, tables) = p.into_buffers();
        assert_eq!(cl.bus_addr(), BusAddr(0x10_0000));
        assert_eq!(fis.bus_addr(), BusAddr(0x20_0000));
        assert_eq!(tables.bus_addr(), BusAddr(0x30_0000));
    }

    #[test]
    fn freeze_thaw_and_snapshot() {
        let mut p = port(32);
        let base = port_offset(2);
        assert!(p.is_frozen());
        p.thaw();
        assert!(!p.is_frozen());
        assert_eq!(
            p.mmio.word(base + PORT_IRQ_MASK.offset),
            PortIrq::DEFAULT.raw()
        );
        assert_eq!(p.mmio.word(crate::regs::HOST_IRQ_STAT.offset), 1 << 2);
        p.freeze();
        assert_eq!(p.mmio.word(base + PORT_IRQ_MASK.offset), 0);
        p.set_intr_mask(PortIrq::DEFAULT.masked(PortIrq(!(1 << 22))));
        assert_eq!(p.mmio.word(base + PORT_IRQ_MASK.offset), 0); // frozen: deferred
        p.thaw();
        assert_eq!(
            p.mmio.word(base + PORT_IRQ_MASK.offset),
            PortIrq::DEFAULT.raw() & !(1 << 22)
        );
        p.mmio.set_word(base + PORT_IRQ_STAT.offset, 1 << 30);
        p.mmio.set_word(base + PORT_TFDATA.offset, 0x0451);
        p.mmio.set_word(base + PORT_SCR_ERR.offset, 1 << 11);
        let s = p.error_snapshot();
        assert!(s.irq.has_error());
        assert_eq!(s.tfd.status(), 0x51);
        assert_eq!(s.serror, SError::INTERNAL);
        assert_eq!(p.irq_status().raw(), 1 << 30);
        p.ack_irq(PortIrq(1 << 30));
        p.clear_serror(SError::INTERNAL);
        assert_eq!(p.mmio.word(base + PORT_IRQ_STAT.offset), 1 << 30); // ArrayMmio has no RW1C; the write landed
    }
}
