//! One CPU's local APIC: attach, Linux's set-up and tear-down sequences,
//! end of interrupt, the status bitmaps, error and spurious handling.
//! IPIs are in [`crate::ipi`], the timer in [`crate::timer`].
//!
//! | Here | Linux (`arch/x86/kernel/apic/apic.c`) |
//! |------|-------|
//! | [`LocalApic::new`] | `apic_read_boot_cpu_id`, `lapic_get_version`, `lapic_get_maxlvt` |
//! | [`LocalApic::clear`] | `clear_local_APIC` |
//! | [`LocalApic::soft_disable`] | `apic_soft_disable` / `disable_local_APIC` |
//! | [`LocalApic::setup`] | `setup_local_APIC` + `end_local_APIC_setup` (`apic_clear_isr`, `lapic_setup_esr`) |
//! | [`LocalApic::init_virtual_wire`] | `init_bsp_APIC` |
//! | [`LocalApic::disconnect`] | `disconnect_bsp_APIC` |
//! | [`LocalApic::eoi`] | `apic_eoi` |
//! | [`LocalApic::eoi_level`] | `ioapic_ack_level`'s TMR check around `apic_eoi` |
//! | [`LocalApic::handle_spurious`] | `handle_spurious_interrupt` |
//! | [`LocalApic::handle_error`] | `sysvec_error_interrupt` |
//! | [`LocalApic::irr`], [`isr`](LocalApic::isr), [`tmr`](LocalApic::tmr) | `lapic_vector_set_in_irr`, `apic_check_and_eoi_isr` |

use hw::bits::Register;
use hw::mmio::Reg;
use hw::{Diag, log};

use crate::ctrl::{Config, ExtNmi, Timeouts};
use crate::error::{Error, Result};
use crate::quirks::Quirks;
use crate::regs::{
    APIC_ESR, APIC_IRR, APIC_ISR, APIC_ISR_NR, APIC_LDR, APIC_LVR, APIC_LVT0, APIC_LVT1,
    APIC_LVTCMCI, APIC_LVTERR, APIC_LVTPC, APIC_LVTT, APIC_LVTTHMR, APIC_PROCPRI, APIC_SPIV,
    APIC_TASKPRI, APIC_TMR, APIC_TPRI_MASK, Esr, Lvr, Lvt, Spiv,
};
use crate::transport::Transport;
use crate::wire::DeliveryMode;
use crate::wire::vector::{highest_vector, ir_position};

/// What [`LocalApic::handle_spurious`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Spurious {
    /// The spurious vector itself: "should never happen"; no EOI.
    SpuriousVector,
    /// A vectored interrupt that was in service: acknowledged with an EOI.
    Acked,
    /// A vectored interrupt not in service: nothing to acknowledge.
    NotPending,
}

/// One CPU's local APIC.
///
/// Every register is the CPU's own, so this value lives on (and is only
/// touched from) that CPU. Everything after [`new`](Self::new) takes
/// `&self`: the registers change under the driver anyway (interrupts
/// arrive), the data path (`eoi`, `try_send`) may run from interrupt
/// context in the middle of the control path, and Linux takes no lock.
/// The one piece of software state, the configuration, is fixed at attach.
#[derive(Debug)]
pub struct LocalApic<X: Transport> {
    regs: X,
    cfg: Config,
    id: u32,
    lvr: Lvr,
    maxlvt: u8,
}

impl<X: Transport> LocalApic<X> {
    /// Attach: read `APIC_LVR` and the APIC ID. Writes nothing.
    ///
    /// `Error::Gone` when `APIC_LVR` reads all ones (no APIC at the
    /// address, or the xAPIC page read while x2APIC mode is on).
    pub fn new(regs: X, cfg: Config) -> Result<Self> {
        let lvr = regs.get(APIC_LVR);
        if lvr.is_all_ones() {
            return Err(Error::Gone);
        }
        let id = regs.apic_id();
        // default_apic_id_valid / x2apic_apic_id_valid: 0xff (xAPIC) and
        // 0xffffffff (x2APIC) are the broadcast destination, never an
        // APIC's own ID; it is what a departed register page reads.
        if id == if regs.is_x2apic() { u32::MAX } else { 0xff } {
            return Err(Error::Gone);
        }
        let integrated = lvr.get(Lvr::VERSION) & 0xf0 != 0;
        // lapic_get_maxlvt: "82489DXs do not report # of LVT entries".
        let maxlvt = if integrated {
            lvr.get(Lvr::MAXLVT) as u8
        } else {
            2
        };
        Ok(Self {
            regs,
            cfg,
            id,
            lvr,
            maxlvt,
        })
    }

    /// The register interface.
    #[inline(always)]
    pub fn regs(&self) -> &X {
        &self.regs
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The quirk set.
    pub const fn quirks(&self) -> Quirks {
        self.cfg.quirks
    }
    /// The wait bounds.
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The APIC ID read at attach.
    pub const fn id(&self) -> u32 {
        self.id
    }
    /// `APIC_LVR` as read at attach.
    pub const fn lvr(&self) -> Lvr {
        self.lvr
    }
    /// `GET_APIC_VERSION`.
    pub const fn version(&self) -> u8 {
        self.lvr.get(Lvr::VERSION) as u8
    }
    /// `lapic_get_maxlvt`.
    pub const fn maxlvt(&self) -> u8 {
        self.maxlvt
    }
    /// `lapic_is_integrated` (not a discrete 82489DX).
    pub const fn is_integrated(&self) -> bool {
        self.lvr.get(Lvr::VERSION) & 0xf0 != 0
    }
    /// `APIC_XAPIC(version)`: version `0x14` or later.
    pub const fn is_xapic(&self) -> bool {
        self.lvr.get(Lvr::VERSION) >= 0x14
    }
    /// x2APIC mode.
    #[inline(always)]
    pub fn is_x2apic(&self) -> bool {
        self.regs.is_x2apic()
    }
    /// `APIC_LDR`: the logical ID (the x2APIC derives it from the APIC ID,
    /// [`x2apic_logical_id`](crate::wire::x2apic_logical_id)).
    pub fn logical_id(&self) -> u32 {
        self.regs.read32(APIC_LDR.offset)
    }

    // --- set-up and tear-down ------------------------------------------------

    /// `clear_local_APIC`: mask every LVT entry (`LVTERR` first: "Masking
    /// an LVT entry can trigger a local APIC error if the vector is
    /// zero"), then leave them all masked with no vector ("Clean APIC
    /// state for other OSs"), then clear `ESR` (Pentium errata 3AP and
    /// 11AP).
    pub fn clear(&self) {
        let r = &self.regs;
        let maxlvt = self.maxlvt;
        let masked = Lvt(0).with(Lvt::MASKED, 1);
        if maxlvt >= 3 {
            r.set(
                APIC_LVTERR,
                masked.with(Lvt::VECTOR, u32::from(self.cfg.error_vector)),
            );
        }
        // "we have to set masks only first to deassert any
        // level-triggered sources."
        for reg in [APIC_LVTT, APIC_LVT0, APIC_LVT1] {
            let v = r.get(reg);
            r.set(reg, v.with(Lvt::MASKED, 1));
        }
        if maxlvt >= 4 {
            let v = r.get(APIC_LVTPC);
            r.set(APIC_LVTPC, v.with(Lvt::MASKED, 1));
        }
        if maxlvt >= 5 {
            let v = r.get(APIC_LVTTHMR);
            r.set(APIC_LVTTHMR, v.with(Lvt::MASKED, 1));
        }
        if maxlvt >= 6 {
            let v = r.get(APIC_LVTCMCI);
            if !v.is_set(Lvt::MASKED) {
                r.set(APIC_LVTCMCI, v.with(Lvt::MASKED, 1));
            }
        }
        r.set(APIC_LVTT, masked);
        r.set(APIC_LVT0, masked);
        r.set(APIC_LVT1, masked);
        if maxlvt >= 3 {
            r.set(APIC_LVTERR, masked);
        }
        if maxlvt >= 4 {
            r.set(APIC_LVTPC, masked);
        }
        if self.is_integrated() {
            if maxlvt > 3 {
                r.set(APIC_ESR, Esr(0));
            }
            let _ = r.get(APIC_ESR);
        }
    }

    /// `apic_soft_disable`: [`clear`](Self::clear), then clear
    /// `APIC_SPIV_APIC_ENABLED`. `MSR_IA32_APICBASE` is left alone
    /// ("Stay on the safe side and use software disable").
    pub fn soft_disable(&self) {
        self.clear();
        let v = self.regs.get(APIC_SPIV);
        self.regs.set(APIC_SPIV, v.without(Spiv::APIC_ENABLED));
    }

    /// `setup_local_APIC` + `end_local_APIC_setup` (64-bit, physical
    /// destination mode): soft-disable ("If this comes from kexec/kcrash
    /// the APIC might be enabled"), task priority to `cfg.task_priority`,
    /// EOI every stale in-service vector (`apic_clear_isr`), enable with
    /// the spurious vector, LINT0 as ExtINT (unmasked on the boot CPU when
    /// the 8259 is in use or firmware left LINT0 unmasked), LINT1 as NMI
    /// (`apic_extnmi`), then the error vector (`lapic_setup_esr`).
    ///
    /// Stale ISR/IRR bits and an `ESR` that changed when the error vector
    /// went in are logged as Linux logs them; the return value is
    /// whether every stale in-service vector cleared.
    ///
    /// `Error::Gone` when a register whose reserved bits read zero on a
    /// live APIC (`SPIV`, `TASKPRI`, `ISR`, `LVT0`, `ESR`) reads all ones:
    /// the page left mid-sequence, and the 256 EOIs an all-ones `ISR`
    /// would ask for are not sent.
    pub fn setup<H: Diag>(&self, hal: &H) -> Result<bool> {
        let r = &self.regs;
        let cfg = &self.cfg;
        let spiv = self.live(APIC_SPIV)?;
        r.set(APIC_SPIV, spiv.without(Spiv::APIC_ENABLED));

        let tpr = self.live(Reg::<u32>::new(APIC_TASKPRI.offset))?;
        r.write32(
            APIC_TASKPRI.offset,
            (tpr & !APIC_TPRI_MASK) | u32::from(cfg.task_priority),
        );

        let isr_clear = self.clear_isr(hal)?;

        let spiv = self.live(APIC_SPIV)?;
        r.set(
            APIC_SPIV,
            spiv.with(Spiv::VECTOR, u32::from(cfg.spurious_vector))
                .with(Spiv::APIC_ENABLED, 1),
        );

        let lvt0_masked = self.live(APIC_LVT0)?.is_set(Lvt::MASKED);
        let extint = Lvt(0).with(Lvt::DELIVERY_MODE, DeliveryMode::ExtInt.bits());
        let lvt0 = if cfg.bsp && (cfg.pic_mode || !lvt0_masked || cfg.ioapic_disabled) {
            log!(hal, Debug, "enabled ExtINT on CPU (APIC {})", self.id);
            extint
        } else {
            extint.with(Lvt::MASKED, 1)
        };
        r.set(APIC_LVT0, lvt0);

        let nmi_on = match cfg.extnmi {
            ExtNmi::All => true,
            ExtNmi::Bsp => cfg.bsp,
            ExtNmi::None => false,
        };
        let mut lvt1 = Lvt(0)
            .with(Lvt::DELIVERY_MODE, DeliveryMode::Nmi.bits())
            .with(Lvt::MASKED, u32::from(!nmi_on));
        if !self.is_integrated() {
            lvt1 = lvt1.with(Lvt::LEVEL_TRIGGER, 1);
        }
        r.set(APIC_LVT1, lvt1);

        self.setup_esr(hal)?;
        Ok(isr_clear)
    }

    /// `apic_clear_isr` / `apic_check_and_eoi_isr`: one EOI per set ISR
    /// bit ("If a CPU services an interrupt and crashes before issuing EOI
    /// ... these slots would be locked forever"), re-read; warn about what
    /// is left and about pending IRR bits.
    fn clear_isr<H: Diag>(&self, hal: &H) -> Result<bool> {
        let isr = self.live_isr()?;
        if isr.iter().any(|&w| w != 0) {
            for w in isr {
                for _ in 0..w.count_ones() {
                    self.regs.eoi();
                }
            }
        }
        let isr = self.live_isr()?;
        let clean = isr.iter().all(|&w| w == 0);
        if !clean {
            log!(hal, Warn, "stale ISR: {isr:08x?}");
        }
        let irr = self.irr_bits();
        if irr.iter().any(|&w| w != 0) {
            log!(hal, Warn, "stale IRR: {irr:08x?}");
        }
        Ok(clean)
    }

    /// `lapic_setup_esr`: clear `ESR`, program `APIC_LVTERR` with the
    /// error vector ("enables sending errors"), clear again ("spec says
    /// clear errors after enabling vector").
    fn setup_esr<H: Diag>(&self, hal: &H) -> Result<()> {
        let r = &self.regs;
        if !self.is_integrated() {
            log!(hal, Info, "no ESR for 82489DX");
            return Ok(());
        }
        if self.maxlvt > 3 {
            r.set(APIC_ESR, Esr(0));
        }
        let old = self.live(APIC_ESR)?;
        r.set(
            APIC_LVTERR,
            Lvt(0).with(Lvt::VECTOR, u32::from(self.cfg.error_vector)),
        );
        if self.maxlvt > 3 {
            r.set(APIC_ESR, Esr(0));
        }
        let new = self.live(APIC_ESR)?;
        if new != old {
            log!(
                hal,
                Debug,
                "ESR value before enabling vector: {:#010x}  after: {:#010x}",
                old.0,
                new.0
            );
        }
        Ok(())
    }

    fn live_isr(&self) -> Result<[u32; 8]> {
        // One priority class is in service at a time, so a live ISR word
        // has at most two bits set; all ones is a departed page.
        let isr = self.isr_bits();
        if isr.contains(&u32::MAX) {
            return Err(Error::Gone);
        }
        Ok(isr)
    }

    /// Read a register whose reserved bits read zero on a live APIC: all
    /// ones is `Error::Gone`.
    #[inline]
    pub(crate) fn live<T: Register<Raw = u32>>(&self, reg: Reg<T>) -> Result<T> {
        let v = self.regs.get(reg);
        if v.is_all_ones() {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }

    /// `init_bsp_APIC`: virtual-wire mode for a board with no MP/ACPI
    /// configuration: [`clear`](Self::clear), enable with focus checking
    /// off and the spurious vector, LINT0 ExtINT, LINT1 NMI (masked under
    /// `apic_extnmi=none`; level on an 82489DX).
    pub fn init_virtual_wire(&self) {
        self.clear();
        let r = &self.regs;
        let v = r.get(APIC_SPIV);
        r.set(
            APIC_SPIV,
            v.with(Spiv::VECTOR, u32::from(self.cfg.spurious_vector))
                .with(Spiv::APIC_ENABLED, 1)
                .with(Spiv::FOCUS_DISABLED, 1),
        );
        r.set(
            APIC_LVT0,
            Lvt(0).with(Lvt::DELIVERY_MODE, DeliveryMode::ExtInt.bits()),
        );
        let mut v = Lvt(0).with(Lvt::DELIVERY_MODE, DeliveryMode::Nmi.bits());
        if !self.is_integrated() {
            v = v.with(Lvt::LEVEL_TRIGGER, 1);
        }
        if self.cfg.extnmi == ExtNmi::None {
            v = v.with(Lvt::MASKED, 1);
        }
        r.set(APIC_LVT1, v);
    }

    /// `disconnect_bsp_APIC`: back to virtual-wire compatibility mode
    /// before handing the machine to firmware or another kernel. Spurious
    /// vector `0xf`, enabled; LINT0 as an edge ExtINT (or masked when an
    /// I/O APIC pin carries the 8259, `virt_wire_setup`); LINT1 as an
    /// edge NMI.
    pub fn disconnect(&self, virt_wire_setup: bool) {
        let r = &self.regs;
        let v = r.get(APIC_SPIV);
        r.set(
            APIC_SPIV,
            v.with(Spiv::VECTOR, 0xf).with(Spiv::APIC_ENABLED, 1),
        );
        let wire = |old: Lvt, mode: DeliveryMode| {
            // Linux clears mode, send-pending, polarity, remote IRR,
            // level and mask, then ORs in REMOTE_IRR | SEND_PENDING
            // (read-only bits; the write ignores them).
            old.without(Lvt::DELIVERY_MODE)
                .without(Lvt::INPUT_POLARITY)
                .without(Lvt::LEVEL_TRIGGER)
                .without(Lvt::MASKED)
                .with(Lvt::REMOTE_IRR, 1)
                .with(Lvt::SEND_PENDING, 1)
                .with(Lvt::DELIVERY_MODE, mode.bits())
        };
        if virt_wire_setup {
            r.set(APIC_LVT0, Lvt(0).with(Lvt::MASKED, 1));
        } else {
            let v = r.get(APIC_LVT0);
            r.set(APIC_LVT0, wire(v, DeliveryMode::ExtInt));
        }
        let v = r.get(APIC_LVT1);
        r.set(APIC_LVT1, wire(v, DeliveryMode::Nmi));
    }

    // --- data path ---------------------------------------------------------------

    /// `apic_eoi`: end the highest-priority in-service interrupt. One
    /// store (xAPIC) or one `wrmsr` (x2APIC).
    #[inline(always)]
    pub fn eoi(&self) {
        self.regs.eoi();
    }

    /// `ioapic_ack_level`'s local half for a level-triggered I/O APIC
    /// interrupt on `vector`: read `TMR` for it, EOI, and return whether
    /// the I/O APIC also needs an explicit EOI because the interrupt
    /// arrived as edge (the 82093AA erratum, or an interrupt forwarded by
    /// IPI), in which case the broadcast EOI did not clear remote IRR.
    /// Follow a `true` with [`IoApic::eoi`](crate::IoApic::eoi).
    #[inline]
    pub fn eoi_level(&self, vector: u8) -> bool {
        let level = self.tmr(vector);
        self.regs.eoi();
        !level
    }

    /// `handle_spurious_interrupt(vector)`: for the spurious vector do
    /// nothing; for a vectored interrupt EOI it if it is in service.
    pub fn handle_spurious(&self, vector: u8) -> Spurious {
        if vector == self.cfg.spurious_vector {
            return Spurious::SpuriousVector;
        }
        if self.isr(vector) {
            self.regs.eoi();
            Spurious::Acked
        } else {
            Spurious::NotPending
        }
    }

    /// `sysvec_error_interrupt`: latch and read `ESR` ("First tickle the
    /// hardware, only then report what went on"), EOI, return the errors
    /// (`ESR_REASONS` names them).
    pub fn handle_error(&self) -> Esr {
        let v = self.read_esr();
        self.regs.eoi();
        v
    }

    /// Latch and read `APIC_ESR` (write first when `maxlvt > 3`, "Due to
    /// the Pentium erratum 3AP").
    pub fn read_esr(&self) -> Esr {
        if self.maxlvt > 3 {
            self.regs.set(APIC_ESR, Esr(0));
        }
        self.regs.get(APIC_ESR)
    }

    #[inline(always)]
    fn bit(&self, base: usize, vector: u8) -> bool {
        let (off, mask) = ir_position(vector);
        self.regs.read32(base + off) & mask != 0
    }
    #[inline]
    fn bits(&self, base: usize) -> [u32; 8] {
        let mut out = [0; APIC_ISR_NR];
        for (i, w) in out.iter_mut().enumerate() {
            *w = self.regs.read32(base + i * 0x10);
        }
        out
    }

    /// Is `vector` requested (`lapic_vector_set_in_irr`)? With interrupts
    /// masked at the CPU this is where a delivered interrupt waits.
    #[inline]
    pub fn irr(&self, vector: u8) -> bool {
        self.bit(APIC_IRR.offset, vector)
    }
    /// Is `vector` in service?
    #[inline]
    pub fn isr(&self, vector: u8) -> bool {
        self.bit(APIC_ISR.offset, vector)
    }
    /// Was `vector` accepted as level-triggered?
    #[inline]
    pub fn tmr(&self, vector: u8) -> bool {
        self.bit(APIC_TMR.offset, vector)
    }
    /// The eight IRR registers.
    pub fn irr_bits(&self) -> [u32; 8] {
        self.bits(APIC_IRR.offset)
    }
    /// The eight ISR registers.
    pub fn isr_bits(&self) -> [u32; 8] {
        self.bits(APIC_ISR.offset)
    }
    /// The eight TMR registers.
    pub fn tmr_bits(&self) -> [u32; 8] {
        self.bits(APIC_TMR.offset)
    }
    /// The highest requested vector (`apic_find_highest_vector` over IRR).
    pub fn highest_requested(&self) -> Option<u8> {
        highest_vector(&self.irr_bits())
    }
    /// `APIC_TASKPRI`.
    pub fn task_priority(&self) -> u8 {
        (self.regs.read32(APIC_TASKPRI.offset) & APIC_TPRI_MASK) as u8
    }
    /// Write `APIC_TASKPRI` (Linux sets it once in `setup_local_APIC`:
    /// "We never change this later on").
    pub fn set_task_priority(&self, tpr: u8) {
        let v = self.regs.read32(APIC_TASKPRI.offset);
        self.regs
            .write32(APIC_TASKPRI.offset, (v & !APIC_TPRI_MASK) | u32::from(tpr));
    }
    /// `APIC_PROCPRI`.
    pub fn processor_priority(&self) -> u8 {
        self.regs.read32(APIC_PROCPRI.offset) as u8
    }
    /// `APIC_SPIV`.
    pub fn spiv(&self) -> Spiv {
        self.regs.get(APIC_SPIV)
    }
    /// Software-enabled (`APIC_SPIV_APIC_ENABLED`)?
    pub fn is_enabled(&self) -> bool {
        self.spiv().is_set(Spiv::APIC_ENABLED)
    }

    /// Give the register interface back.
    pub fn into_regs(self) -> X {
        self.regs
    }
}
