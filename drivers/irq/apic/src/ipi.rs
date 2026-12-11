//! Inter-processor interrupts.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`LocalApic::try_send`] | `__default_send_IPI_dest_field` / `__default_send_IPI_shortcut` (xAPIC), `x2apic_send_IPI` / `__x2apic_send_IPI_shorthand` / `x2apic_send_IPI_self` (x2APIC), without the spin |
//! | [`LocalApic::send`] | the same with `apic_mem_wait_icr_idle_timeout` before it |
//! | [`LocalApic::send_mask`] | `default_send_IPI_mask_sequence_phys`, `default_send_IPI_mask_allbutself_phys` |
//! | [`LocalApic::send_cluster`] | `x2apic_cluster.c` `__x2apic_send_IPI_mask` |
//! | [`LocalApic::start_ap`] | `smpboot.c` `wakeup_secondary_cpu_via_init` + `send_init_sequence` |
//! | [`LocalApic::sync_arb_ids`] | `sync_Arb_IDs` |
//!
//! Ordering: an IPI usually tells another CPU to look at memory this CPU
//! just wrote, so every send issues [`Fence::DmaWrite`] first (on x86 the
//! xAPIC's uncached store is ordered after earlier stores, so the fence
//! is a compiler barrier; the x2APIC's `WRMSR` is not, and the transport
//! adds `weak_wrmsr_fence()`).

use hw::{Barrier, Diag, Fence, Sleep, log, wait};

use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::lapic::LocalApic;
use crate::quirks::Quirks;
use crate::regs::{APIC_ESR, APIC_ICR, APIC_SELF_IPI, Esr, Icr};
use crate::transport::Transport;
use crate::wire::cluster::ClusterTargets;
use crate::wire::icr::{Dest, Ipi};
use crate::wire::vector::FIRST_LEGAL_VECTOR;
use crate::wire::{DeliveryMode, Trigger};

impl<X: Transport> LocalApic<X> {
    /// Is the previous IPI still being sent (`APIC_ICR_BUSY`)? Never on an
    /// x2APIC, which has no busy bit. An xAPIC `ICR` reading all ones is
    /// `Error::Gone` (a set busy bit would otherwise be polled until the
    /// bound).
    #[inline(always)]
    pub fn icr_busy(&self) -> Result<bool> {
        let r = self.regs();
        if r.is_x2apic() {
            return Ok(false);
        }
        let v = Icr(r.read32(APIC_ICR.offset));
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(v.is_set(Icr::BUSY))
    }

    /// Send `ipi` now, or `Err(Fault::Busy)` when an xAPIC is still sending the
    /// previous one (Linux would spin in `apic_mem_wait_icr_idle`). One
    /// `ICR` read and one or two stores on an xAPIC; one `WRMSR` on an
    /// x2APIC (a self-IPI there goes through `APIC_SELF_IPI`, as
    /// `x2apic_send_IPI_self` does).
    ///
    /// Rejected: a fixed or lowest-priority vector below 16 (the APIC
    /// would flag "Send illegal vector"), a destination above 255 on an
    /// xAPIC.
    #[inline]
    pub fn try_send<B: Barrier>(&self, b: &B, ipi: Ipi) -> Result<()> {
        if matches!(ipi.mode, DeliveryMode::Fixed | DeliveryMode::LowestPrio)
            && ipi.vector < FIRST_LEGAL_VECTOR
        {
            return Err(Invalid::Vector { vector: ipi.vector }.into());
        }
        if self.icr_busy()? {
            return Err(Fault::Busy.into());
        }
        let r = self.regs();
        b.fence(Fence::DmaWrite);
        if r.is_x2apic() && ipi.dest == Dest::SelfOnly && ipi.mode == DeliveryMode::Fixed {
            r.write32(APIC_SELF_IPI.offset, u32::from(ipi.vector));
            return Ok(());
        }
        if r.write_icr(ipi) {
            Ok(())
        } else {
            Err(Invalid::Dest { id: ipi.dest.id() }.into())
        }
    }

    /// Wait (bounded by `Timeouts::icr_idle`) for the previous IPI to
    /// leave, then send `ipi`.
    pub async fn send<H: Sleep + Barrier + Diag>(&self, hal: &H, ipi: Ipi) -> Result<()> {
        self.wait_icr_idle(hal).await?;
        self.try_send(hal, ipi)
    }

    /// `safe_apic_wait_icr_idle`: poll `APIC_ICR_BUSY` (never set on an
    /// x2APIC) until clear.
    pub async fn wait_icr_idle<H: Sleep + Diag>(&self, hal: &H) -> Result<()> {
        wait::until(
            hal,
            Wait::IcrIdle,
            self.timeouts().icr_idle,
            || match self.icr_busy() {
                Ok(true) => None,
                Ok(false) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }

    /// `default_send_IPI_mask_sequence_phys`: `vector` to each APIC ID in
    /// turn, physical destination, skipping this CPU's when `but_self`
    /// (`..._allbutself_phys`).
    pub async fn send_mask<H: Sleep + Barrier + Diag>(
        &self,
        hal: &H,
        apicids: &[u32],
        vector: u8,
        but_self: bool,
    ) -> Result<()> {
        for &id in apicids {
            if but_self && id == self.id() {
                continue;
            }
            self.send(hal, Ipi::to(Dest::Physical(id), vector)).await?;
        }
        Ok(())
    }

    /// x2APIC cluster mode's `__x2apic_send_IPI_mask`: one logical IPI per
    /// cluster run of `apicids` (sorted input gives one per cluster). The
    /// x2APIC has no busy bit, so this never waits.
    pub fn send_cluster<B: Barrier>(&self, b: &B, apicids: &[u32], vector: u8) -> Result<()> {
        if !self.is_x2apic() {
            return Err(Unsupported::NoX2Apic.into());
        }
        for dest in ClusterTargets::new(apicids) {
            self.try_send(b, Ipi::to(Dest::Logical(dest), vector))?;
        }
        Ok(())
    }

    /// `wakeup_secondary_cpu_via_init`: start the CPU with APIC ID
    /// `apicid` at physical page `start_page` (its `start_eip >> 12`,
    /// below 1 MiB). INIT assert, hold for `init_assert`, INIT de-assert,
    /// then (integrated APICs) two STARTUP IPIs, each followed by the
    /// send check and the `ESR` read Linux does. An unsent IPI is
    /// `Timeout { IcrIdle }` ("APIC never delivered???"); an `ESR` error
    /// other than bit 4 is `Fault::Delivery` ("APIC delivery error").
    pub async fn start_ap<H: Sleep + Barrier + Diag>(
        &self,
        hal: &H,
        apicid: u32,
        start_page: u8,
    ) -> Result<()> {
        let t = *self.timeouts();
        let r = self.regs();
        // An all-ones `ESR` (bits 8..31 reserved) is a departed page, not
        // a delivery error.
        let esr_clear = || {
            if self.maxlvt() > 3 {
                r.set(APIC_ESR, Esr(0));
            }
            self.live(APIC_ESR)
        };
        // send_init_sequence: "Be paranoid about clearing APIC errors."
        if self.is_integrated() {
            esr_clear()?;
        }
        self.try_send(hal, Ipi::init_assert(apicid))?;
        self.wait_icr_idle(hal).await?;
        if !t.init_assert.is_zero() {
            hal.sleep(t.init_assert).await;
        }
        self.try_send(hal, Ipi::init_deassert(apicid))?;
        self.wait_icr_idle(hal).await?;
        hal.fence(Fence::Full);

        let starts = if self.is_integrated() { 2 } else { 0 };
        for n in 1..=starts {
            log!(hal, Debug, "sending STARTUP #{n} to APIC {apicid}");
            esr_clear()?;
            self.try_send(hal, Ipi::startup(apicid, start_page))?;
            hal.sleep(t.sipi_send).await;
            self.wait_icr_idle(hal).await?;
            hal.sleep(t.sipi_accept).await;
            let accept = Esr(esr_clear()?.0 & 0xef);
            if accept.0 != 0 {
                return Err(Fault::Delivery(accept).into());
            }
        }
        Ok(())
    }

    /// `sync_Arb_IDs`: on an APIC that is not "modern"
    /// ([`Quirks::LEGACY_APIC`]), broadcast a level INIT de-assert to
    /// resynchronise the arbitration IDs. Nothing otherwise.
    pub async fn sync_arb_ids<H: Sleep + Barrier + Diag>(&self, hal: &H) -> Result<()> {
        if !self.quirks().contains(Quirks::LEGACY_APIC) {
            return Ok(());
        }
        self.wait_icr_idle(hal).await?;
        log!(hal, Debug, "synchronizing Arb IDs");
        self.try_send(
            hal,
            Ipi {
                vector: 0,
                mode: DeliveryMode::Init,
                dest: Dest::All,
                trigger: Trigger::Level,
                assert: false,
            },
        )
    }
}
