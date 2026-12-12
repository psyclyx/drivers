//! Interrupts: the "other causes" register `PFINT_ICR0`, the per-queue
//! cause lists, the per-vector enables, and the interrupt context's handle
//! (Linux `i40e_main.c`: `i40e_enable_misc_int_causes()`,
//! `i40e_setup_misc_vector()`, `i40e_vsi_configure_msix()`,
//! `i40e_configure_msi_and_legacy()`, `i40e_irq_dynamic_enable_icr0()`,
//! `i40e_irq_dynamic_enable()`, `i40e_vsi_disable_irq()`, `i40e_intr()`).
//!
//! Each MSI-X vector `n >= 1` has a linked list of queue causes: its head
//! in `PFINT_LNKLSTN(n - 1)`, each `QINT_RQCTL`/`QINT_TQCTL` naming the
//! vector and the next cause. Vector 0 (the misc vector) takes the
//! `ICR0` causes; in MSI/legacy mode queue pair 0 rides on it too
//! (`ICR0.QUEUE_0`).

use hw::Mmio;

use crate::regs::{
    DynCtl, GLGEN_RSTAT, Icr0, Lnklst, PFHMC_ERRORDATA, PFHMC_ERRORINFO, PFINT_DYN_CTL0,
    PFINT_ICR0, PFINT_ICR0_ENA, QUEUE_END_OF_LIST, Qint, Rstat, pfint_dyn_ctln,
};

/// How the caller wired interrupts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntMode {
    /// INTx: an `ICR0` without `INTEVENT` is "not ours".
    Legacy,
    /// MSI: one vector, as legacy.
    Msi,
    /// MSI-X: vector 0 for other causes, vectors `1..=n` for queue pairs.
    MsiX,
}

/// `I40E_RX_ITR` (`I40E_IDX_ITR0`).
pub const RX_ITR: u32 = 0;
/// `I40E_TX_ITR` (`I40E_IDX_ITR1`).
pub const TX_ITR: u32 = 1;
/// `I40E_SW_ITR` (`I40E_IDX_ITR2`).
pub const SW_ITR: usize = 2;
/// `I40E_ITR_NONE`: "no ITR update" in a `DYN_CTL` write.
pub const ITR_NONE: u32 = 3;
/// `I40E_QUEUE_TYPE_RX`.
pub const QUEUE_TYPE_RX: u32 = 0;
/// `I40E_QUEUE_TYPE_TX`.
pub const QUEUE_TYPE_TX: u32 = 1;
/// `I40E_ITR_20K`: the default Rx and Tx interval (in µs; the register
/// takes it halved, 2 µs units).
pub const ITR_20K: u32 = 50;
/// `I40E_ITR_8K`: the misc vector's interval.
pub const ITR_8K: u32 = 122;

/// `i40e_enable_misc_int_causes()`'s mask (without iWARP and PTP).
pub const ICR0_ENA_DEFAULT: Icr0 = Icr0(
    (1 << 16) // ECC_ERR
        | (1 << 19) // MAL_DETECT
        | (1 << 20) // GRST
        | (1 << 21) // PCI_EXCEPTION
        | (1 << 22) // GPIO
        | (1 << 26) // HMC_ERR
        | (1 << 29) // VFLR
        | (1 << 30), // ADMINQ
);

/// `i40e_irq_dynamic_enable_icr0()` / `i40e_irq_dynamic_enable()`:
/// enable, clear the pending bit, no ITR update.
#[inline]
#[must_use]
pub const fn dyn_ctl_enable() -> DynCtl {
    DynCtl(1 | (1 << 1) | (ITR_NONE << 3))
}

/// `i40e_irq_dynamic_disable_icr0()`: `ITR_NONE` only.
#[inline]
#[must_use]
pub const fn dyn_ctl0_disable() -> DynCtl {
    DynCtl(ITR_NONE << 3)
}

/// `QINT_RQCTL` for an Rx queue on `vector` whose list continues with Tx
/// queue `next_tx` (`i40e_vsi_configure_msix()`, `I40E_QINT_RQCTL_VAL`).
#[inline]
#[must_use]
pub const fn rqctl(vector: u32, next_tx: u32) -> Qint {
    Qint(
        (1 << 30)
            | (RX_ITR << 11)
            | (vector & 0xFF)
            | ((next_tx & 0x7FF) << 16)
            | (QUEUE_TYPE_TX << 27),
    )
}

/// `QINT_TQCTL` for a Tx queue on `vector` whose list continues with Rx
/// queue `next_rx`, or ends (`None`: `I40E_QUEUE_END_OF_LIST`).
#[inline]
#[must_use]
pub const fn tqctl(vector: u32, next_rx: Option<u32>) -> Qint {
    let next = match next_rx {
        Some(q) => q & 0x7FF,
        None => QUEUE_END_OF_LIST,
    };
    Qint((1 << 30) | (TX_ITR << 11) | (vector & 0xFF) | (next << 16) | (QUEUE_TYPE_RX << 27))
}

/// A list head naming Rx queue `q` (`FIRSTQ_TYPE` 0), or the empty list.
#[inline]
#[must_use]
pub const fn lnklst(first_rx: Option<u32>) -> Lnklst {
    match first_rx {
        Some(q) => Lnklst(q & 0x7FF),
        None => Lnklst(QUEUE_END_OF_LIST),
    }
}

/// `enum i40e_reset_type` (`GLGEN_RSTAT.RESET_TYPE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetType {
    /// `I40E_RESET_POR`.
    Por,
    /// `I40E_RESET_CORER`.
    Corer,
    /// `I40E_RESET_GLOBR`.
    Globr,
    /// `I40E_RESET_EMPR`.
    Empr,
}

impl ResetType {
    /// From `RESET_TYPE`.
    #[inline]
    #[must_use]
    pub const fn from_bits(b: u32) -> Self {
        match b & 3 {
            0 => Self::Por,
            1 => Self::Corer,
            2 => Self::Globr,
            _ => Self::Empr,
        }
    }
}

/// What an `ICR0` read means (the branches of `i40e_intr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// `INTEVENT`: something fired (clear on a shared line: not ours).
    pub asserted: bool,
    /// Queue pair 0's cause in MSI/legacy mode: poll the rings.
    pub queue_0: bool,
    /// Admin receive queue event: run [`Controller::service`](crate::ctrl::Controller::service).
    pub adminq: bool,
    /// Malicious driver detection (`__I40E_MDD_EVENT_PENDING`).
    pub mdd: bool,
    /// A VF reset (`__I40E_VFLR_EVENT_PENDING`).
    pub vflr: bool,
    /// A global reset was requested (`__I40E_RESET_INTR_RECEIVED`), and
    /// its kind.
    pub reset: Option<ResetType>,
    /// An HMC error: `(PFHMC_ERRORINFO, PFHMC_ERRORDATA)`.
    pub hmc_error: Option<(u32, u32)>,
    /// Time sync.
    pub timesync: bool,
    /// A software interrupt (or `INTEVENT` with no cause bits).
    pub swint: bool,
    /// An unexpected critical cause (`PE_CRITERR`, `PCI_EXCEPTION`,
    /// `ECC_ERR`): Linux requests a PF reset.
    pub pf_reset_requested: bool,
    /// Causes that fired without a handler, now masked.
    pub unexpected: Icr0,
    /// The raw `ICR0`.
    pub icr0: Icr0,
}

/// `i40e_intr()`'s decision on one `ICR0` read: the decoded causes and
/// the `ICR0_ENA` to write back (causes whose work is deferred to the
/// service task are masked until it re-enables them; unexpected ones
/// are masked for good).
#[inline]
#[must_use]
pub fn decide(icr0: Icr0, ena: Icr0) -> (Irq, Icr0) {
    let mut irq = Irq {
        icr0,
        ..Irq::default()
    };
    let mut ena = ena.0;
    if !icr0.is_set(Icr0::INTEVENT) {
        return (irq, Icr0(ena));
    }
    irq.asserted = true;
    let mut icr = icr0.0;
    if icr & !1 == 0 || icr0.is_set(Icr0::SWINT) {
        irq.swint = true;
    }
    irq.queue_0 = icr0.is_set(Icr0::QUEUE_0);
    if icr0.is_set(Icr0::ADMINQ) {
        ena &= !Icr0::ADMINQ.mask();
        irq.adminq = true;
    }
    if icr0.is_set(Icr0::MAL_DETECT) {
        ena &= !Icr0::MAL_DETECT.mask();
        irq.mdd = true;
    }
    if icr0.is_set(Icr0::VFLR) {
        ena &= !Icr0::VFLR.mask();
        irq.vflr = true;
    }
    if icr0.is_set(Icr0::GRST) {
        ena &= !Icr0::GRST.mask();
        irq.reset = Some(ResetType::Por);
    }
    if icr0.is_set(Icr0::HMC_ERR) {
        icr &= !Icr0::HMC_ERR.mask();
        irq.hmc_error = Some((0, 0));
    }
    if icr0.is_set(Icr0::TIMESYNC) {
        icr &= !Icr0::TIMESYNC.mask();
        irq.timesync = true;
    }
    let remaining = icr & ena;
    if remaining != 0 {
        let crit = Icr0::PE_CRITERR.mask() | Icr0::PCI_EXCEPTION.mask() | Icr0::ECC_ERR.mask();
        irq.pf_reset_requested = remaining & crit != 0;
        irq.unexpected = Icr0(remaining);
        ena &= !remaining;
    }
    (irq, Icr0(ena))
}

/// The interrupt context's handle: a register handle, no controller state
/// and no `hal`.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    mode: IntMode,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over BAR0.
    #[must_use]
    pub const fn new(regs: M, mode: IntMode) -> Self {
        Self { regs, mode }
    }

    /// The wiring.
    #[must_use]
    pub const fn mode(&self) -> IntMode {
        self.mode
    }

    /// `i40e_intr()` up to "re-enable interrupt causes": read `ICR0`
    /// (clearing it) and `ICR0_ENA`, mask the causes [`decide`] defers,
    /// read the reset type on `GRST` and the HMC error registers on
    /// `HMC_ERR`. Does not re-arm the vector ([`rearm`](Self::rearm)).
    /// An all-ones read (the device is gone) is reported as not
    /// asserted and nothing is written.
    pub fn take_irq(&self) -> Irq {
        let icr0 = self.regs.read(PFINT_ICR0);
        if icr0.0 == u32::MAX {
            return Irq::default();
        }
        let ena = self.regs.read(PFINT_ICR0_ENA);
        let (mut irq, ena) = decide(icr0, ena);
        if irq.reset.is_some() {
            let r: Rstat = self.regs.read(GLGEN_RSTAT);
            irq.reset = Some(ResetType::from_bits(r.get(Rstat::RESET_TYPE)));
        }
        if irq.hmc_error.is_some() {
            irq.hmc_error = Some((
                self.regs.read(PFHMC_ERRORINFO),
                self.regs.read(PFHMC_ERRORDATA),
            ));
        }
        self.regs.write(PFINT_ICR0_ENA, ena);
        irq
    }

    /// `i40e_irq_dynamic_enable_icr0()`: re-arm the misc vector.
    pub fn rearm(&self) {
        self.regs.write(PFINT_DYN_CTL0, dyn_ctl_enable());
    }

    /// `i40e_irq_dynamic_enable()`: re-arm queue vector `vector` (`>= 1`,
    /// MSI-X only).
    pub fn rearm_vector(&self, vector: u16) {
        if vector >= 1 {
            self.regs
                .write(pfint_dyn_ctln(usize::from(vector - 1)), dyn_ctl_enable());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn values_match_linux_macros() {
        assert_eq!(dyn_ctl_enable().0, 0x1B);
        assert_eq!(rqctl(1, 0).0, 0x4000_0000 | 1 | (1 << 27));
        assert_eq!(
            tqctl(1, None).0,
            0x4000_0000 | (1 << 11) | 1 | (0x7FF << 16)
        );
        assert_eq!(lnklst(None).0, 0x7FF);
        assert_eq!(ICR0_ENA_DEFAULT.0, 0x6479_0000);
    }

    #[test]
    fn not_ours_without_intevent() {
        let (irq, ena) = decide(Icr0(Icr0::ADMINQ.mask()), ICR0_ENA_DEFAULT);
        assert!(!irq.asserted && !irq.adminq);
        assert_eq!(ena, ICR0_ENA_DEFAULT);
    }

    #[test]
    fn adminq_is_masked_until_serviced() {
        let icr = Icr0(1 | Icr0::ADMINQ.mask() | Icr0::QUEUE_0.mask());
        let (irq, ena) = decide(icr, ICR0_ENA_DEFAULT);
        assert!(irq.asserted && irq.adminq && irq.queue_0 && !irq.swint);
        assert!(!ena.is_set(Icr0::ADMINQ));
        assert!(ena.is_set(Icr0::GRST));
    }

    #[test]
    fn critical_causes_request_a_pf_reset() {
        let icr = Icr0(1 | Icr0::PCI_EXCEPTION.mask());
        let (irq, ena) = decide(icr, ICR0_ENA_DEFAULT);
        assert!(irq.pf_reset_requested);
        assert!(!ena.is_set(Icr0::PCI_EXCEPTION));
        let (irq, _) = decide(Icr0(1), ICR0_ENA_DEFAULT);
        assert!(irq.swint);
    }

    proptest! {
        #[test]
        fn decide_only_ever_masks(icr in any::<u32>(), ena in any::<u32>()) {
            let (_, out) = decide(Icr0(icr), Icr0(ena));
            prop_assert_eq!(out.0 & !ena, 0);
            if icr & 1 == 0 {
                prop_assert_eq!(out.0, ena);
            }
        }
    }
}
