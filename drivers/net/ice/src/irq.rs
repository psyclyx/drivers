//! Interrupts (Linux `ice_main.c` `ice_misc_intr()`, `ice_ena_misc_vector()`,
//! `ice_ena_ctrlq_interrupts()`, `ice_req_irq_msix_misc()`; `ice.h`
//! `ice_irq_dynamic_ena()`; `ice_base.c` `ice_cfg_txq_interrupt()`,
//! `ice_cfg_rxq_interrupt()`, `ice_cfg_itr()`, `ice_cfg_itr_gran()`).
//!
//! The E800 interrupts through MSI-X only. One "misc" vector carries the
//! "other" causes (`PFINT_OICR`) and the control queues (`PFINT_FW_CTL`,
//! `PFINT_MBX_CTL`), which have no cause bit: an interrupt on the misc
//! vector always means "look at the control queues". Queue vectors carry
//! queue causes routed by `QINT_TQCTL`/`QINT_RQCTL`; they have no status
//! register to read, so their handler just polls its rings.
//!
//! [`IrqHandle::take_irq`] reads (and so clears) `PFINT_OICR` and returns
//! plain data with no `hal`; the owner applies it with
//! [`Controller::on_irq`](crate::ctrl::Controller::on_irq) and re-arms
//! with [`IrqHandle::rearm`].

use hw::Mmio;

use crate::regs::{DynCtl, GLGEN_RSTAT, Oicr, PFINT_OICR, PFINT_OICR_ENA, Rstat, glint_dyn_ctl};

/// `ICE_ITR_NONE`: "don't update" in `GLINT_DYN_CTL.ITR_INDX`.
pub const ITR_NONE: u32 = 3;
/// `ICE_RX_ITR` (`ICE_IDX_ITR0`).
pub const RX_ITR: u32 = 0;
/// `ICE_TX_ITR` (`ICE_IDX_ITR1`).
pub const TX_ITR: u32 = 1;
/// `ICE_ITR_20K`: the default rate, in microseconds.
pub const ITR_20K: u32 = 50;
/// `ICE_ITR_GRAN_S`: ITR registers count 2 µs units.
pub const ITR_GRAN_S: u32 = 1;
/// `ICE_ITR_GRAN_US`.
pub const ITR_GRAN_US: u32 = 1 << ITR_GRAN_S;
/// `ICE_ITR_MASK`.
pub const ITR_MASK: u32 = 0x1FFE;

/// The `GLINT_ITR` value for an interval in microseconds
/// (`ITR_REG_ALIGN(itr) >> ICE_ITR_GRAN_S`).
#[must_use]
pub const fn itr_reg(usecs: u32) -> u32 {
    (usecs & ITR_MASK) >> ITR_GRAN_S
}

/// `ice_irq_dynamic_ena()`: enable, clear the pending bit, update no ITR.
#[must_use]
pub const fn dyn_ena() -> DynCtl {
    DynCtl(0)
        .with(DynCtl::INTENA, 1)
        .with(DynCtl::CLEARPBA, 1)
        .with(DynCtl::ITR_INDX, ITR_NONE)
}

/// `ice_ena_misc_vector()`'s write: software ITR index 0, `INTENA` untouched.
#[must_use]
pub const fn dyn_misc_init() -> DynCtl {
    DynCtl(0)
        .with(DynCtl::SW_ITR_INDX, 3)
        .with(DynCtl::INTENA_MSK, 1)
}

/// `GLGEN_RSTAT.RESET_TYPE` (`enum ice_reset_req`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ResetType {
    /// Core reset.
    Core,
    /// Global reset.
    Global,
    /// Embedded processor (firmware) reset.
    Empr,
    /// A value Linux calls invalid.
    Other(u32),
}

impl ResetType {
    /// From `RESET_TYPE`.
    #[must_use]
    pub const fn from_field(v: u32) -> Self {
        match v {
            1 => Self::Core,
            2 => Self::Global,
            3 => Self::Empr,
            n => Self::Other(n),
        }
    }
}

/// What one misc interrupt found: plain data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// `PFINT_OICR` as read (now clear).
    pub oicr: Oicr,
    /// `PFINT_OICR_ENA`.
    pub enabled: Oicr,
    /// `GLGEN_RSTAT.RESET_TYPE`, read when `GRST` is set.
    pub reset: Option<ResetType>,
    /// The device is gone (`PFINT_OICR` read all ones).
    pub gone: bool,
}

/// The register handle and misc vector, for the interrupt context.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    misc: u16,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle for the misc vector `misc` (function-relative).
    pub const fn new(regs: M, misc: u16) -> Self {
        Self { regs, misc }
    }

    /// The misc vector.
    #[must_use]
    pub const fn misc_vector(&self) -> u16 {
        self.misc
    }

    /// `ice_misc_intr()`'s reads: `PFINT_OICR` (read to clear),
    /// `PFINT_OICR_ENA`, and the reset type on a reset warning.
    #[must_use]
    pub fn take_irq(&self) -> Irq {
        let oicr = self.regs.read(PFINT_OICR);
        if oicr.is_all_ones() {
            return Irq {
                oicr: Oicr(0),
                enabled: Oicr(0),
                reset: None,
                gone: true,
            };
        }
        let enabled = self.regs.read(PFINT_OICR_ENA);
        let reset = oicr
            .is_set(Oicr::GRST)
            .then(|| ResetType::from_field(self.regs.read(GLGEN_RSTAT).get(Rstat::RESET_TYPE)));
        Irq {
            oicr,
            enabled,
            reset,
            gone: false,
        }
    }

    /// `ice_irq_dynamic_ena()` on the misc vector.
    pub fn rearm(&self) {
        self.regs
            .write(glint_dyn_ctl(usize::from(self.misc)), dyn_ena());
    }

    /// `ice_irq_dynamic_ena()` on a queue vector (after its rings are polled).
    pub fn rearm_vector(&self, vector: u16) {
        self.regs
            .write(glint_dyn_ctl(usize::from(vector)), dyn_ena());
    }
}

/// What the owner does with an [`Irq`] (`ice_misc_intr()`'s decisions).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqEvents {
    /// Look at the control queues (`ICE_ADMINQ_EVENT_PENDING`, always set).
    pub control_queues: bool,
    /// A reset warning: rebuild after it (`ICE_RESET_OICR_RECV`).
    pub reset: Option<ResetType>,
    /// Malicious driver detection (`ICE_MDD_EVENT_PENDING`).
    pub mdd: bool,
    /// A VF reset (`ICE_VFLR_EVENT_PENDING`).
    pub vflr: bool,
    /// An RDMA/HMC critical error (`ICE_AUX_ERR_PENDING`).
    pub aux_error: bool,
    /// A PCI exception or ECC error nothing handled: reset the PF
    /// (`ICE_PFR_REQ`).
    pub pf_reset_needed: bool,
    /// The device is gone.
    pub gone: bool,
}

/// `ice_misc_intr()`: classify an interrupt's causes.
#[must_use]
pub fn classify(irq: &Irq) -> IrqEvents {
    let o = irq.oicr;
    let mut ena = irq.enabled.0;
    let mut ev = IrqEvents {
        control_queues: !irq.gone,
        reset: None,
        mdd: false,
        vflr: false,
        aux_error: false,
        pf_reset_needed: false,
        gone: irq.gone,
    };
    if o.is_set(Oicr::SWINT) {
        ena &= !Oicr::SWINT.mask();
    }
    if o.is_set(Oicr::MAL_DETECT) {
        ena &= !Oicr::MAL_DETECT.mask();
        ev.mdd = true;
    }
    if o.is_set(Oicr::VFLR) {
        ena &= !Oicr::VFLR.mask();
        ev.vflr = true;
    }
    if o.is_set(Oicr::GRST) {
        ena &= !Oicr::GRST.mask();
        ev.reset = irq.reset;
    }
    if o.is_set(Oicr::TSYN_TX) {
        ena &= !Oicr::TSYN_TX.mask();
    }
    if o.is_set(Oicr::TSYN_EVNT) {
        ena &= !Oicr::TSYN_EVNT.mask();
    }
    let aux = Oicr::PE_CRITERR.mask() | Oicr::HMC_ERR.mask() | Oicr::PE_PUSH.mask();
    if o.0 & aux != 0 {
        ev.aux_error = true;
        ena &= !aux;
    }
    let left = o.0 & ena;
    if left & (Oicr::PCI_EXCEPTION.mask() | Oicr::ECC_ERR.mask()) != 0 {
        ev.pf_reset_needed = true;
    }
    ev
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn misc_classification_follows_ice_misc_intr() {
        let ena = Oicr(crate::regs::OICR_ENA_DEFAULT);
        let irq = Irq {
            oicr: Oicr(0).with(Oicr::GRST, 1).with(Oicr::ECC_ERR, 1),
            enabled: ena,
            reset: Some(ResetType::Core),
            gone: false,
        };
        let e = classify(&irq);
        assert!(e.control_queues && e.pf_reset_needed);
        assert_eq!(e.reset, Some(ResetType::Core));
        let mdd = classify(&Irq {
            oicr: Oicr(0).with(Oicr::MAL_DETECT, 1),
            ..irq
        });
        assert!(mdd.mdd && !mdd.pf_reset_needed && mdd.reset.is_none());
        assert_eq!(itr_reg(ITR_20K), 25);
        assert_eq!(dyn_ena().0, 0x1B);
    }
}
