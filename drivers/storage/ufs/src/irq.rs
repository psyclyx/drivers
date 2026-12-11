//! The interrupt context: a register-only [`IrqHandle`] whose
//! [`take_irq`](IrqHandle::take_irq) reads and acknowledges `IS` (and, for
//! a UIC error, the UIC error code registers, which clear on read) and
//! returns a plain [`Irq`]. It takes no `hal`, so it cannot log or wait;
//! it holds no driver state, so it never contends with a control
//! operation holding the [`Controller`](crate::ctrl::Controller).
//!
//! ```text
//!   IRQ:     irq = handle.take_irq()
//!            if irq.transfers_done(): drain the list / queues (MCQ: q.ack_cq_events())
//!            if irq.uic_event() or irq.errors(): wake the control task
//!   control: if ctrl.on_irq(irq) { ctrl.err_handler(..).await }
//! ```
//!
//! Linux `ufshcd_intr()` → `ufshcd_sl_intr()` → `ufshcd_check_errors()`.

use hw::Mmio;

use crate::eh::UicErrors;
use crate::regs::{self, Intr, REG_INTERRUPT_STATUS};

/// Bits the waiting control operation consumes itself: UIC command
/// completion and the power-mode status bits
/// ([`uic_command`](crate::ctrl::Controller::uic_command) and
/// [`uic_pwr_ctrl`](crate::ctrl::Controller::uic_pwr_ctrl) poll and
/// acknowledge them; Linux completes them from the interrupt).
pub const CONTROL_PATH_BITS: u32 = regs::UIC_COMMAND_COMPL | regs::UFSHCD_UIC_PWR_MASK;

/// What one interrupt reported: `IS` as read, and the UIC error codes if
/// `IS.UE` was set. `Copy`, no references: hand it to whichever context
/// applies it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Irq {
    /// `IS` as read (before acknowledging).
    pub is: Intr,
    /// The five UIC error code registers, read (and so cleared) when
    /// `IS.UE` was set.
    pub uic: Option<UicErrors>,
}

impl Irq {
    /// Nothing was pending (a shared line, or a spurious interrupt).
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.is.0 == 0
    }
    /// The controller left the bus (`IS` read all ones).
    #[inline]
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        self.is.0 == u32::MAX
    }
    /// Transfer requests completed (`UTRCS`, or the MCQ `CQES`): the data
    /// path should drain completions.
    #[inline]
    #[must_use]
    pub const fn transfers_done(&self) -> bool {
        self.is.0 & (regs::UTP_TRANSFER_REQ_COMPL | regs::MCQ_CQ_EVENT_STATUS) != 0
    }
    /// Task management requests completed (`UTMRCS`).
    #[inline]
    #[must_use]
    pub const fn tasks_done(&self) -> bool {
        self.is.0 & regs::UTP_TASK_REQ_COMPL != 0
    }
    /// A UIC command or power-mode change finished: a control operation
    /// is waiting for it (the bits are left in `IS` for it).
    #[inline]
    #[must_use]
    pub const fn uic_event(&self) -> bool {
        self.is.0 & CONTROL_PATH_BITS != 0
    }
    /// Error bits (`UFSHCD_ERROR_MASK`): apply with
    /// [`Controller::on_irq`](crate::ctrl::Controller::on_irq).
    #[inline]
    #[must_use]
    pub const fn errors(&self) -> bool {
        self.is.0 & regs::UFSHCD_ERROR_MASK != 0
    }
}

/// Read `IS`, acknowledge the bits in `ack` that are set, and read the UIC
/// error codes for `UE`.
#[inline]
pub(crate) fn take<M: Mmio>(mmio: &M, ack: u32) -> Irq {
    let is: Intr = mmio.read(REG_INTERRUPT_STATUS);
    if is.is_all_ones() {
        return Irq { is, uic: None };
    }
    let a = is.0 & ack;
    if a != 0 {
        mmio.write(REG_INTERRUPT_STATUS, Intr(a));
    }
    let uic = (is.0 & regs::UIC_ERROR != 0).then(|| UicErrors::read(mmio));
    Irq { is, uic }
}

/// The interrupt side of a controller: a register handle. `Clone`; make
/// one per interrupt context with
/// [`Controller::irq_handle`](crate::ctrl::Controller::irq_handle).
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    mmio: M,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over `mmio` (BAR 0).
    pub const fn new(mmio: M) -> Self {
        Self { mmio }
    }

    /// Read and acknowledge `IS` (all bits but [`CONTROL_PATH_BITS`]),
    /// reading the UIC error codes for `UE` (`ufshcd_intr()`,
    /// `ufshcd_update_uic_error()`'s register reads). Sync, bounded, no
    /// logging.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        take(&self.mmio, !CONTROL_PATH_BITS)
    }

    /// `IS` without acknowledging anything.
    #[inline]
    #[must_use]
    pub fn irq_status(&self) -> Intr {
        self.mmio.read(REG_INTERRUPT_STATUS)
    }
}
