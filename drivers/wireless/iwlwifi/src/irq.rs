//! Interrupt causes as data (`rx.c` `iwl_pcie_irq_handler()`,
//! `iwl_pcie_irq_msix_handler()`, `iwl_pcie_int_cause_ict()`;
//! `internal.h` `iwl_pcie_clear_irq()`).
//!
//! The NIC reports causes in one of two ways:
//!
//! * **MSI-X**: the FH and HW cause registers, write-one-to-clear, one
//!   vector per RX queue plus a default vector for everything else.
//! * **MSI / INTx**: `CSR_INT`, optionally mirrored by the device into the
//!   ICT table in host memory ([`Ict`]) so the handler need not read a
//!   register.
//!
//! [`IrqHandle::take_irq`] reads and acknowledges and returns an [`Irq`]:
//! plain data the owner applies ([`Controller::on_irq`](crate::ctrl::Controller::on_irq))
//! or hands to the RX queue named in it.

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio};

use crate::error::FwError;
use crate::regs::{
    CSR_FH_INT_RX_MASK, CSR_FH_INT_STATUS, CSR_FH_INT_TX_MASK, CSR_INT, CSR_INT_MASK,
    CSR_MSIX_AUTOMASK_ST_AD, CSR_MSIX_FH_INT_CAUSES_AD, CSR_MSIX_HW_INT_CAUSES_AD, CsrInt, MsixFh,
    MsixHw,
};
use crate::wire::fw_error::is_hw_error_value;

/// The interrupt mechanism the caller set up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntMode {
    /// MSI-X with the IVAR table programmed (`trans_pcie->msix_enabled`).
    MsiX,
    /// MSI or INTx through `CSR_INT` (and the ICT table when the caller
    /// gives one).
    Msi,
}

/// `MSIX_FH_INT_CAUSES_DATA_QUEUE`: the RX queue causes, which Linux does
/// not acknowledge in the default vector's handler (their own vectors'
/// automask does).
pub const MSIX_FH_INT_CAUSES_DATA_QUEUE: u32 = 0xffff;

/// What one interrupt reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// `CSR_INT` (MSI/INTx; zero under MSI-X).
    pub inta: u32,
    /// `CSR_MSIX_FH_INT_CAUSES_AD` (MSI-X).
    pub fh: u32,
    /// `CSR_MSIX_HW_INT_CAUSES_AD` (MSI-X).
    pub hw: u32,
    /// The cause register read all ones (or a hardware error value): the
    /// device is gone ("HARDWARE GONE??").
    pub gone: bool,
    /// Bz-and-later `SW_ERR` bit position.
    pub sw_err_bz: bool,
}

impl Irq {
    /// Nothing of ours (`IRQ_NONE`).
    #[must_use]
    pub const fn is_none(&self) -> bool {
        self.inta == 0 && self.fh == 0 && self.hw == 0 && !self.gone
    }
    /// `ALIVE`: the firmware initialised; on gen2 the RX free ring can now
    /// be restocked.
    #[must_use]
    pub const fn alive(&self) -> bool {
        self.inta & (1 << 0) != 0 || self.hw & (1 << 0) != 0
    }
    /// RX work on queue `q` (`FH_RX`/`SW_RX`/`RX_PERIODIC` for queue 0
    /// under MSI; the queue's FH cause under MSI-X).
    #[must_use]
    pub const fn rx(&self, q: u8) -> bool {
        if q == 0 && self.inta & ((1 << 31) | (1 << 3) | (1 << 28)) != 0 {
            return true;
        }
        q < 16 && self.fh & (1 << q) != 0
    }
    /// A firmware or hardware failure, if any, in Linux's order of
    /// precedence.
    #[must_use]
    pub const fn fw_error(&self) -> Option<FwError> {
        let sw_err_hw = if self.sw_err_bz { 1 << 5 } else { 1 << 25 };
        if self.inta & (1 << 29) != 0 || self.hw & (1 << 29) != 0 {
            Some(FwError::HwError)
        } else if self.hw & (1 << 3) != 0 {
            Some(FwError::TopFatal)
        } else if self.inta & (1 << 25) != 0 || self.hw & sw_err_hw != 0 {
            Some(FwError::SwError)
        } else if self.fh & (1 << 21) != 0 {
            Some(FwError::FhError)
        } else {
            None
        }
    }
    /// The RF-kill switch toggled.
    #[must_use]
    pub const fn rf_kill(&self) -> bool {
        self.inta & (1 << 7) != 0 || self.hw & (1 << 7) != 0
    }
    /// Critical temperature.
    #[must_use]
    pub const fn ct_kill(&self) -> bool {
        self.inta & (1 << 6) != 0 || self.hw & (1 << 6) != 0
    }
    /// The reset handshake finished (`RESET_DONE`).
    #[must_use]
    pub const fn reset_done(&self) -> bool {
        self.inta & (1 << 2) != 0 || self.hw & (1 << 2) != 0
    }
    /// The NIC woke up: re-publish write pointers (`WAKEUP`).
    #[must_use]
    pub const fn wakeup(&self) -> bool {
        self.inta & (1 << 1) != 0 || self.hw & (1 << 1) != 0
    }
    /// A firmware chunk load finished (`FH_TX` / `D2S_CH0`).
    #[must_use]
    pub const fn load_done(&self) -> bool {
        self.inta & (1 << 27) != 0 || self.fh & (1 << 16) != 0
    }
}

/// `iwl_pcie_int_cause_ict()`'s fold of the ICT entries into `CSR_INT`
/// layout: entries hold bits 0-7 and 24-31 of `CSR_INT` in their low 16
/// bits; bit 15 (RX) is lost under coalescing, so bits 18/19 set it too;
/// an all-ones fold is ignored.
#[must_use]
pub const fn ict_to_inta(collected: u32) -> u32 {
    if collected == 0xffff_ffff {
        return 0;
    }
    let mut val = collected;
    if val & 0xC0000 != 0 {
        val |= 0x8000;
    }
    (0xff & val) | ((0xff00 & val) << 16)
}

/// The ICT table: 4 KiB of `__le32` entries the device appends causes to
/// (`ICT_SIZE`, `ICT_COUNT`), owned by the interrupt context.
#[derive(Debug)]
pub struct Ict<D> {
    buf: D,
    index: u32,
}

/// `ICT_SIZE`.
pub const ICT_SIZE: usize = 4096;
/// `ICT_COUNT`.
pub const ICT_COUNT: u32 = (ICT_SIZE / 4) as u32;

impl<D: DmaBuffer> Ict<D> {
    /// A table over `buf` (4 KiB, 4 KiB aligned: the register takes the
    /// address `>> 12`). Touches nothing.
    pub fn new(buf: D) -> Result<Self, crate::error::Invalid> {
        if buf.len() < ICT_SIZE {
            return Err(crate::error::Invalid::BufferTooSmall {
                need: ICT_SIZE,
                have: buf.len(),
            });
        }
        if !buf.bus_addr().is_aligned(ICT_SIZE as u64) {
            return Err(crate::error::Invalid::BufferMisaligned {
                align: ICT_SIZE as u64,
            });
        }
        Ok(Self { buf, index: 0 })
    }
    /// The table's bus address.
    #[must_use]
    pub fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    /// `iwl_pcie_reset_ict()`'s memory half: zero the table, index 0. The
    /// controller then programs `CSR_DRAM_INT_TBL_REG`
    /// ([`Controller::enable_ict`](crate::ctrl::Controller::enable_ict)).
    pub fn reset(&mut self) {
        self.buf.zero(0, ICT_SIZE);
        self.buf.sync_for_device(0, ICT_SIZE);
        self.index = 0;
    }
    /// `iwl_pcie_int_cause_ict()`: OR the entries from the current index up
    /// to the first zero, zeroing them; returns the fold (0: nothing).
    pub fn take<B: Barrier + ?Sized>(&mut self, b: &B) -> u32 {
        let mut val = 0u32;
        loop {
            let off = self.index as usize * 4;
            self.buf.sync_for_cpu(off, 4);
            let read = self.buf.read_u32_le(off);
            if read == 0 {
                break;
            }
            b.fence(Fence::DmaRead);
            val |= read;
            self.buf.write_u32_le(off, 0);
            self.buf.sync_for_device(off, 4);
            self.index = (self.index + 1) & (ICT_COUNT - 1);
            if val == 0xffff_ffff {
                break;
            }
        }
        val
    }
    /// Give the buffer back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

/// The interrupt-context handle: a register handle and the interrupt mode.
/// `Clone`, no `hal`, no driver state.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    pub(crate) regs: M,
    pub(crate) mode: IntMode,
    pub(crate) sw_err_bz: bool,
    /// The FH causes the default vector acknowledges: all but the RX
    /// queues, plus queue 0 when it shares the vector
    /// (`IWL_SHARED_IRQ_NON_RX`).
    pub(crate) fh_ack: u32,
}

impl<M: Mmio> IrqHandle<M> {
    /// The mode.
    #[must_use]
    pub const fn mode(&self) -> IntMode {
        self.mode
    }

    /// `iwl_pcie_isr()`: mask everything (MSI/INTx) so the line drops
    /// until the owner re-enables.
    #[inline]
    pub fn mask(&self) {
        if self.mode == IntMode::Msi {
            self.regs.write(CSR_INT_MASK, CsrInt(0));
        }
    }

    /// Read and acknowledge the causes: under MSI-X the FH (except the RX
    /// queue causes, which their vectors' automask handles) and HW cause
    /// registers; under MSI `CSR_INT` (and the FH status bits behind RX and
    /// load causes). A read of all ones is `gone`.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        match self.mode {
            IntMode::MsiX => {
                let fh = self.regs.read(CSR_MSIX_FH_INT_CAUSES_AD).0;
                let hw = self.regs.read(CSR_MSIX_HW_INT_CAUSES_AD).0;
                if fh == !0 || hw == !0 {
                    return Irq {
                        gone: true,
                        ..Irq::default()
                    };
                }
                self.regs
                    .write(CSR_MSIX_FH_INT_CAUSES_AD, MsixFh(fh & self.fh_ack));
                self.regs.write(CSR_MSIX_HW_INT_CAUSES_AD, MsixHw(hw));
                Irq {
                    fh,
                    hw,
                    sw_err_bz: self.sw_err_bz,
                    ..Irq::default()
                }
            }
            IntMode::Msi => self.ack_inta(self.regs.read(CSR_INT).0),
        }
    }

    /// [`take_irq`](Self::take_irq) with the causes from the ICT table
    /// instead of `CSR_INT` (`trans_pcie->use_ict`).
    #[inline]
    pub fn take_irq_ict<D: DmaBuffer, B: Barrier + ?Sized>(&self, ict: &mut Ict<D>, b: &B) -> Irq {
        self.ack_inta(ict_to_inta(ict.take(b)))
    }

    fn ack_inta(&self, inta: u32) -> Irq {
        if inta == 0 {
            return Irq::default();
        }
        if inta == !0 || is_hw_error_value(inta) {
            return Irq {
                gone: true,
                ..Irq::default()
            };
        }
        // linux: write(CSR_INT, inta | ~inta_mask) — every cause outside the
        // enabled set is acknowledged too (the SCD/ICT hardware bugs).
        self.regs
            .write(CSR_INT, CsrInt(inta | !CsrInt::INI_SET_MASK));
        if inta & ((1 << 31) | (1 << 3)) != 0 {
            self.regs.write(CSR_FH_INT_STATUS, CSR_FH_INT_RX_MASK);
        }
        if inta & (1 << 27) != 0 {
            self.regs.write(CSR_FH_INT_STATUS, CSR_FH_INT_TX_MASK);
        }
        Irq {
            inta,
            sw_err_bz: self.sw_err_bz,
            ..Irq::default()
        }
    }

    /// `iwl_pcie_clear_irq()`: re-enable MSI-X vector `vector` after its
    /// handler (its automask bit is write-one-to-clear).
    #[inline]
    pub fn clear_automask(&self, vector: u8) {
        self.regs
            .write(CSR_MSIX_AUTOMASK_ST_AD, 1u32 << (vector & 31));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn msix_take_acks_all_but_data_queues() {
        let mmio = ArrayMmio::<0xc00>::new();
        mmio.set_word(0x2800, (1 << 21) | 0b11);
        mmio.set_word(0x2808, 1 << 25);
        let h = IrqHandle {
            regs: &mmio,
            mode: IntMode::MsiX,
            sw_err_bz: false,
            fh_ack: !MSIX_FH_INT_CAUSES_DATA_QUEUE,
        };
        let i = h.take_irq();
        assert!(i.rx(0) && i.rx(1) && !i.rx(2));
        assert_eq!(i.fw_error(), Some(FwError::SwError));
        // ArrayMmio keeps what was written: the acknowledgement values.
        assert_eq!(mmio.word(0x2800), 1 << 21);
        assert_eq!(mmio.word(0x2808), 1 << 25);
        mmio.set_word(0x2808, !0);
        assert!(h.take_irq().gone);
    }

    #[test]
    fn msi_take_and_bz_sw_err() {
        let mmio = ArrayMmio::<0xc00>::new();
        mmio.set_word(0x008, 1 | (1 << 31));
        let h = IrqHandle {
            regs: &mmio,
            mode: IntMode::Msi,
            sw_err_bz: true,
            fh_ack: !MSIX_FH_INT_CAUSES_DATA_QUEUE,
        };
        let i = h.take_irq();
        assert!(i.alive() && i.rx(0));
        assert_eq!(mmio.word(0x010), CSR_FH_INT_RX_MASK);
        let bz = Irq {
            hw: 1 << 5,
            sw_err_bz: true,
            ..Irq::default()
        };
        assert_eq!(bz.fw_error(), Some(FwError::SwError));
        let pre = Irq {
            hw: 1 << 5,
            ..Irq::default()
        };
        assert_eq!(pre.fw_error(), None);
    }

    #[test]
    fn ict_collects_until_zero() {
        let hal = NopHal::new();
        let mut ict = Ict::new(HostDma::new(vec![0u8; 4096], BusAddr(0x4000))).unwrap();
        ict.reset();
        assert_eq!(ict.take(&hal), 0);
        ict.buf.write_u32_le(0, 0x80);
        ict.buf.write_u32_le(4, 0x0001);
        ict.buf.write_u32_le(4092, 0x2);
        assert_eq!(ict.take(&hal), 0x81);
        assert_eq!(ict.index, 2);
        ict.index = 1023;
        ict.buf.write_u32_le(0, 0x4);
        assert_eq!(ict.take(&hal), 0x6);
        assert_eq!(ict.index, 1);
    }

    proptest! {
        /// The fold places ICT bits 0-7 at `CSR_INT` 0-7 and bits 8-15 at
        /// 24-31, with RX recovered from bits 18/19.
        #[test]
        fn ict_fold(v in any::<u32>()) {
            let i = ict_to_inta(v);
            if v == 0xffff_ffff {
                prop_assert_eq!(i, 0);
            } else {
                prop_assert_eq!(i & 0xff, v & 0xff);
                prop_assert_eq!((i >> 24) & 0x7f, (v >> 8) & 0x7f);
                prop_assert_eq!(i & 0x00ff_ff00, 0);
                prop_assert_eq!(i >> 31 == 1, v & 0x8000 != 0 || v & 0xC0000 != 0);
            }
        }
    }
}
