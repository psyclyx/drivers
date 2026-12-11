//! The data path: one character in or out, the FIFO flags, interrupt
//! status and acknowledge. Synchronous, `#[inline]`, never waits.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`put`] | `pl011_tx_char` (the `from_irq == false` form: `TXFF` checked first) |
//! | [`get`] | one iteration of `pl011_fifo_to_tty` |
//! | [`tx_empty`] | `pl011_tx_empty` |
//! | [`pending`] | `pl011_int`'s `status = readw(REG_RIS) & uap->im` |
//! | [`take_irq`] | one pass of `pl011_int` (status from `MIS`, the CTS workaround, the acknowledge) |
//! | [`ack`] | `pl011_int`'s `writew(status & ~(TXIS \| RTIS \| RXIS), REG_ICR)` |

use hw::Mmio;

use crate::regs::{self, Dr, Fr, Irq, Rsr};

/// A received character and the status bits that came with it
/// (`UART011_DR_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct RxByte {
    /// The character.
    pub data: u8,
    /// Framing error.
    pub framing_error: bool,
    /// Parity error.
    pub parity_error: bool,
    /// Break received (the data is zero).
    pub brk: bool,
    /// A character was lost before this one.
    pub overrun: bool,
}

impl RxByte {
    /// Decode a `DR` read.
    #[inline(always)]
    #[must_use]
    pub const fn from_dr(dr: Dr) -> Self {
        Self {
            data: (dr.0 & 0xff) as u8,
            framing_error: dr.0 & (1 << 8) != 0,
            parity_error: dr.0 & (1 << 9) != 0,
            brk: dr.0 & (1 << 10) != 0,
            overrun: dr.0 & (1 << 11) != 0,
        }
    }
    /// Any error flag set?
    #[inline(always)]
    #[must_use]
    pub const fn has_error(&self) -> bool {
        self.framing_error || self.parity_error || self.brk || self.overrun
    }
}

/// Is the transmit FIFO full (`FR.TXFF`)?
#[inline(always)]
pub fn tx_full<M: Mmio>(regs: &M) -> bool {
    regs.read(regs::FR).is_set(Fr::TXFF)
}

/// Is the receive FIFO empty (`FR.RXFE`)?
#[inline(always)]
pub fn rx_empty<M: Mmio>(regs: &M) -> bool {
    regs.read(regs::FR).is_set(Fr::RXFE)
}

/// `pl011_tx_empty`: nothing in the FIFO and nothing in the shift
/// register (`FR & (TXFF | BUSY) == 0`). `busy_bits` is the vendor's
/// `fr_busy` (`UART01x_FR_BUSY` on ARM, `TXFE` inverted on QDF2400 which
/// this driver does not model) so the test is `fr & (TXFF | busy) == 0`.
#[inline(always)]
pub fn tx_empty<M: Mmio>(regs: &M, busy_bits: u32) -> bool {
    regs.read(regs::FR).0 & (Fr::TXFF.mask() | busy_bits) == 0
}

/// `pl011_tx_char(uap, c, from_irq = false)`: write `byte` to `DR` if the
/// FIFO has room; `false` means it was full and nothing was written.
#[inline(always)]
pub fn put<M: Mmio>(regs: &M, byte: u8) -> bool {
    if tx_full(regs) {
        return false;
    }
    regs.write(regs::DR, Dr(u32::from(byte)));
    true
}

/// Write `byte` without checking `TXFF` (`pl011_tx_char(.., from_irq =
/// true)`: the interrupt handler knows `fifosize / 2` slots are free).
#[inline(always)]
pub fn put_unchecked<M: Mmio>(regs: &M, byte: u8) {
    regs.write(regs::DR, Dr(u32::from(byte)));
}

/// One character from the receive FIFO with its error flags, or `None`
/// when `FR.RXFE` says it is empty (one step of `pl011_fifo_to_tty`).
#[inline(always)]
pub fn get<M: Mmio>(regs: &M) -> Option<RxByte> {
    if rx_empty(regs) {
        return None;
    }
    Some(RxByte::from_dr(regs.read(regs::DR)))
}

/// The receive status register (`RSR`), the sticky error bits of the
/// oldest character.
#[inline(always)]
pub fn rx_status<M: Mmio>(regs: &M) -> Rsr {
    regs.read(regs::RSR)
}

/// Clear the sticky receive errors (`ECR`).
#[inline(always)]
pub fn clear_rx_errors<M: Mmio>(regs: &M) {
    regs.write(regs::ECR, 0);
}

/// The interrupts both raised and enabled (`RIS & im`), as `pl011_int`
/// computes its `status`. `im` is the driver's copy of the mask
/// (`uap->im`), not a register read.
#[inline(always)]
pub fn pending<M: Mmio>(regs: &M, im: Irq) -> Irq {
    regs.read(regs::RIS).and(im)
}

/// The masked status straight from the hardware (`MIS`).
#[inline(always)]
pub fn masked_status<M: Mmio>(regs: &M) -> Irq {
    regs.read(regs::MIS)
}

/// Acknowledge `status` the way `pl011_int` does: every bit except
/// `TX`, `RT` and `RX`, which clear by draining the FIFOs.
#[inline(always)]
pub fn ack<M: Mmio>(regs: &M, status: Irq) {
    regs.write(regs::ICR, status.minus(Irq::SELF_CLEARING));
}

/// What one pass of the interrupt handler found (`pl011_int`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqEvents {
    /// `RTIS | RXIS`: characters (or a receive timeout) are waiting;
    /// drain them with [`get`].
    pub rx: bool,
    /// `TXIS`: the transmit FIFO fell below its trigger; refill with
    /// [`put`] (up to `fifosize / 2` characters are guaranteed to fit).
    pub tx: bool,
    /// A modem status line changed (`DSRMIS | DCDMIS | CTSMIS | RIMIS`).
    pub modem: bool,
    /// The full masked status this pass acknowledged; empty means the
    /// interrupt was not this UART's (`IRQ_NONE`).
    pub status: Irq,
}

/// One pass of `pl011_int`: read the masked status, apply the ST CTS
/// workaround (`cts_event_workaround`), acknowledge, classify.
///
/// Linux computes the status as `RIS & uap->im`; this reads `MIS`, which
/// the cell computes as `RIS & IMSC`, and `IMSC` is what the driver last
/// wrote from `im`. The result is the same and the IRQ context needs no
/// driver state.
#[inline]
pub fn take_irq<M: Mmio>(regs: &M, cts_event_workaround: bool) -> IrqEvents {
    let status = masked_status(regs);
    // `MIS` bits 31:11 are reserved and read as zero: all ones is a cell
    // that has gone, not every interrupt at once. Report nothing
    // (`IRQ_NONE`) so the owner's spurious-interrupt accounting can act,
    // instead of draining a FIFO that is not there on every pass.
    if status.is_empty() || status.0 == u32::MAX {
        return IrqEvents::default();
    }
    if cts_event_workaround {
        // check_apply_cts_event_workaround: "make sure that all bits are
        // unlocked", then two dummy reads for one UART clock of delay.
        regs.write(regs::ICR, Irq(0));
        let _ = regs.read(regs::ICR);
        let _ = regs.read(regs::ICR);
    }
    ack(regs, status);
    IrqEvents {
        rx: !status.and(Irq::RX_ENABLE).is_empty(),
        tx: status.is_set(Irq::TX),
        modem: !status.and(Irq::MODEM).is_empty(),
        status,
    }
}

/// The modem inputs (`FR & UART01x_FR_MODEM_ANY`), for
/// `pl011_modem_status`'s delta.
#[inline(always)]
pub fn modem_inputs<M: Mmio>(regs: &M) -> u32 {
    regs.read(regs::FR).0 & Fr::MODEM_ANY
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn put_get_and_flags() {
        let m = ArrayMmio::<32>::new();
        // Empty FIFOs: RXFE | TXFE.
        m.set_word(0x18, (1 << 4) | (1 << 7));
        assert!(!tx_full(&m));
        assert!(rx_empty(&m));
        assert!(tx_empty(&m, Fr::BUSY.mask()));
        assert!(put(&m, b'A'));
        assert_eq!(m.word(0x00), 0x41);
        assert_eq!(get(&m), None);
        // TXFF: put refuses; put_unchecked does not look.
        m.set_word(0x18, 1 << 5);
        assert!(!put(&m, b'B'));
        assert_eq!(m.word(0x00), 0x41);
        put_unchecked(&m, b'C');
        assert_eq!(m.word(0x00), 0x43);
        assert!(!tx_empty(&m, Fr::BUSY.mask()));
        // BUSY alone also means not empty.
        m.set_word(0x18, 1 << 3);
        assert!(!tx_empty(&m, Fr::BUSY.mask()));
        // Receive: DR carries flags.
        m.set_word(0x18, 0);
        m.set_word(0x00, 0x800 | 0x100 | 0x7f);
        let b = get(&m).unwrap();
        assert_eq!(
            b,
            RxByte {
                data: 0x7f,
                framing_error: true,
                parity_error: false,
                brk: false,
                overrun: true
            }
        );
        assert!(b.has_error());
        assert!(!RxByte::from_dr(Dr(0x41)).has_error());
        m.set_word(0x04, 0b1010);
        assert_eq!(rx_status(&m), Rsr(0b1010));
        clear_rx_errors(&m);
        assert_eq!(m.word(0x04), 0);
        // Interrupts.
        m.set_word(0x3c, 0x7ff);
        let im = Irq::RX_ENABLE.or(Irq::TX_IRQ).or(Irq::OE_IRQ);
        assert_eq!(pending(&m, im), im);
        ack(&m, pending(&m, im));
        assert_eq!(
            m.word(0x44),
            Irq::OE.mask(),
            "TX/RT/RX are not written to ICR"
        );
        m.set_word(0x40, 0x10);
        assert_eq!(masked_status(&m), Irq::RX_IRQ);
        m.set_word(0x18, 0b111 | (1 << 8));
        assert_eq!(modem_inputs(&m), 0b111);
    }
}
