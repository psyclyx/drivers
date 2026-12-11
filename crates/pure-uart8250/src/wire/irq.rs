//! `IIR` decoding: which interrupt the UART is reporting and what its
//! FIFO bits say about the chip (`serial8250_handle_irq()`,
//! `autoconfig()`'s `switch (serial_in(up, UART_IIR) & UART_IIR_FIFO_ENABLED)`).

use crate::regs::Iir;

/// The interrupt source `IIR` names (`UART_IIR_ID` with the pending bit,
/// in priority order from the top).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrqSource {
    /// `UART_IIR_RLSI` (`0x06`): overrun, parity, framing or break.
    LineStatus,
    /// `UART_IIR_RDI` (`0x04`): received data available.
    RxData,
    /// `UART_IIR_RX_TIMEOUT` (`0x0c`): character timeout (data below the
    /// trigger level for four character times).
    RxTimeout,
    /// `UART_IIR_THRI` (`0x02`): transmit holding register empty.
    TxEmpty,
    /// `UART_IIR_MSI` (`0x00`): a modem line changed.
    ModemStatus,
    /// `UART_IIR_BUSY` (`0x07`): DesignWare busy detect (an `LCR` write
    /// while busy).
    Busy,
    /// Any other id (`0x08`, `0x0a`, `0x0e` and the OMAP codes).
    Other(u8),
}

/// What `IIR` reports: nothing, or one source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrqEvent {
    /// `UART_IIR_NO_INT`.
    None,
    /// An interrupt from `source`.
    Pending(IrqSource),
}

impl IrqEvent {
    /// Decode an `IIR` value.
    #[inline]
    #[must_use]
    pub fn decode(iir: Iir) -> Self {
        let id = iir.0 & Iir::ID_MASK;
        if id & Iir::NO_INT.mask() != 0 {
            // 0x07 (BUSY) and 0x0c... 0x0c has bit 0 clear; BUSY is the one
            // "pending" code with bit 0 set.
            if id == 0x07 {
                return IrqEvent::Pending(IrqSource::Busy);
            }
            return IrqEvent::None;
        }
        IrqEvent::Pending(match id {
            0x06 => IrqSource::LineStatus,
            0x04 => IrqSource::RxData,
            0x0c => IrqSource::RxTimeout,
            0x02 => IrqSource::TxEmpty,
            0x00 => IrqSource::ModemStatus,
            other => IrqSource::Other(other),
        })
    }

    /// Is anything pending?
    #[inline]
    #[must_use]
    pub const fn is_pending(self) -> bool {
        matches!(self, IrqEvent::Pending(_))
    }
}

/// `UART_IIR_FIFO_ENABLED`: what the top bits of `IIR` say after
/// `FCR.ENABLE_FIFO` was written (`autoconfig()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FifoCode {
    /// `0x00`: no FIFO (8250, 16450).
    None,
    /// `0x80`: a FIFO that is broken (16550).
    Broken,
    /// `0xc0`: a working FIFO (16550A and later).
    Working,
    /// `0x40`: no known chip.
    Unknown,
}

impl FifoCode {
    /// Decode the top two bits of an `IIR` value.
    #[inline]
    #[must_use]
    pub const fn decode(iir: Iir) -> Self {
        match iir.0 & Iir::FIFO_ENABLED_MASK {
            Iir::FIFO_ENABLED_8250 => FifoCode::None,
            Iir::FIFO_ENABLED_16550 => FifoCode::Broken,
            Iir::FIFO_ENABLED_16550A => FifoCode::Working,
            _ => FifoCode::Unknown,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_codes() {
        assert_eq!(IrqEvent::decode(Iir(0xc1)), IrqEvent::None);
        assert_eq!(IrqEvent::decode(Iir(0x01)), IrqEvent::None);
        assert_eq!(
            IrqEvent::decode(Iir(0xc6)),
            IrqEvent::Pending(IrqSource::LineStatus)
        );
        assert_eq!(
            IrqEvent::decode(Iir(0xc4)),
            IrqEvent::Pending(IrqSource::RxData)
        );
        assert_eq!(
            IrqEvent::decode(Iir(0xcc)),
            IrqEvent::Pending(IrqSource::RxTimeout)
        );
        assert_eq!(
            IrqEvent::decode(Iir(0x02)),
            IrqEvent::Pending(IrqSource::TxEmpty)
        );
        assert_eq!(
            IrqEvent::decode(Iir(0xc0)),
            IrqEvent::Pending(IrqSource::ModemStatus)
        );
        assert_eq!(
            IrqEvent::decode(Iir(0x07)),
            IrqEvent::Pending(IrqSource::Busy)
        );
        assert_eq!(
            IrqEvent::decode(Iir(0x0a)),
            IrqEvent::Pending(IrqSource::Other(0x0a))
        );
        assert!(IrqEvent::decode(Iir(0x04)).is_pending());
        assert_eq!(FifoCode::decode(Iir(0x01)), FifoCode::None);
        assert_eq!(FifoCode::decode(Iir(0x81)), FifoCode::Broken);
        assert_eq!(FifoCode::decode(Iir(0xc1)), FifoCode::Working);
        assert_eq!(FifoCode::decode(Iir(0x41)), FifoCode::Unknown);
    }
}
