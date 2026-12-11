//! The PL011 register map (ARM DDI 0183, chapter 3) with the names of
//! `include/linux/amba/serial.h`. All registers are read and written as
//! 32-bit words (`pl011_read`/`pl011_write` use `readl`/`writel` unless the
//! vendor says `access_32b` is false, which only affects the width of the
//! access, not the layout).

use hw::bitfield;

bitfield! {
    /// Data register (`UART01x_DR`): the byte plus the receive status of
    /// that byte on a read (`UART011_DR_*`).
    pub struct Dr(u32) {
        /// The character.
        DATA: [0..8],
        /// Framing error (`UART011_DR_FE`).
        FE: [8],
        /// Parity error (`UART011_DR_PE`).
        PE: [9],
        /// Break error (`UART011_DR_BE`).
        BE: [10],
        /// Overrun error (`UART011_DR_OE`).
        OE: [11],
    }
}

bitfield! {
    /// Receive status (`UART01x_RSR`, read) / error clear (`UART01x_ECR`,
    /// write any value).
    pub struct Rsr(u32) {
        /// `UART01x_RSR_FE`.
        FE: [0],
        /// `UART01x_RSR_PE`.
        PE: [1],
        /// `UART01x_RSR_BE`.
        BE: [2],
        /// `UART01x_RSR_OE`.
        OE: [3],
    }
}

bitfield! {
    /// Flag register (`UART01x_FR`), read-only.
    pub struct Fr(u32) {
        /// Clear to send (`UART01x_FR_CTS`).
        CTS: [0],
        /// Data set ready (`UART01x_FR_DSR`).
        DSR: [1],
        /// Data carrier detect (`UART01x_FR_DCD`).
        DCD: [2],
        /// Transmitter busy: the shift register is not empty (`UART01x_FR_BUSY`).
        BUSY: [3],
        /// Receive FIFO empty (`UART01x_FR_RXFE`).
        RXFE: [4],
        /// Transmit FIFO full (`UART01x_FR_TXFF`).
        TXFF: [5],
        /// Receive FIFO full (`UART011_FR_RXFF`).
        RXFF: [6],
        /// Transmit FIFO empty (`UART011_FR_TXFE`).
        TXFE: [7],
        /// Ring indicator (`UART011_FR_RI`).
        RI: [8],
    }
}

impl Fr {
    /// `UART01x_FR_MODEM_ANY`: the modem status inputs.
    pub const MODEM_ANY: u32 = (1 << 0) | (1 << 1) | (1 << 2);
    /// `UART01x_FR_TMSK`: `TXFF | BUSY`, what `pl011_tx_empty` tests.
    pub const TMSK: u32 = (1 << 5) | (1 << 3);
}

bitfield! {
    /// Line control (`UART011_LCRH`; `ST_UART011_LCRH_RX`/`_TX` on ST).
    pub struct LcrH(u32) {
        /// Send break (`UART01x_LCRH_BRK`).
        BRK: [0],
        /// Parity enable (`UART01x_LCRH_PEN`).
        PEN: [1],
        /// Even parity select (`UART01x_LCRH_EPS`).
        EPS: [2],
        /// Two stop bits (`UART01x_LCRH_STP2`).
        STP2: [3],
        /// FIFO enable (`UART01x_LCRH_FEN`).
        FEN: [4],
        /// Word length: 0 = 5 bits .. 3 = 8 bits (`UART01x_LCRH_WLEN_*`).
        WLEN: [5..7],
        /// Stick parity (`UART011_LCRH_SPS`).
        SPS: [7],
    }
}

bitfield! {
    /// Control register (`UART011_CR`).
    pub struct Cr(u32) {
        /// UART enable (`UART01x_CR_UARTEN`).
        UARTEN: [0],
        /// SIR enable (`UART01x_CR_SIREN`).
        SIREN: [1],
        /// SIR low power (`UART01x_CR_IIRLP`).
        SIRLP: [2],
        /// Oversampling factor 8 instead of 16 (`ST_UART011_CR_OVSFACT`), ST only.
        OVSFACT: [3],
        /// Loopback enable (`UART011_CR_LBE`).
        LBE: [7],
        /// Transmit enable (`UART011_CR_TXE`).
        TXE: [8],
        /// Receive enable (`UART011_CR_RXE`).
        RXE: [9],
        /// Data terminal ready (`UART011_CR_DTR`).
        DTR: [10],
        /// Request to send (`UART011_CR_RTS`).
        RTS: [11],
        /// `UART011_CR_OUT1`.
        OUT1: [12],
        /// `UART011_CR_OUT2`.
        OUT2: [13],
        /// RTS hardware flow control (`UART011_CR_RTSEN`).
        RTSEN: [14],
        /// CTS hardware flow control (`UART011_CR_CTSEN`).
        CTSEN: [15],
    }
}

bitfield! {
    /// Interrupt FIFO level select (`UART011_IFLS`).
    pub struct Ifls(u32) {
        /// Transmit trigger: 0 = 1/8 .. 4 = 7/8 (`UART011_IFLS_TX*_8`), 5 = half on ST.
        TXIFLSEL: [0..3],
        /// Receive trigger (`UART011_IFLS_RX*_8`).
        RXIFLSEL: [3..6],
    }
}

impl Ifls {
    /// `UART011_IFLS_RX4_8 | UART011_IFLS_TX4_8`: half full, the ARM default.
    pub const HALF_ARM: Self = Self((2 << 3) | 2);
    /// `UART011_IFLS_RX_HALF | UART011_IFLS_TX_HALF`: half on the 64-deep ST FIFO.
    pub const HALF_ST: Self = Self((5 << 3) | 5);
    /// The receive trigger as a fraction of the FIFO (numerator over 8),
    /// or `None` for the ST-only "half" encoding (`5`).
    #[must_use]
    pub const fn rx_eighths(self) -> Option<u32> {
        match (self.0 >> 3) & 7 {
            0 => Some(1),
            1 => Some(2),
            2 => Some(4),
            3 => Some(6),
            4 => Some(7),
            _ => None,
        }
    }
    /// The transmit trigger as a fraction of the FIFO (numerator over 8).
    #[must_use]
    pub const fn tx_eighths(self) -> Option<u32> {
        match self.0 & 7 {
            0 => Some(1),
            1 => Some(2),
            2 => Some(4),
            3 => Some(6),
            4 => Some(7),
            _ => None,
        }
    }
}

bitfield! {
    /// The interrupt bits shared by `IMSC`, `RIS`, `MIS` and `ICR`
    /// (`UART011_*IM`, `*IS`, `*IC`).
    pub struct Irq(u32) {
        /// Ring indicator modem (`UART011_RIMIM`).
        RIM: [0],
        /// CTS modem (`UART011_CTSMIM`).
        CTSM: [1],
        /// DCD modem (`UART011_DCDMIM`).
        DCDM: [2],
        /// DSR modem (`UART011_DSRMIM`).
        DSRM: [3],
        /// Receive (`UART011_RXIM`).
        RX: [4],
        /// Transmit (`UART011_TXIM`).
        TX: [5],
        /// Receive timeout (`UART011_RTIM`).
        RT: [6],
        /// Framing error (`UART011_FEIM`).
        FE: [7],
        /// Parity error (`UART011_PEIM`).
        PE: [8],
        /// Break error (`UART011_BEIM`).
        BE: [9],
        /// Overrun error (`UART011_OEIM`).
        OE: [10],
    }
}

impl Irq {
    /// `UART011_RXIM`/`RXIS`/`RXIC` as a set.
    pub const RX_IRQ: Self = Self(1 << 4);
    /// `UART011_TXIM`/`TXIS`/`TXIC` as a set.
    pub const TX_IRQ: Self = Self(1 << 5);
    /// `UART011_RTIM`/`RTIS`/`RTIC` as a set.
    pub const RT_IRQ: Self = Self(1 << 6);
    /// `UART011_OEIM`/`OEIS`/`OEIC` as a set.
    pub const OE_IRQ: Self = Self(1 << 10);
    /// The modem status bits (`UART011_DSRMIS | DCDMIS | CTSMIS | RIMIS`).
    pub const MODEM: Self = Self(0b1111);
    /// The receive-side bits `pl011_stop_rx` masks: `RX | RT | FE | PE | BE | OE`.
    pub const RX_ALL: Self = Self((1 << 4) | (1 << 6) | (0b1111 << 7));
    /// The error and receive bits `pl011_hwinit` clears: `OE | BE | PE | FE | RT | RX`.
    pub const HWINIT_CLEAR: Self = Self((0b1111 << 7) | (1 << 6) | (1 << 4));
    /// What `pl011_enable_interrupts` leaves enabled: `RT | RX`.
    pub const RX_ENABLE: Self = Self((1 << 6) | (1 << 4));
    /// The bits `pl011_int` does *not* write to `ICR` (they clear by
    /// draining the FIFO): `TX | RT | RX`.
    pub const SELF_CLEARING: Self = Self((1 << 5) | (1 << 6) | (1 << 4));
    /// Every bit, what `pl011_disable_interrupts` writes to `ICR`.
    pub const ALL: Self = Self(0x7ff);
    /// Union.
    #[must_use]
    pub const fn or(self, o: Self) -> Self {
        Self(self.0 | o.0)
    }
    /// Intersection.
    #[must_use]
    pub const fn and(self, o: Self) -> Self {
        Self(self.0 & o.0)
    }
    /// Difference.
    #[must_use]
    pub const fn minus(self, o: Self) -> Self {
        Self(self.0 & !o.0)
    }
    /// Nothing set?
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

bitfield! {
    /// DMA control (`UART011_DMACR`).
    pub struct Dmacr(u32) {
        /// `UART011_RXDMAE`.
        RXDMAE: [0],
        /// `UART011_TXDMAE`.
        TXDMAE: [1],
        /// `UART011_DMAONERR`.
        DMAONERR: [2],
    }
}

hw::regs! {
    /// The PL011 register page (ARM DDI 0183 3.2; `include/linux/amba/serial.h`).
    /// The UART publishes no memory to a device, so every row is `unordered`.
    pub map PL011 {
        /// Data register.
        DR: Dr = 0x00, unordered;
        /// Receive status (read).
        RSR: Rsr = 0x04, unordered;
        /// Error clear (write).
        ECR: u32 = 0x04, unordered;
        /// ST DMA watermark (`ST_UART011_DMAWM`).
        ST_DMAWM: u32 = 0x08, unordered;
        /// ST timeout period (`ST_UART011_TIMEOUT`).
        ST_TIMEOUT: u32 = 0x0c, unordered;
        /// Flag register.
        FR: Fr = 0x18, unordered;
        /// ST receive line control (`ST_UART011_LCRH_RX`).
        ST_LCRH_RX: LcrH = 0x1c, unordered;
        /// IrDA low-power counter (`UART01x_ILPR`).
        ILPR: u32 = 0x20, unordered;
        /// Integer baud rate divisor (`UART011_IBRD`), 16 bits.
        IBRD: u32 = 0x24, unordered;
        /// Fractional baud rate divisor (`UART011_FBRD`), 6 bits.
        FBRD: u32 = 0x28, unordered;
        /// Line control (`UART011_LCRH`); the transmit side on ST (`ST_UART011_LCRH_TX`).
        LCRH: LcrH = 0x2c, unordered;
        /// Control register.
        CR: Cr = 0x30, unordered;
        /// Interrupt FIFO level select.
        IFLS: Ifls = 0x34, unordered;
        /// Interrupt mask set/clear: 1 enables.
        IMSC: Irq = 0x38, unordered;
        /// Raw interrupt status.
        RIS: Irq = 0x3c, unordered;
        /// Masked interrupt status (`RIS & IMSC`).
        MIS: Irq = 0x40, unordered;
        /// Interrupt clear, write 1 to clear.
        ICR: Irq = 0x44, unordered;
        /// DMA control.
        DMACR: Dmacr = 0x48, unordered;
        /// ST XON/XOFF control (`ST_UART011_XFCR`).
        ST_XFCR: u32 = 0x50, unordered;
        /// ST autobaud control (`ST_UART011_ABCR`).
        ST_ABCR: u32 = 0x100, unordered;
        /// ST autobaud interrupt mask/clear (`ST_UART011_ABIMSC`).
        ST_ABIMSC: u32 = 0x15c, unordered;
    }
}
/// Bytes in the register page.
pub const SIZE: usize = 0x1000;

/// `AMBA_ISR_PASS_LIMIT`: how many times `pl011_int` loops before giving
/// the CPU back.
pub const ISR_PASS_LIMIT: u32 = 256;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_and_bits_match_linux() {
        assert_eq!(DR.offset, 0x00);
        assert_eq!(RSR.offset, 0x04);
        assert_eq!(FR.offset, 0x18);
        assert_eq!(ST_LCRH_RX.offset, 0x1c);
        assert_eq!(IBRD.offset, 0x24);
        assert_eq!(FBRD.offset, 0x28);
        assert_eq!(LCRH.offset, 0x2c);
        assert_eq!(CR.offset, 0x30);
        assert_eq!(IFLS.offset, 0x34);
        assert_eq!(IMSC.offset, 0x38);
        assert_eq!(RIS.offset, 0x3c);
        assert_eq!(MIS.offset, 0x40);
        assert_eq!(ICR.offset, 0x44);
        assert_eq!(DMACR.offset, 0x48);
        assert_eq!(Dr::OE.mask(), 1 << 11);
        assert_eq!(Dr::FE.mask(), 1 << 8);
        assert_eq!(Fr::TXFF.mask(), 1 << 5);
        assert_eq!(Fr::BUSY.mask(), 1 << 3);
        assert_eq!(Fr::RXFE.mask(), 1 << 4);
        assert_eq!(Fr::TXFE.mask(), 1 << 7);
        assert_eq!(Fr::TMSK, 0x28);
        assert_eq!(Fr::MODEM_ANY, 0x7);
        assert_eq!(LcrH::WLEN.mask(), 0x60, "WLEN_8 is 0x60");
        assert_eq!(LcrH::FEN.mask(), 0x10);
        assert_eq!(LcrH::SPS.mask(), 0x80);
        assert_eq!(Cr::UARTEN.mask(), 1);
        assert_eq!(Cr::TXE.mask(), 1 << 8);
        assert_eq!(Cr::RXE.mask(), 1 << 9);
        assert_eq!(Cr::CTSEN.mask(), 1 << 15);
        assert_eq!(Cr::OVSFACT.mask(), 1 << 3);
        assert_eq!(Ifls::HALF_ARM.0, 0x12);
        assert_eq!(Ifls::HALF_ST.0, 0x2d);
        assert_eq!(Ifls::HALF_ARM.rx_eighths(), Some(4));
        assert_eq!(Ifls::HALF_ST.rx_eighths(), None);
        assert_eq!(Ifls(0).tx_eighths(), Some(1));
        assert_eq!(Ifls(4).tx_eighths(), Some(7));
        assert_eq!(Irq::RX.mask(), 1 << 4);
        assert_eq!(Irq::TX.mask(), 1 << 5);
        assert_eq!(Irq::RT.mask(), 1 << 6);
        assert_eq!(Irq::OE.mask(), 1 << 10);
        assert_eq!(Irq::RX_ALL.0, 0x7d0);
        assert_eq!(Irq::HWINIT_CLEAR.0, 0x7d0);
        assert_eq!(Irq::RX_ENABLE.0, 0x50);
        assert_eq!(Irq::SELF_CLEARING.0, 0x70);
        assert_eq!(Irq::MODEM.0, 0xf);
        assert!(Irq::ALL.minus(Irq::ALL).is_empty());
        assert_eq!(Irq::RX_IRQ.or(Irq::TX_IRQ).and(Irq::TX_IRQ), Irq::TX_IRQ);
        assert_eq!(Dmacr::DMAONERR.mask(), 4);
        assert_eq!(ISR_PASS_LIMIT, 256);
        assert_eq!(hw::regmap::lookup(PL011, 0x44).unwrap().reg.name, "ICR");
    }
}
