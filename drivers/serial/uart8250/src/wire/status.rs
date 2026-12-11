//! `LSR` and `MSR` as data: the received-byte classification of
//! `serial8250_read_char()` and the modem lines of
//! `serial8250_MSR_to_TIOCM()` / `serial8250_TIOCM_to_MCR()`.

use crate::regs::{Lsr, Mcr, Msr};

/// How a received byte is flagged (`TTY_NORMAL`, `TTY_BREAK`,
/// `TTY_PARITY`, `TTY_FRAME`), in `serial8250_read_char()`'s priority:
/// break hides parity and framing, parity hides framing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RxFlag {
    /// A good byte.
    #[default]
    Normal,
    /// `UART_LSR_BI`: a break; the byte is zero.
    Break,
    /// `UART_LSR_PE`.
    ParityError,
    /// `UART_LSR_FE`.
    FrameError,
}

/// The line status a byte arrived with.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxStatus {
    /// How the byte is flagged.
    pub flag: RxFlag,
    /// `UART_LSR_OE`: at least one byte was lost before this one.
    pub overrun: bool,
}

impl RxStatus {
    /// `serial8250_read_char()`'s classification of an `LSR` value.
    #[inline]
    #[must_use]
    pub fn from_lsr(lsr: Lsr) -> Self {
        let v = lsr.0;
        let flag = if v & Lsr::BI.mask() != 0 {
            RxFlag::Break
        } else if v & Lsr::PE.mask() != 0 {
            RxFlag::ParityError
        } else if v & Lsr::FE.mask() != 0 {
            RxFlag::FrameError
        } else {
            RxFlag::Normal
        };
        Self {
            flag,
            overrun: v & Lsr::OE.mask() != 0,
        }
    }

    /// Any error at all?
    #[inline]
    #[must_use]
    pub const fn is_error(self) -> bool {
        self.overrun || !matches!(self.flag, RxFlag::Normal)
    }
}

/// The modem input lines (`TIOCM_CTS`, `DSR`, `RNG`, `CAR`) and their
/// change flags, decoded from `MSR`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ModemStatus {
    /// `UART_MSR_CTS`.
    pub cts: bool,
    /// `UART_MSR_DSR`.
    pub dsr: bool,
    /// `UART_MSR_RI`.
    pub ri: bool,
    /// `UART_MSR_DCD`.
    pub dcd: bool,
    /// `UART_MSR_DCTS`.
    pub cts_changed: bool,
    /// `UART_MSR_DDSR`.
    pub dsr_changed: bool,
    /// `UART_MSR_TERI`.
    pub ri_trailing_edge: bool,
    /// `UART_MSR_DDCD`.
    pub dcd_changed: bool,
}

impl ModemStatus {
    /// Decode an `MSR` value.
    #[inline]
    #[must_use]
    pub fn from_msr(msr: Msr) -> Self {
        let v = msr.0;
        Self {
            cts: v & Msr::CTS.mask() != 0,
            dsr: v & Msr::DSR.mask() != 0,
            ri: v & Msr::RI.mask() != 0,
            dcd: v & Msr::DCD.mask() != 0,
            cts_changed: v & Msr::DCTS.mask() != 0,
            dsr_changed: v & Msr::DDSR.mask() != 0,
            ri_trailing_edge: v & Msr::TERI.mask() != 0,
            dcd_changed: v & Msr::DDCD.mask() != 0,
        }
    }

    /// `UART_MSR_ANY_DELTA`: did any line change?
    #[inline]
    #[must_use]
    pub const fn any_delta(self) -> bool {
        self.cts_changed || self.dsr_changed || self.ri_trailing_edge || self.dcd_changed
    }
}

/// The modem control outputs a caller sets (`TIOCM_DTR`, `RTS`, `OUT1`,
/// `OUT2`, `LOOP`): `serial8250_TIOCM_to_MCR()`'s input as a struct.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Mctrl {
    /// `TIOCM_DTR` → `UART_MCR_DTR`.
    pub dtr: bool,
    /// `TIOCM_RTS` → `UART_MCR_RTS`.
    pub rts: bool,
    /// `TIOCM_OUT1` → `UART_MCR_OUT1`.
    pub out1: bool,
    /// `TIOCM_OUT2` → `UART_MCR_OUT2` (the PC interrupt gate).
    pub out2: bool,
    /// `TIOCM_LOOP` → `UART_MCR_LOOP`.
    pub loopback: bool,
}

impl Mctrl {
    /// Everything off.
    pub const NONE: Self = Self {
        dtr: false,
        rts: false,
        out1: false,
        out2: false,
        loopback: false,
    };

    /// `serial8250_TIOCM_to_MCR()`: the `MCR` bits (without `AFE`).
    #[inline]
    #[must_use]
    pub fn mcr(self) -> Mcr {
        let mut v = 0;
        if self.dtr {
            v |= Mcr::DTR.mask();
        }
        if self.rts {
            v |= Mcr::RTS.mask();
        }
        if self.out1 {
            v |= Mcr::OUT1.mask();
        }
        if self.out2 {
            v |= Mcr::OUT2.mask();
        }
        if self.loopback {
            v |= Mcr::LOOP.mask();
        }
        Mcr(v)
    }

    /// The outputs an `MCR` value drives (`AFE` and the TI752 bits ignored).
    #[inline]
    #[must_use]
    pub fn from_mcr(mcr: Mcr) -> Self {
        let v = mcr.0;
        Self {
            dtr: v & Mcr::DTR.mask() != 0,
            rts: v & Mcr::RTS.mask() != 0,
            out1: v & Mcr::OUT1.mask() != 0,
            out2: v & Mcr::OUT2.mask() != 0,
            loopback: v & Mcr::LOOP.mask() != 0,
        }
    }

    /// What `MSR` reads under loopback (16550D datasheet §8.9: "the four
    /// modem control inputs are internally connected to the four modem
    /// control outputs": `RTS→CTS`, `DTR→DSR`, `OUT1→RI`, `OUT2→DCD`).
    #[inline]
    #[must_use]
    pub fn loopback_msr_levels(self) -> Msr {
        let mut v = 0;
        if self.rts {
            v |= Msr::CTS.mask();
        }
        if self.dtr {
            v |= Msr::DSR.mask();
        }
        if self.out1 {
            v |= Msr::RI.mask();
        }
        if self.out2 {
            v |= Msr::DCD.mask();
        }
        Msr(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn rx_classification_priority() {
        assert_eq!(RxStatus::from_lsr(Lsr(0x01)), RxStatus::default());
        assert_eq!(RxStatus::from_lsr(Lsr(0x1f)).flag, RxFlag::Break);
        assert_eq!(RxStatus::from_lsr(Lsr(0x0d)).flag, RxFlag::ParityError);
        assert_eq!(RxStatus::from_lsr(Lsr(0x09)).flag, RxFlag::FrameError);
        assert!(RxStatus::from_lsr(Lsr(0x03)).overrun);
        assert!(RxStatus::from_lsr(Lsr(0x03)).is_error());
        assert!(!RxStatus::from_lsr(Lsr(0x61)).is_error());
    }

    #[test]
    fn modem_lines() {
        let m = ModemStatus::from_msr(Msr(0xb0 | 0x05));
        assert!(m.dcd && m.dsr && m.cts && !m.ri);
        assert!(m.cts_changed && m.ri_trailing_edge && !m.dsr_changed);
        assert!(m.any_delta());
        assert!(!ModemStatus::from_msr(Msr(0xf0)).any_delta());
        let c = Mctrl {
            dtr: true,
            rts: true,
            out2: true,
            ..Mctrl::NONE
        };
        assert_eq!(c.mcr(), Mcr(0x0b));
        assert_eq!(c.loopback_msr_levels(), Msr(0xb0));
    }

    proptest! {
        #[test]
        fn mcr_roundtrip(dtr: bool, rts: bool, out1: bool, out2: bool, lo: bool, hi in 0u8..8) {
            let c = Mctrl { dtr, rts, out1, out2, loopback: lo };
            let mcr = Mcr(c.mcr().0 | (hi << 5));
            prop_assert_eq!(Mctrl::from_mcr(mcr), c);
            prop_assert_eq!(c.mcr().0 & 0xe0, 0);
        }
    }
}
