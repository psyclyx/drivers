//! `IC_TX_ABRT_SOURCE` decoded: Linux's `abort_sources[]` table and the
//! errno choice of `i2c_dw_handle_tx_abort`, as pure functions.

use core::fmt;

use pure_i2c::ErrorKind;

use crate::regs::{
    ABRT_7B_ADDR_NOACK, ABRT_10ADDR1_NOACK, ABRT_10ADDR2_NOACK, ABRT_GCALL_READ, ARB_LOST,
    TX_ABRT_NOACK, TX_FLUSH_CNT_SHIFT,
};

/// One cause bit of `IC_TX_ABRT_SOURCE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Cause {
    /// `ABRT_7B_ADDR_NOACK` (bit 0).
    SevenBitAddrNoAck,
    /// `ABRT_10ADDR1_NOACK` (bit 1).
    TenBitAddr1NoAck,
    /// `ABRT_10ADDR2_NOACK` (bit 2).
    TenBitAddr2NoAck,
    /// `ABRT_TXDATA_NOACK` (bit 3).
    TxDataNoAck,
    /// `ABRT_GCALL_NOACK` (bit 4).
    GeneralCallNoAck,
    /// `ABRT_GCALL_READ` (bit 5).
    GeneralCallRead,
    /// `ABRT_HS_ACKDET` (bit 6, databook).
    HighSpeedAckDet,
    /// `ABRT_SBYTE_ACKDET` (bit 7).
    StartByteAckDet,
    /// `ABRT_HS_NORSTRT` (bit 8, databook).
    HighSpeedNoRestart,
    /// `ABRT_SBYTE_NORSTRT` (bit 9).
    StartByteNoRestart,
    /// `ABRT_10B_RD_NORSTRT` (bit 10).
    TenBitReadNoRestart,
    /// `ABRT_MASTER_DIS` (bit 11).
    MasterDisabled,
    /// `ARB_LOST` (bit 12).
    ArbitrationLost,
    /// `ABRT_SLAVE_FLUSH_TXFIFO` (bit 13).
    SlaveFlushTxFifo,
    /// `ABRT_SLAVE_ARBLOST` (bit 14).
    SlaveArbitrationLost,
    /// `ABRT_SLAVE_RD_INTX` (bit 15).
    SlaveReadInTx,
    /// `ABRT_USER_ABRT` (bit 16, databook): `IC_ENABLE.ABORT`.
    UserAbort,
    /// `ABRT_SDA_STUCK_AT_LOW` (bit 17, databook).
    SdaStuckAtLow,
}

/// Every cause, indexed by its bit.
pub const CAUSES: [Cause; 18] = [
    Cause::SevenBitAddrNoAck,
    Cause::TenBitAddr1NoAck,
    Cause::TenBitAddr2NoAck,
    Cause::TxDataNoAck,
    Cause::GeneralCallNoAck,
    Cause::GeneralCallRead,
    Cause::HighSpeedAckDet,
    Cause::StartByteAckDet,
    Cause::HighSpeedNoRestart,
    Cause::StartByteNoRestart,
    Cause::TenBitReadNoRestart,
    Cause::MasterDisabled,
    Cause::ArbitrationLost,
    Cause::SlaveFlushTxFifo,
    Cause::SlaveArbitrationLost,
    Cause::SlaveReadInTx,
    Cause::UserAbort,
    Cause::SdaStuckAtLow,
];

impl Cause {
    /// The bit in `IC_TX_ABRT_SOURCE`.
    #[inline]
    #[must_use]
    pub const fn bit(self) -> u32 {
        self as u32
    }

    /// The cause at `bit`, if `bit` names one.
    #[inline]
    #[must_use]
    pub const fn from_bit(bit: u32) -> Option<Self> {
        if (bit as usize) < CAUSES.len() {
            Some(CAUSES[bit as usize])
        } else {
            None
        }
    }

    /// Linux's `abort_sources[]` string (the databook's wording for the
    /// four bits Linux's table leaves out).
    #[must_use]
    pub const fn description(self) -> &'static str {
        match self {
            Cause::SevenBitAddrNoAck => "slave address not acknowledged (7bit mode)",
            Cause::TenBitAddr1NoAck => "first address byte not acknowledged (10bit mode)",
            Cause::TenBitAddr2NoAck => "second address byte not acknowledged (10bit mode)",
            Cause::TxDataNoAck => "data not acknowledged",
            Cause::GeneralCallNoAck => "no acknowledgement for a general call",
            Cause::GeneralCallRead => "read after general call",
            Cause::HighSpeedAckDet => "high speed master code acknowledged",
            Cause::StartByteAckDet => "start byte acknowledged",
            Cause::HighSpeedNoRestart => "trying to use high speed when restart is disabled",
            Cause::StartByteNoRestart => "trying to send start byte when restart is disabled",
            Cause::TenBitReadNoRestart => "trying to read when restart is disabled (10bit mode)",
            Cause::MasterDisabled => "trying to use disabled adapter",
            Cause::ArbitrationLost => "lost arbitration",
            Cause::SlaveFlushTxFifo => "read command so flush old data in the TX FIFO",
            Cause::SlaveArbitrationLost => {
                "slave lost the bus while transmitting data to a remote master"
            }
            Cause::SlaveReadInTx => "incorrect slave-transmitter mode configuration",
            Cause::UserAbort => "transfer aborted by IC_ENABLE.ABORT",
            Cause::SdaStuckAtLow => "SDA stuck at low",
        }
    }
}

/// A copy of `IC_TX_ABRT_SOURCE` (`dev->abort_source`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct AbortSource(pub u32);

/// The cause bits of `IC_TX_ABRT_SOURCE` (below `TX_FLUSH_CNT`).
pub const CAUSE_MASK: u32 = (1 << CAUSES.len()) - 1;

impl AbortSource {
    /// The raw register value.
    #[inline(always)]
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }

    /// Is the cause bit set?
    #[inline]
    #[must_use]
    pub const fn has(self, cause: Cause) -> bool {
        self.0 & (1 << cause.bit()) != 0
    }

    /// Any `DW_IC_TX_ABRT_NOACK` bit.
    #[inline]
    #[must_use]
    pub const fn is_noack(self) -> bool {
        self.0 & TX_ABRT_NOACK != 0
    }

    /// An address byte was not acknowledged (as opposed to a data byte).
    #[inline]
    #[must_use]
    pub const fn is_address_noack(self) -> bool {
        self.0
            & ((1 << ABRT_7B_ADDR_NOACK)
                | (1 << ABRT_10ADDR1_NOACK)
                | (1 << ABRT_10ADDR2_NOACK)
                | (1 << crate::regs::ABRT_GCALL_NOACK))
            != 0
    }

    /// `TX_FLUSH_CNT`: commands the abort flushed from the TX FIFO.
    #[inline]
    #[must_use]
    pub const fn flush_count(self) -> u32 {
        self.0 >> TX_FLUSH_CNT_SHIFT
    }

    /// The errno `i2c_dw_handle_tx_abort` returns: any NOACK is
    /// `-EREMOTEIO`, else arbitration loss `-EAGAIN`, a read after a
    /// general call `-EINVAL`, anything else `-EIO`.
    #[must_use]
    pub const fn errno(self) -> i32 {
        if self.is_noack() {
            -121 // EREMOTEIO
        } else if self.0 & (1 << ARB_LOST) != 0 {
            -11 // EAGAIN
        } else if self.0 & (1 << ABRT_GCALL_READ) != 0 {
            -22 // EINVAL
        } else {
            -5 // EIO
        }
    }

    /// The class a client sees, in the order `i2c_dw_handle_tx_abort`
    /// tests: an address NOACK is [`ErrorKind::NoAck`] (Linux's
    /// `-EREMOTEIO`; nothing answered), a data NOACK alone
    /// [`ErrorKind::DataNak`], then arbitration loss
    /// ([`ErrorKind::ArbitrationLost`], retried), a general-call read
    /// ([`ErrorKind::Invalid`]), else [`ErrorKind::Io`].
    #[must_use]
    pub const fn kind(self) -> ErrorKind {
        if self.is_noack() {
            if self.is_address_noack() {
                ErrorKind::NoAck
            } else {
                ErrorKind::DataNak
            }
        } else if self.0 & (1 << ARB_LOST) != 0 {
            ErrorKind::ArbitrationLost
        } else if self.0 & (1 << ABRT_GCALL_READ) != 0 {
            ErrorKind::Invalid
        } else {
            ErrorKind::Io
        }
    }

    /// The causes present, lowest bit first (`for_each_set_bit`).
    pub fn causes(self) -> impl Iterator<Item = Cause> {
        CAUSES.into_iter().filter(move |c| self.has(*c))
    }
}

impl fmt::Debug for AbortSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_set();
        for c in self.causes() {
            s.entry(&c);
        }
        if self.flush_count() != 0 {
            s.entry(&format_args!("flushed {}", self.flush_count()));
        }
        s.finish()
    }
}

impl fmt::Display for AbortSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut first = true;
        for c in self.causes() {
            if !first {
                f.write_str("; ")?;
            }
            f.write_str(c.description())?;
            first = false;
        }
        if first {
            write!(f, "unknown abort source {:#x}", self.0)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::format;

    #[test]
    fn linux_strings_and_errnos() {
        let a = AbortSource(1 << ABRT_7B_ADDR_NOACK);
        assert_eq!(format!("{a}"), "slave address not acknowledged (7bit mode)");
        assert_eq!((a.errno(), a.kind()), (-121, ErrorKind::NoAck));
        let d = AbortSource(1 << 3);
        assert_eq!((d.errno(), d.kind()), (-121, ErrorKind::DataNak));
        let arb = AbortSource(1 << ARB_LOST);
        assert_eq!((arb.errno(), arb.kind()), (-11, ErrorKind::ArbitrationLost));
        let g = AbortSource(1 << ABRT_GCALL_READ);
        assert_eq!((g.errno(), g.kind()), (-22, ErrorKind::Invalid));
        let u = AbortSource(1 << 16 | 3 << TX_FLUSH_CNT_SHIFT);
        assert_eq!((u.errno(), u.kind()), (-5, ErrorKind::Io));
        assert_eq!(u.flush_count(), 3);
        assert_eq!(format!("{u:?}"), "{UserAbort, flushed 3}");
        assert_eq!(format!("{}", AbortSource(0)), "unknown abort source 0x0");
        for (i, c) in CAUSES.iter().enumerate() {
            assert_eq!(c.bit() as usize, i);
            assert_eq!(Cause::from_bit(i as u32), Some(*c));
        }
        assert_eq!(Cause::from_bit(18), None);
    }

    proptest! {
        /// The classification follows `i2c_dw_handle_tx_abort`'s order.
        #[test]
        fn kind_matches_linux_order(raw: u32) {
            let a = AbortSource(raw);
            let e = a.errno();
            let k = a.kind();
            if raw & 0x1f != 0 {
                prop_assert_eq!(e, -121);
                prop_assert!(matches!(k, ErrorKind::NoAck | ErrorKind::DataNak));
                prop_assert_eq!(k == ErrorKind::DataNak, raw & 0x17 == 0);
            } else if raw & (1 << 12) != 0 {
                prop_assert_eq!((e, k), (-11, ErrorKind::ArbitrationLost));
            } else if raw & (1 << 5) != 0 {
                prop_assert_eq!((e, k), (-22, ErrorKind::Invalid));
            } else {
                prop_assert_eq!((e, k), (-5, ErrorKind::Io));
            }
            prop_assert_eq!(a.causes().count() as u32, (raw & CAUSE_MASK).count_ones());
        }
    }
}
