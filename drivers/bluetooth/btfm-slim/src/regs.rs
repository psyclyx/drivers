//! Vendor value elements on the interface device.
//!
//! linux: btfm_slim_slave.h and btfm_slim_slave.c
//! btfm_slim_slave_hw_init, btfm_slim_slave_enable_port.
use crate::{Params, Port};

/// Common vendor register offset.
pub const BASE: u16 = 0x800;
/// Hardware revision, major and minor.
pub const HW_REV_MSB: u16 = BASE + 1;
/// Hardware stepping.
pub const HW_REV_LSB: u16 = BASE + 2;
/// Interface status.
pub const INTF_INT_STATUS: u16 = BASE + 0x11;
/// Interface interrupt clear.
pub const INTF_INT_CLR: u16 = BASE + 0x12;
/// Framer interrupts.
pub const FRM_INT_STATUS: u16 = BASE + 0x16;
/// Framer interrupt clear.
pub const FRM_INT_CLR: u16 = BASE + 0x17;
/// PGD device interrupts.
pub const PGD_DEV_INT_STATUS: u16 = BASE + 0x23;
/// PGD device interrupt clear.
pub const PGD_DEV_INT_CLR: u16 = BASE + 0x24;
/// RX0, RX1, TX0 and TX1 port interrupt bytes.
pub const PORT_INT_STATUS: u16 = BASE + 0x34;
/// Corresponding clear bytes.
pub const PORT_INT_CLR: u16 = BASE + 0x38;
/// Sixteen RX configuration registers.
pub const RX_CFG: u16 = BASE + 0x40;
/// Sixteen TX configuration registers.
pub const TX_CFG: u16 = BASE + 0x50;
/// RX port hardware status.
pub const RX_STATUS: u16 = BASE + 0x80;
/// TX port hardware status.
pub const TX_STATUS: u16 = BASE + 0x90;
/// First TX multi-channel register, stride four.
pub const TX_MULTI: u16 = BASE + 0x100;
/// First RX multi-channel register, stride four.
pub const RX_MULTI: u16 = BASE + 0x180;
/// Transmit overrun/underrun recovery controls.
pub const TX_RECOVERY: u16 = BASE + 0x1f0;
/// Overrun and underrun automatic recovery.
pub const RECOVERY: u8 = 3;
/// Enable and watermark byte.
pub const ENABLE: u8 = 1;

/// One register assignment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    /// Absolute SLIMbus element offset.
    pub offset: u16,
    /// One-byte register value.
    pub value: u8,
}
/// Port setup in publication order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Setup {
    /// Multi-channel grouping, omitted for fractional playback.
    pub multi: Option<Write>,
    /// Transmit recovery.
    pub recovery: Option<Write>,
    /// Watermark and port enable.
    pub enable: Write,
    /// Shutdown value, retaining FM watermark.
    pub disable: Write,
}
impl Port {
    /// Status register for this port.
    #[must_use]
    pub const fn status(self) -> u16 {
        let n = self as u16;
        if n >= 16 {
            RX_STATUS + (n - 16)
        } else {
            TX_STATUS + n
        }
    }
    /// Register sequence. Rate matching and port selection are validated
    /// by the controller before this sequence is applied.
    #[must_use]
    pub const fn setup(self, p: Params) -> Setup {
        let number = self as u16;
        let tx = number < 16;
        let index = number & 15;
        let offset = if tx { TX_CFG + index } else { RX_CFG + index };
        let group = if tx { TX_MULTI } else { RX_MULTI };
        let mask = match self {
            Self::FmOne | Self::FmTwo => 0x06,
            _ => 1 << index,
        };
        let multi = if !tx && p.fractional() {
            None
        } else {
            Some(Write {
                offset: group + 4 * index,
                value: mask,
            })
        };
        let recovery = if tx {
            Some(Write {
                offset: TX_RECOVERY + index,
                value: RECOVERY,
            })
        } else {
            None
        };
        let (wm, off) = match self {
            Self::ScoTx => (1, 0),
            Self::ScoRx | Self::SplitRx => (11, 0),
            _ => (8, 16),
        };
        Setup {
            multi,
            recovery,
            enable: Write {
                offset,
                value: ENABLE | wm << 1,
            },
            disable: Write { offset, value: off },
        }
    }
}
