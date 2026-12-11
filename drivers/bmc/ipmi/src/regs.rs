//! The KCS and BT system-interface registers (IPMI 2.0 §9.5 and §11.4)
//! with the names of Linux `ipmi_kcs_sm.c` / `ipmi_bt_sm.c`, and the
//! register geometry of `struct si_sm_io` (`ipmi_si.h`).
//!
//! Both interfaces are a handful of byte registers. Where they sit is the
//! caller's business: the ISA defaults are ports `0xca2`/`0xca3` (KCS) and
//! `0xe4`..`0xe6` (BT), a PCI or memory-mapped interface puts the same
//! bytes behind a BAR with some spacing. [`RegLayout`] is Linux's
//! `regspacing`/`regsize`/`regshift` triple: register `n` lives at byte
//! offset `n * regspacing`, is accessed with a `regsize`-byte read or write,
//! and its 8 bits are found `regshift` bits up in that access
//! (`ipmi_si_port_io.c` `port_inw`: `(inw(..) >> regshift) & 0xff`).

use hw::{Mmio, bitfield};

/// The ISA port the KCS interface is found at by default (`DEFAULT_REGSPACING`
/// 1: data at `0xca2`, status/command at `0xca3`). QEMU `isa-ipmi-kcs`
/// defaults to this.
pub const ISA_KCS_PORT: u16 = 0xca2;
/// The ISA port the BT interface is found at by default (control at `0xe4`,
/// data at `0xe5`, interrupt mask at `0xe6`). QEMU `isa-ipmi-bt` defaults to
/// this.
pub const ISA_BT_PORT: u16 = 0xe4;

// --- KCS -------------------------------------------------------------------

/// KCS register index: the data in/out register (`inputb(io, 0)` /
/// `outputb(io, 0, ..)`).
pub const KCS_DATA: u8 = 0;
/// KCS register index: status on read, command on write (`inputb(io, 1)` /
/// `outputb(io, 1, ..)`).
pub const KCS_STATUS: u8 = 1;
/// Bytes of register space a KCS interface reserves (`init_kcs_data` returns 2).
pub const KCS_REGS: u8 = 2;

bitfield! {
    /// The KCS status register (IPMI 2.0 table 9-2), read at [`KCS_STATUS`].
    pub struct KcsStatus(u8) {
        /// Output buffer full: the BMC has placed a byte in the data register.
        OBF: [0],
        /// Input buffer full: the BMC has not yet consumed the host's last write.
        IBF: [1],
        /// Attention: the BMC has a message for the SMS.
        ATN: [2],
        /// OEM-defined bits.
        OEM: [3..6],
        /// The BMC's state: `KCS_IDLE_STATE`, `KCS_READ_STATE`,
        /// `KCS_WRITE_STATE`, `KCS_ERROR_STATE` (`GET_STATUS_STATE`).
        STATE: [6..8],
    }
}

/// `KCS_OBF`: output buffer full.
pub const KCS_OBF: u8 = 0x01;
/// `KCS_IBF`: input buffer full.
pub const KCS_IBF: u8 = 0x02;
/// `KCS_ATN`: attention.
pub const KCS_ATN: u8 = 0x04;
/// `KCS_IDLE_STATE`.
pub const KCS_IDLE_STATE: u8 = 0;
/// `KCS_READ_STATE`.
pub const KCS_READ_STATE: u8 = 1;
/// `KCS_WRITE_STATE`.
pub const KCS_WRITE_STATE: u8 = 2;
/// `KCS_ERROR_STATE`.
pub const KCS_ERROR_STATE: u8 = 3;

/// `GET_STATUS_STATE(status)`: bits 7:6.
#[inline(always)]
#[must_use]
pub const fn kcs_state(status: u8) -> u8 {
    (status >> 6) & 0x03
}

/// KCS control code `KCS_GET_STATUS_ABORT`: abort the current transaction
/// and report the error status.
pub const KCS_GET_STATUS_ABORT: u8 = 0x60;
/// KCS control code `KCS_WRITE_START`: the next data byte begins a request.
pub const KCS_WRITE_START: u8 = 0x61;
/// KCS control code `KCS_WRITE_END`: the next data byte is the last.
pub const KCS_WRITE_END: u8 = 0x62;
/// KCS control code `KCS_READ_BYTE`: written to the *data* register to
/// acknowledge a response byte and ask for the next.
pub const KCS_READ_BYTE: u8 = 0x68;

// --- BT ----------------------------------------------------------------------

/// BT register index: the control/status register (`BT_STATUS` / `BT_CONTROL`).
pub const BT_CTRL: u8 = 0;
/// BT register index: the host-to-BMC / BMC-to-host data buffer
/// (`HOST2BMC` / `BMC2HOST`).
pub const BT_DATA: u8 = 1;
/// BT register index: the interrupt mask register (`BT_INTMASK_R/W`).
pub const BT_INTMASK: u8 = 2;
/// Bytes of register space a BT interface reserves (`bt_init_data` returns 3).
pub const BT_REGS: u8 = 3;

bitfield! {
    /// The BT control register (IPMI 2.0 table 11-1). Most bits are
    /// *toggles*: writing a 1 flips or clears them, writing a 0 does nothing
    /// (`ipmi_bt_sm.c`: "write once to set it, once more to clear it").
    pub struct BtCtrl(u8) {
        /// `BT_CLR_WR_PTR`: write 1 to reset the host-to-BMC write pointer.
        CLR_WR_PTR: [0],
        /// `BT_CLR_RD_PTR`: write 1 to reset the BMC-to-host read pointer.
        CLR_RD_PTR: [1],
        /// `BT_H2B_ATN`: host sets it when a request is in the buffer; the
        /// BMC clears it when it has taken the request.
        H2B_ATN: [2],
        /// `BT_B2H_ATN`: the BMC sets it when a response is ready; the host
        /// writes 1 to clear it.
        B2H_ATN: [3],
        /// `BT_SMS_ATN`: the BMC has a message for the SMS; write 1 to clear.
        SMS_ATN: [4],
        /// `BT_OEM0`.
        OEM0: [5],
        /// `BT_H_BUSY`: host busy, toggled by the host.
        H_BUSY: [6],
        /// `BT_B_BUSY`: BMC busy, read only.
        B_BUSY: [7],
    }
}

/// `BT_CLR_WR_PTR`.
pub const BT_CLR_WR_PTR: u8 = 0x01;
/// `BT_CLR_RD_PTR`.
pub const BT_CLR_RD_PTR: u8 = 0x02;
/// `BT_H2B_ATN`.
pub const BT_H2B_ATN: u8 = 0x04;
/// `BT_B2H_ATN`.
pub const BT_B2H_ATN: u8 = 0x08;
/// `BT_SMS_ATN`.
pub const BT_SMS_ATN: u8 = 0x10;
/// `BT_OEM0`.
pub const BT_OEM0: u8 = 0x20;
/// `BT_H_BUSY`.
pub const BT_H_BUSY: u8 = 0x40;
/// `BT_B_BUSY`.
pub const BT_B_BUSY: u8 = 0x80;

bitfield! {
    /// The BT interrupt mask register.
    pub struct BtIntmask(u8) {
        /// `IPMI_BT_INTMASK_ENABLE_IRQ_BIT`: enable the B2H_ATN interrupt.
        B2H_IRQEN: [0],
        /// `IPMI_BT_INTMASK_CLEAR_IRQ_BIT`: interrupt pending; write 1 to clear.
        B2H_IRQ: [1],
        /// `BT_BMC_HWRST`: write 1 to reset the BMC's interface ("optional").
        BMC_HWRST: [7],
    }
}

/// `BT_INTMASK_B2H_IRQEN` (`IPMI_BT_INTMASK_ENABLE_IRQ_BIT`).
pub const BT_INTMASK_B2H_IRQEN: u8 = 0x01;
/// `BT_INTMASK_B2H_IRQ` (`IPMI_BT_INTMASK_CLEAR_IRQ_BIT`).
pub const BT_INTMASK_B2H_IRQ: u8 = 0x02;
/// `BT_BMC_HWRST`.
pub const BT_BMC_HWRST: u8 = 0x80;

// --- Geometry ------------------------------------------------------------------

/// The KCS registers as a [`hw::regs!`] map at the default layout (byte
/// registers one apart, [`RegLayout::DEFAULT`]), for tracing and decoding.
/// The driver reaches them through [`RegLayout`], which scales the same
/// indices by `regspacing`.
pub mod kcs_map {
    use super::KcsStatus;

    hw::regs! {
        /// KCS (IPMI 2.0 9.2). No DMA: every row is `unordered`.
        pub map KCS {
            /// Data in/out (`KCS_DATA`).
            DATA: u8 = super::KCS_DATA as usize, unordered;
            /// Status on read, command on write (`KCS_STATUS`).
            STATUS: KcsStatus = super::KCS_STATUS as usize, unordered;
        }
    }
}

/// The BT registers as a [`hw::regs!`] map at the default layout; see
/// [`kcs_map`].
pub mod bt_map {
    use super::{BtCtrl, BtIntmask};

    hw::regs! {
        /// BT (IPMI 2.0 11.6). Every row is `unordered`.
        pub map BT {
            /// Control and status (`BT_CTRL`).
            CTRL: BtCtrl = super::BT_CTRL as usize, unordered;
            /// The `HOST2BMC`/`BMC2HOST` buffers (`BT_DATA`).
            DATA: u8 = super::BT_DATA as usize, unordered;
            /// Interrupt mask (`BT_INTMASK`).
            INTMASK: BtIntmask = super::BT_INTMASK as usize, unordered;
        }
    }
}

/// `DEFAULT_REGSPACING` (`ipmi_si.h`).
pub const DEFAULT_REGSPACING: u8 = 1;
/// `DEFAULT_REGSIZE` (`ipmi_si.h`).
pub const DEFAULT_REGSIZE: u8 = 1;

/// Where the byte registers of an interface sit inside its `Mmio` region:
/// Linux `struct si_sm_io { regspacing, regsize, regshift }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RegLayout {
    /// Bytes between consecutive registers (`regspacing`, at least `regsize`).
    pub regspacing: u8,
    /// Width of each access in bytes: 1, 2 or 4 (`regsize`).
    pub regsize: u8,
    /// Bit position of the register's byte inside the access (`regshift`,
    /// below `regsize * 8`).
    pub regshift: u8,
}

impl RegLayout {
    /// The ISA defaults: byte registers one byte apart.
    pub const DEFAULT: Self = Self {
        regspacing: DEFAULT_REGSPACING,
        regsize: DEFAULT_REGSIZE,
        regshift: 0,
    };

    /// Is this a geometry `ipmi_si` would accept (`regsize` 1, 2 or 4,
    /// `regspacing` at least `regsize`), with the register's byte wholly
    /// inside the access (`regshift <= 8 * (regsize - 1)`)? Linux does not
    /// check the last; a larger shift silently drops the top bits of every
    /// write (`outw(data << regshift)`), so here it is rejected.
    #[must_use]
    pub const fn is_valid(self) -> bool {
        matches!(self.regsize, 1 | 2 | 4)
            && self.regshift <= (self.regsize - 1) * 8
            && self.regspacing >= self.regsize
    }

    /// Byte offset of register `idx` (`addr + idx * regspacing`).
    #[inline(always)]
    #[must_use]
    pub const fn offset(self, idx: u8) -> usize {
        idx as usize * self.regspacing as usize
    }

    /// Bytes of region an interface with `regs` registers spans.
    #[must_use]
    pub const fn span(self, regs: u8) -> usize {
        self.offset(regs - 1) + self.regsize as usize
    }

    /// Read register `idx` (`port_inb`/`port_inw`/`port_inl`,
    /// `intf_mem_inb`/`inw`/`inl`).
    #[inline(always)]
    pub fn read<M: Mmio + ?Sized>(self, regs: &M, idx: u8) -> u8 {
        let off = self.offset(idx);
        match self.regsize {
            2 => (regs.read16(off) >> self.regshift) as u8,
            4 => (regs.read32(off) >> self.regshift) as u8,
            _ => regs.read8(off),
        }
    }

    /// Write register `idx` (`port_outb`/`port_outw`/`port_outl`).
    #[inline(always)]
    pub fn write<M: Mmio + ?Sized>(self, regs: &M, idx: u8, value: u8) {
        let off = self.offset(idx);
        match self.regsize {
            2 => regs.write16(off, u16::from(value) << self.regshift),
            4 => regs.write32(off, u32::from(value) << self.regshift),
            _ => regs.write8(off, value),
        }
    }
}

impl Default for RegLayout {
    fn default() -> Self {
        Self::DEFAULT
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn layout_validity() {
        assert!(RegLayout::DEFAULT.is_valid());
        assert!(
            RegLayout {
                regspacing: 4,
                regsize: 4,
                regshift: 8
            }
            .is_valid()
        );
        assert!(
            !RegLayout {
                regspacing: 1,
                regsize: 3,
                regshift: 0
            }
            .is_valid()
        );
        assert!(
            !RegLayout {
                regspacing: 1,
                regsize: 2,
                regshift: 0
            }
            .is_valid()
        );
        assert!(
            !RegLayout {
                regspacing: 1,
                regsize: 1,
                regshift: 8
            }
            .is_valid()
        );
        assert_eq!(RegLayout::DEFAULT.span(KCS_REGS), 2);
        assert_eq!(RegLayout::DEFAULT.span(BT_REGS), 3);
        assert_eq!(kcs_state(0xc3), KCS_ERROR_STATE);
        assert_eq!(kcs_state(0x80), KCS_WRITE_STATE);
        assert_eq!(KcsStatus(0x82).get(KcsStatus::STATE), KCS_WRITE_STATE);
        assert!(KcsStatus(0x82).is_set(KcsStatus::IBF));
    }

    proptest! {
        /// Every geometry round-trips a byte through the access width and
        /// shift Linux would use, at the offset Linux would compute.
        #[test]
        fn read_write_roundtrip(idx in 0u8..3, v: u8, size in prop::sample::select(vec![1u8, 2, 4]), spacing_extra in 0u8..3, shift_byte in 0u8..4) {
            let regshift = (shift_byte % size) * 8;
            let layout = RegLayout { regspacing: size + spacing_extra * size, regsize: size, regshift };
            prop_assert!(layout.is_valid());
            let m = ArrayMmio::<16>::new();
            layout.write(&m, idx, v);
            prop_assert_eq!(layout.read(&m, idx), v);
            let off = layout.offset(idx);
            prop_assert_eq!(off, idx as usize * layout.regspacing as usize);
            // The byte landed `regshift` bits up in the access at `off`.
            let word = m.word(off & !3) >> (((off & 3) * 8) as u32 + u32::from(regshift));
            prop_assert_eq!(word as u8, v);
        }
    }
}
