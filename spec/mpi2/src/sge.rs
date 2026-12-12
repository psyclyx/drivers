//! Scatter/gather elements (`mpi2.h`): MPI simple and chain elements
//! with 64-bit addresses (`MPI2_SGE_SIMPLE64`, `MPI2_SGE_CHAIN64`, the
//! SAS 2.0 format) and IEEE elements (`MPI2_IEEE_SGE_SIMPLE64`,
//! `MPI25_IEEE_SGE_CHAIN64`, MPI 2.5 and MegaRAID Fusion). One element at
//! a time: how many fit a frame and how a list chains is each host's
//! (`_base_build_sg_scmd*()`, `megasas_make_sgl_fusion()`).

use hw::ByteSource;

use crate::le::{put32, put64};

/// `sizeof(Mpi2SGESimple64_t)`.
pub const MPI_SGE_BYTES: usize = 12;
/// `sizeof(Mpi2IeeeSgeSimple64_t)` (and `MPI25_IEEE_SGE_CHAIN64`).
pub const IEEE_SGE_BYTES: usize = 16;

/// MPI SGE flags (`MPI2_SGE_FLAGS_*`, the top byte of `FlagsLength`).
pub mod mpi {
    /// `MPI2_SGE_FLAGS_LAST_ELEMENT`.
    pub const LAST_ELEMENT: u8 = 0x80;
    /// `MPI2_SGE_FLAGS_END_OF_BUFFER`.
    pub const END_OF_BUFFER: u8 = 0x40;
    /// `MPI2_SGE_FLAGS_ELEMENT_TYPE_MASK`.
    pub const ELEMENT_MASK: u8 = 0x30;
    /// `MPI2_SGE_FLAGS_SIMPLE_ELEMENT`.
    pub const SIMPLE_ELEMENT: u8 = 0x10;
    /// `MPI2_SGE_FLAGS_CHAIN_ELEMENT`.
    pub const CHAIN_ELEMENT: u8 = 0x30;
    /// `MPI2_SGE_FLAGS_HOST_TO_IOC`.
    pub const HOST_TO_IOC: u8 = 0x04;
    /// `MPI2_SGE_FLAGS_64_BIT_ADDRESSING`.
    pub const ADDRESS_64: u8 = 0x02;
    /// `MPI2_SGE_FLAGS_END_OF_LIST`.
    pub const END_OF_LIST: u8 = 0x01;
    /// `MPI2_SGE_LENGTH_MASK`.
    pub const LENGTH_MASK: u32 = 0x00ff_ffff;
}

/// IEEE SGE flags (`MPI2_IEEE_SGE_FLAGS_*`, `MPI25_IEEE_SGE_FLAGS_*`).
pub mod ieee {
    /// `MPI2_IEEE_SGE_FLAGS_SIMPLE_ELEMENT | MPI2_IEEE_SGE_FLAGS_SYSTEM_ADDR`.
    pub const SIMPLE: u8 = 0x00;
    /// `MPI2_IEEE_SGE_FLAGS_CHAIN_ELEMENT`.
    pub const CHAIN_ELEMENT: u8 = 0x80;
    /// `MPI25_IEEE_SGE_FLAGS_END_OF_LIST`.
    pub const END_OF_LIST: u8 = 0x40;
    /// `MPI2_IEEE_SGE_FLAGS_IOCPLBNTA_ADDR`: the address is in IOC
    /// memory reached through the PCI bus (MegaRAID's chain to an MFI
    /// frame).
    pub const IOCPLBNTA_ADDR: u8 = 0x03;
}

/// An MPI simple element with 64-bit addressing (`_base_add_sg_single_64()`).
#[inline]
#[must_use]
pub fn mpi_simple(flags: u8, len: u32, addr: u64) -> [u8; MPI_SGE_BYTES] {
    let mut e = [0u8; MPI_SGE_BYTES];
    let fl = u32::from(flags | mpi::ADDRESS_64) << 24 | (len & mpi::LENGTH_MASK);
    put32(&mut e, 0, fl);
    put64(&mut e, 4, addr);
    e
}

/// An MPI chain element (`chain_flags | chain_offset | chain_length`):
/// `next` is the `NextChainOffset` (dwords) of the segment it points at.
#[inline]
#[must_use]
pub fn mpi_chain(next: u8, len: u16, addr: u64) -> [u8; MPI_SGE_BYTES] {
    let mut e = [0u8; MPI_SGE_BYTES];
    let fl = u32::from(mpi::CHAIN_ELEMENT | mpi::ADDRESS_64) << 24
        | u32::from(next) << 16
        | u32::from(len);
    put32(&mut e, 0, fl);
    put64(&mut e, 4, addr);
    e
}

/// An IEEE element (`_base_add_sg_single_ieee()`; the chain element of
/// `megasas_make_sgl_fusion()`): `next` is `NextChainOffset` (16-byte
/// units).
#[inline]
#[must_use]
pub fn ieee_element(flags: u8, next: u8, len: u32, addr: u64) -> [u8; IEEE_SGE_BYTES] {
    let mut e = [0u8; IEEE_SGE_BYTES];
    put64(&mut e, 0, addr);
    put32(&mut e, 8, len);
    e[14] = next;
    e[15] = flags;
    e
}

/// An MPI element as read back (for models and SGL walkers).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MpiSge {
    /// The top byte of `FlagsLength` ([`mpi`]).
    pub flags: u8,
    /// `FlagsLength` bits 23:0: a simple element's length, or a chain
    /// element's `NextChainOffset` (23:16) and `Length` (15:0).
    pub length: u32,
    /// `Address`.
    pub addr: u64,
}

impl MpiSge {
    /// Read the element at `at`.
    #[inline]
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, at: usize) -> Self {
        let fl = b.u32_at(at);
        Self {
            flags: (fl >> 24) as u8,
            length: fl & mpi::LENGTH_MASK,
            addr: b.u64_at(at + 4),
        }
    }
    /// A chain element.
    #[inline]
    #[must_use]
    pub const fn is_chain(&self) -> bool {
        self.flags & mpi::ELEMENT_MASK == mpi::CHAIN_ELEMENT
    }
    /// A chain element's `Length`: the bytes of the segment it points at.
    #[inline]
    #[must_use]
    pub const fn chain_length(&self) -> u16 {
        self.length as u16
    }
    /// A chain element's `NextChainOffset`.
    #[inline]
    #[must_use]
    pub const fn next_chain_offset(&self) -> u8 {
        (self.length >> 16) as u8
    }
}

/// An IEEE element as read back (for models and SGL walkers).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IeeeSge {
    /// `Address`.
    pub addr: u64,
    /// `Length`.
    pub len: u32,
    /// `NextChainOffset`.
    pub next: u8,
    /// `Flags` ([`ieee`]).
    pub flags: u8,
}

impl IeeeSge {
    /// Read the element at `at`.
    #[inline]
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, at: usize) -> Self {
        Self {
            addr: b.u64_at(at),
            len: b.u32_at(at + 8),
            next: b.u8_at(at + 14),
            flags: b.u8_at(at + 15),
        }
    }
    /// A chain element.
    #[inline]
    #[must_use]
    pub const fn is_chain(&self) -> bool {
        self.flags & ieee::CHAIN_ELEMENT != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_mpi2_h() {
        // FlagsLength: flags in the top byte, length below; then Address.
        let e = mpi_simple(mpi::SIMPLE_ELEMENT | mpi::END_OF_LIST, 0x200, 0x1_0000_1000);
        assert_eq!(&e[..4], &[0x00, 0x02, 0x00, 0x13]);
        assert_eq!(&e[4..], &0x1_0000_1000u64.to_le_bytes());
        let c = mpi_chain(3, 0x30, 0x8000);
        assert_eq!(&c[..4], &[0x30, 0x00, 0x03, 0x32]);
        let p = MpiSge::parse(&c[..], 0);
        assert!(p.is_chain());
        assert_eq!((p.chain_length(), p.next_chain_offset()), (0x30, 3));
        // Address, Length, Reserved, NextChainOffset, Flags.
        let i = ieee_element(
            ieee::CHAIN_ELEMENT | ieee::IOCPLBNTA_ADDR,
            0,
            256,
            0x8000_0100,
        );
        assert_eq!(&i[..8], &0x8000_0100u64.to_le_bytes());
        assert_eq!(&i[8..16], &[0, 1, 0, 0, 0, 0, 0, 0x83]);
    }

    proptest! {
        #[test]
        fn mpi_simple_round_trips(flags in any::<u8>(), len in 0u32..=mpi::LENGTH_MASK, addr in any::<u64>()) {
            let p = MpiSge::parse(&mpi_simple(flags, len, addr)[..], 0);
            prop_assert_eq!(p, MpiSge { flags: flags | mpi::ADDRESS_64, length: len, addr });
        }

        #[test]
        fn mpi_chain_round_trips(next in any::<u8>(), len in any::<u16>(), addr in any::<u64>()) {
            let p = MpiSge::parse(&mpi_chain(next, len, addr)[..], 0);
            prop_assert!(p.is_chain());
            prop_assert_eq!((p.next_chain_offset(), p.chain_length(), p.addr), (next, len, addr));
        }

        #[test]
        fn ieee_round_trips(flags in any::<u8>(), next in any::<u8>(), len in any::<u32>(), addr in any::<u64>()) {
            let p = IeeeSge::parse(&ieee_element(flags, next, len, addr)[..], 0);
            prop_assert_eq!(p, IeeeSge { addr, len, next, flags });
            prop_assert_eq!(p.is_chain(), flags & ieee::CHAIN_ELEMENT != 0);
        }
    }
}
