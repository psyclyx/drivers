//! Command buffer entries (AMD IOMMU specification §2.4 "Commands"; Linux
//! `iommu.c` `build_completion_wait()`, `build_inv_dte()`,
//! `build_inv_address()`, `build_inv_iommu_pages()`,
//! `build_inv_iotlb_pages()`, `build_inv_all()`, `build_inv_irt()`,
//! `CMD_SET_TYPE`).
//!
//! A command is 128 bits, four little-endian dwords; the opcode is bits
//! 31:28 of dword 1. Pure encode/decode.

/// Bytes per command.
pub const CMD_SIZE: usize = 16;

/// `CMD_COMPL_WAIT`.
pub const CMD_COMPL_WAIT: u8 = 0x01;
/// `CMD_INV_DEV_ENTRY`.
pub const CMD_INV_DEV_ENTRY: u8 = 0x02;
/// `CMD_INV_IOMMU_PAGES`.
pub const CMD_INV_IOMMU_PAGES: u8 = 0x03;
/// `CMD_INV_IOTLB_PAGES`.
pub const CMD_INV_IOTLB_PAGES: u8 = 0x04;
/// `CMD_INV_IRT`.
pub const CMD_INV_IRT: u8 = 0x05;
/// `CMD_COMPLETE_PPR`.
pub const CMD_COMPLETE_PPR: u8 = 0x07;
/// `CMD_INV_ALL`.
pub const CMD_INV_ALL: u8 = 0x08;

/// `CMD_COMPL_WAIT_STORE_MASK`: write the data to the address.
pub const CMD_COMPL_WAIT_STORE: u32 = 0x01;
/// `CMD_COMPL_WAIT_INT_MASK`: raise the completion-wait interrupt.
pub const CMD_COMPL_WAIT_INT: u32 = 0x02;
/// `CMD_INV_IOMMU_PAGES_SIZE_MASK`: `S`, the address encodes a range.
pub const CMD_INV_IOMMU_PAGES_SIZE: u64 = 0x01;
/// `CMD_INV_IOMMU_PAGES_PDE_MASK`: invalidate cached directory entries too.
pub const CMD_INV_IOMMU_PAGES_PDE: u32 = 0x02;
/// `CMD_INV_IOMMU_PAGES_GN_MASK`: guest (PASID) addresses.
pub const CMD_INV_IOMMU_PAGES_GN: u32 = 0x04;
/// `CMD_INV_IOMMU_ALL_PAGES_ADDRESS`: with `S`, every page.
pub const CMD_INV_IOMMU_ALL_PAGES_ADDRESS: u64 = 0x7fff_ffff_ffff_f000;

/// One command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Cmd(pub [u32; 4]);

impl Cmd {
    const fn typed(mut d: [u32; 4], op: u8) -> Self {
        d[1] |= (op as u32) << 28;
        Self(d)
    }

    /// `COMPLETION_WAIT` with a store (Linux `build_completion_wait()`):
    /// once every earlier command has completed, the IOMMU writes the
    /// 64-bit `data` to `addr` (8-byte aligned).
    #[must_use]
    pub const fn completion_wait(addr: u64, data: u64) -> Self {
        Self::typed(
            [
                (addr as u32 & !7) | CMD_COMPL_WAIT_STORE,
                (addr >> 32) as u32 & 0x000f_ffff,
                data as u32,
                (data >> 32) as u32,
            ],
            CMD_COMPL_WAIT,
        )
    }

    /// `INVALIDATE_DEVTAB_ENTRY` (Linux `build_inv_dte()`).
    #[must_use]
    pub const fn inv_dte(devid: u16) -> Self {
        Self::typed([devid as u32, 0, 0, 0], CMD_INV_DEV_ENTRY)
    }

    /// `INVALIDATE_IOMMU_PAGES` for `address..=last` of domain `domid`
    /// (Linux `build_inv_iommu_pages()` without a PASID); `pde` also drops
    /// cached directory entries.
    #[must_use]
    pub const fn inv_iommu_pages(domid: u16, address: u64, last: u64, pde: bool) -> Self {
        let a = inv_address(address, last);
        let flags = if pde { CMD_INV_IOMMU_PAGES_PDE } else { 0 };
        Self::typed(
            [0, domid as u32, a as u32 | flags, (a >> 32) as u32],
            CMD_INV_IOMMU_PAGES,
        )
    }

    /// `INVALIDATE_IOTLB_PAGES` for a device's IOTLB (ATS), `address..=last`
    /// (Linux `build_inv_iotlb_pages()` without a PASID; Linux also puts
    /// the device id in dword 1's queue-id field).
    #[must_use]
    pub const fn inv_iotlb_pages(devid: u16, qdep: u8, address: u64, last: u64) -> Self {
        let a = inv_address(address, last);
        Self::typed(
            [
                devid as u32 | ((qdep as u32) << 24),
                devid as u32,
                a as u32,
                (a >> 32) as u32,
            ],
            CMD_INV_IOTLB_PAGES,
        )
    }

    /// `INVALIDATE_IOMMU_ALL` (Linux `build_inv_all()`; needs `FEATURE_IA`).
    #[must_use]
    pub const fn inv_all() -> Self {
        Self::typed([0; 4], CMD_INV_ALL)
    }

    /// `INVALIDATE_INTERRUPT_TABLE` (Linux `build_inv_irt()`).
    #[must_use]
    pub const fn inv_irt(devid: u16) -> Self {
        Self::typed([devid as u32, 0, 0, 0], CMD_INV_IRT)
    }

    /// The opcode.
    #[must_use]
    pub const fn opcode(self) -> u8 {
        (self.0[1] >> 28) as u8
    }
    /// The device id field (dword 0, bits 15:0).
    #[must_use]
    pub const fn devid(self) -> u16 {
        self.0[0] as u16
    }
    /// `INVALIDATE_IOMMU_PAGES`'s domain id.
    #[must_use]
    pub const fn domid(self) -> u16 {
        self.0[1] as u16
    }
    /// The 64-bit address field of dwords 2 and 3, flag bits included.
    #[must_use]
    pub const fn address_field(self) -> u64 {
        self.0[2] as u64 | ((self.0[3] as u64) << 32)
    }
    /// `COMPLETION_WAIT`'s store address.
    #[must_use]
    pub const fn store_address(self) -> u64 {
        (self.0[0] as u64 & !7) | (((self.0[1] & 0x000f_ffff) as u64) << 32)
    }
    /// `COMPLETION_WAIT`'s store data.
    #[must_use]
    pub const fn store_data(self) -> u64 {
        self.address_field()
    }
    /// `COMPLETION_WAIT` with the store flag.
    #[must_use]
    pub const fn stores(self) -> bool {
        self.0[0] & CMD_COMPL_WAIT_STORE != 0
    }
    /// An invalidation's `PDE` flag.
    #[must_use]
    pub const fn pde(self) -> bool {
        self.0[2] & CMD_INV_IOMMU_PAGES_PDE != 0
    }

    /// Little-endian bytes.
    #[must_use]
    pub fn to_bytes(self) -> [u8; CMD_SIZE] {
        let mut b = [0u8; CMD_SIZE];
        for (i, d) in self.0.iter().enumerate() {
            b[i * 4..i * 4 + 4].copy_from_slice(&d.to_le_bytes());
        }
        b
    }
    /// From little-endian bytes.
    #[must_use]
    pub fn from_bytes(b: &[u8; CMD_SIZE]) -> Self {
        let mut d = [0u32; 4];
        for (i, v) in d.iter_mut().enumerate() {
            *v = u32::from_le_bytes([b[i * 4], b[i * 4 + 1], b[i * 4 + 2], b[i * 4 + 3]]);
        }
        Self(d)
    }
}

/// Linux `build_inv_address()`: the address field naming the naturally
/// aligned power-of-two block that covers `address..=last` (`address <=
/// last`): one page as its address, a larger block as its address with
/// bits `12..size_lg2 - 1` set and `S`, everything past 2^52 as
/// [`CMD_INV_IOMMU_ALL_PAGES_ADDRESS`] with `S` (AMD IOMMU spec Table 14,
/// "Example Page Size Encodings").
#[must_use]
pub const fn inv_address(address: u64, last: u64) -> u64 {
    let address = address & !0xfff;
    let x = address ^ last;
    let sz_lg2 = 64 - x.leading_zeros();
    if sz_lg2 <= 12 {
        return address;
    }
    if sz_lg2 > 52 {
        return CMD_INV_IOMMU_ALL_PAGES_ADDRESS | CMD_INV_IOMMU_PAGES_SIZE;
    }
    // address has bit sz_lg2 - 1 clear (it is <= last and they first
    // differ there), so only the ones below it are added; 8 KiB needs none.
    let ones = if sz_lg2 > 13 {
        (u64::MAX >> (64 - (sz_lg2 - 13))) << 12
    } else {
        0
    };
    address | ones | CMD_INV_IOMMU_PAGES_SIZE
}

/// What an address field invalidates (the IOMMU's reading of
/// [`inv_address`]; QEMU `amdvi_decode_invalidation_size()`): the first
/// byte and the size, `None` for every page.
#[must_use]
pub const fn decode_inv_address(field: u64) -> Option<(u64, u64)> {
    let addr = field & !0xfff;
    if field & CMD_INV_IOMMU_PAGES_SIZE == 0 {
        return Some((addr, 4096));
    }
    let ones = (addr | 0xfff).trailing_ones();
    if ones >= 51 {
        return None;
    }
    let size = 1u64 << (ones + 1);
    Some((addr & !(size - 1), size))
}

/// The pieces Linux's `amd_iommu_domain_flush_pages()` splits a range into
/// when the IOMMU caches not-present entries (a virtual IOMMU): starting at
/// `address`, the last byte of the largest naturally aligned block that
/// fits in `address..=last`. Repeat from one past it until past `last`.
#[must_use]
pub const fn aligned_piece(address: u64, last: u64) -> u64 {
    let span = last - address;
    let mut sz_lg2 = if span == u64::MAX {
        64
    } else {
        (span + 1).ilog2()
    };
    if address != 0 && address.trailing_zeros() < sz_lg2 {
        sz_lg2 = address.trailing_zeros();
    }
    if sz_lg2 >= 64 {
        u64::MAX
    } else {
        address + ((1u64 << sz_lg2) - 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_encodings() {
        let c = Cmd::completion_wait(0x1_2345_6788, 7);
        assert_eq!(c.0, [0x2345_6789, 0x1000_0001, 7, 0]);
        assert_eq!(
            (c.opcode(), c.store_address(), c.store_data()),
            (1, 0x1_2345_6788, 7)
        );
        assert_eq!(Cmd::inv_dte(0x18).0, [0x18, 0x2000_0000, 0, 0]);
        assert_eq!(Cmd::inv_all().0, [0, 0x8000_0000, 0, 0]);
        let p = Cmd::inv_iommu_pages(3, 0x4000_0000, 0x4000_0fff, false);
        assert_eq!(p.0, [0, 0x3000_0003, 0x4000_0000, 0]);
        let all = Cmd::inv_iommu_pages(3, 0, u64::MAX, true);
        assert_eq!(all.address_field(), CMD_INV_IOMMU_ALL_PAGES_ADDRESS | 3);
        assert!(all.pde());
        assert_eq!(Cmd::from_bytes(&p.to_bytes()), p);
        let t = Cmd::inv_iotlb_pages(0x18, 32, 0, 0xfff);
        assert_eq!(t.0[0], 0x18 | (32 << 24));
        assert_eq!(t.opcode(), CMD_INV_IOTLB_PAGES);
    }

    #[test]
    fn inv_addresses() {
        assert_eq!(inv_address(0x1234_5678, 0x1234_5fff), 0x1234_5000);
        // 8 KiB: S, no ones.
        assert_eq!(inv_address(0x2000, 0x3fff), 0x2001);
        assert_eq!(decode_inv_address(0x2001), Some((0x2000, 0x2000)));
        // 2 MiB at 0x4000_0000: ones in bits 19:12.
        assert_eq!(inv_address(0x4000_0000, 0x401f_ffff), 0x400f_f001);
        assert_eq!(
            decode_inv_address(0x400f_f001),
            Some((0x4000_0000, 2 << 20))
        );
        assert_eq!(decode_inv_address(inv_address(0, u64::MAX)), None);
        // A range straddling a boundary covers the enclosing block.
        let f = inv_address(0x1f_f000, 0x20_0fff);
        assert_eq!(decode_inv_address(f), Some((0, 4 << 20)));
    }

    #[test]
    fn np_cache_pieces() {
        let mut a = 0x1000u64;
        let last = 0x6fff;
        let mut v = std::vec::Vec::new();
        while a <= last {
            let e = aligned_piece(a, last);
            v.push((a, e));
            a = e + 1;
        }
        assert_eq!(
            v,
            [
                (0x1000, 0x1fff),
                (0x2000, 0x3fff),
                (0x4000, 0x5fff),
                (0x6000, 0x6fff)
            ]
        );
        assert_eq!(aligned_piece(0, u64::MAX), u64::MAX);
    }
}
