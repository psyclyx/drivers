//! Command list, command table and PRDT layouts (AHCI 1.3.1 §4.2.2 and
//! §4.2.3; Linux `struct ahci_cmd_hdr`, `struct ahci_sg`,
//! `ahci_fill_cmd_slot()`, `ahci_fill_sg()`).
//!
//! The command list is 32 headers of 32 bytes (1 KiB, 1 KiB aligned). Each
//! header points at a command table: 64 bytes of command FIS, 16 of ATAPI
//! command, 48 reserved, then the Physical Region Descriptor Table of
//! 16-byte entries (128-byte aligned, `AHCI_CMD_TBL_HDR_SZ = 0x80`). Each
//! PRDT entry carries a bus address and a zero-based byte count of at most
//! 4 MiB with an even length.

use pure_hw::BusAddr;

/// Command headers per list (`AHCI_MAX_CMDS`).
pub const MAX_CMDS: usize = 32;
/// Size of one command header (`AHCI_CMD_SZ`).
pub const CMD_HDR_SIZE: usize = 32;
/// Size of a full command list (`AHCI_CMD_SLOT_SZ`).
pub const CMD_LIST_SIZE: usize = MAX_CMDS * CMD_HDR_SIZE;
/// Alignment of the command list (PxCLB bits 9:0 reserved).
pub const CMD_LIST_ALIGN: u64 = 1024;
/// Offset of the command FIS in a command table.
pub const CMD_TBL_CFIS: usize = 0x00;
/// Offset of the ATAPI command in a command table (`AHCI_CMD_TBL_CDB`).
pub const CMD_TBL_ACMD: usize = 0x40;
/// Length of the ATAPI command field (12 or 16 bytes are used).
pub const CMD_TBL_ACMD_LEN: usize = 16;
/// Offset of the PRDT in a command table (`AHCI_CMD_TBL_HDR_SZ`).
pub const CMD_TBL_PRDT: usize = 0x80;
/// Alignment of a command table (CTBA bits 6:0 reserved).
pub const CMD_TBL_ALIGN: u64 = 128;
/// Size of one PRDT entry.
pub const PRDT_ENTRY_SIZE: usize = 16;
/// PRDT entries Linux allocates per table (`AHCI_MAX_SG`, "hardware max
/// is 64K").
pub const LINUX_MAX_PRDT: usize = 168;
/// Largest PRDT the header's 16-bit PRDTL field can describe.
pub const MAX_PRDT: usize = 65535;
/// Largest byte count one PRDT entry can carry (DBC is 22 bits, zero
/// based: 4 MiB).
pub const PRDT_MAX_BYTES: u32 = 1 << 22;

/// Bytes of command table needed for `prdt_entries` entries
/// (`AHCI_CMD_TBL_SZ` with 168 entries is 2816).
#[must_use]
pub const fn cmd_table_size(prdt_entries: usize) -> usize {
    CMD_TBL_PRDT + prdt_entries * PRDT_ENTRY_SIZE
}

/// PRDT entries that fit in a table of `table_size` bytes.
#[must_use]
pub const fn prdt_capacity(table_size: usize) -> usize {
    if table_size < CMD_TBL_PRDT {
        0
    } else {
        (table_size - CMD_TBL_PRDT) / PRDT_ENTRY_SIZE
    }
}

/// Bit layout of command header dword 0 (`struct ahci_cmd_hdr.opts`).
pub mod hdr {
    /// Command FIS Length in dwords, bits 4:0.
    pub const CFL_MASK: u32 = 0x1f;
    /// ATAPI (`AHCI_CMD_ATAPI`).
    pub const ATAPI: u32 = 1 << 5;
    /// Write, host to device (`AHCI_CMD_WRITE`).
    pub const WRITE: u32 = 1 << 6;
    /// Prefetchable (`AHCI_CMD_PREFETCH`).
    pub const PREFETCH: u32 = 1 << 7;
    /// Reset: the FIS is part of a software reset (`AHCI_CMD_RESET`).
    pub const RESET: u32 = 1 << 8;
    /// BIST (B).
    pub const BIST: u32 = 1 << 9;
    /// Clear Busy upon R_OK (`AHCI_CMD_CLR_BUSY`).
    pub const CLR_BUSY: u32 = 1 << 10;
    /// Port Multiplier Port, bits 15:12 (`pmp << 12`).
    pub const PMP_SHIFT: u32 = 12;
    /// PRDT Length in entries, bits 31:16 (`n_elem << 16`).
    pub const PRDTL_SHIFT: u32 = 16;
}

/// A command header (`struct ahci_cmd_hdr`), 32 bytes, little-endian.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct CmdHeader(pub [u8; CMD_HDR_SIZE]);

/// The fields of a command header, as a value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct CmdHeaderFields {
    /// Command FIS length in dwords (2..=16; 5 for a Register H2D FIS).
    pub cfl: u8,
    /// ATAPI command: the ACMD field is sent as a PACKET.
    pub atapi: bool,
    /// Data direction is host to device.
    pub write: bool,
    /// Prefetchable.
    pub prefetch: bool,
    /// Software reset FIS.
    pub reset: bool,
    /// BIST FIS.
    pub bist: bool,
    /// Clear BSY on R_OK (used with `reset`).
    pub clear_busy: bool,
    /// Port multiplier port.
    pub pmp: u8,
    /// Number of PRDT entries.
    pub prdtl: u16,
    /// PRD Byte Count: bytes transferred, written by the HBA.
    pub prdbc: u32,
    /// Command table base address, 128-byte aligned.
    pub ctba: BusAddr,
}

impl CmdHeaderFields {
    /// Dword 0 as `ahci_fill_cmd_slot()` receives it in `opts`.
    #[must_use]
    pub const fn opts(&self) -> u32 {
        let mut o = (self.cfl as u32) & hdr::CFL_MASK;
        if self.atapi {
            o |= hdr::ATAPI;
        }
        if self.write {
            o |= hdr::WRITE;
        }
        if self.prefetch {
            o |= hdr::PREFETCH;
        }
        if self.reset {
            o |= hdr::RESET;
        }
        if self.bist {
            o |= hdr::BIST;
        }
        if self.clear_busy {
            o |= hdr::CLR_BUSY;
        }
        o |= ((self.pmp & 0xf) as u32) << hdr::PMP_SHIFT;
        o |= (self.prdtl as u32) << hdr::PRDTL_SHIFT;
        o
    }

    /// Fields from an `opts` dword (the inverse of [`opts`](Self::opts)
    /// for the bits it covers).
    #[must_use]
    pub const fn from_opts(o: u32) -> Self {
        Self {
            cfl: (o & hdr::CFL_MASK) as u8,
            atapi: o & hdr::ATAPI != 0,
            write: o & hdr::WRITE != 0,
            prefetch: o & hdr::PREFETCH != 0,
            reset: o & hdr::RESET != 0,
            bist: o & hdr::BIST != 0,
            clear_busy: o & hdr::CLR_BUSY != 0,
            pmp: ((o >> hdr::PMP_SHIFT) & 0xf) as u8,
            prdtl: (o >> hdr::PRDTL_SHIFT) as u16,
            prdbc: 0,
            ctba: BusAddr(0),
        }
    }
}

impl CmdHeader {
    /// Encode. `ahci_fill_cmd_slot()`: `opts`, `status = 0`, `tbl_addr`,
    /// `tbl_addr_hi`; the reserved dwords are zero.
    #[inline]
    #[must_use]
    pub const fn encode(f: &CmdHeaderFields) -> Self {
        let mut b = [0u8; CMD_HDR_SIZE];
        let opts = f.opts().to_le_bytes();
        b[0] = opts[0];
        b[1] = opts[1];
        b[2] = opts[2];
        b[3] = opts[3];
        let prdbc = f.prdbc.to_le_bytes();
        b[4] = prdbc[0];
        b[5] = prdbc[1];
        b[6] = prdbc[2];
        b[7] = prdbc[3];
        let a = f.ctba.0.to_le_bytes();
        b[8] = a[0];
        b[9] = a[1];
        b[10] = a[2];
        b[11] = a[3];
        b[12] = a[4];
        b[13] = a[5];
        b[14] = a[6];
        b[15] = a[7];
        Self(b)
    }

    /// Decode every field.
    #[inline]
    #[must_use]
    pub const fn decode(&self) -> CmdHeaderFields {
        let b = &self.0;
        let opts = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let mut f = CmdHeaderFields::from_opts(opts);
        f.prdbc = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        f.ctba = BusAddr(u64::from_le_bytes([
            b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15],
        ]));
        f
    }

    /// Byte offset of the PRDBC dword, which the HBA writes and the host
    /// may read after completion.
    pub const PRDBC_OFFSET: usize = 4;

    /// The bytes.
    #[inline(always)]
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; CMD_HDR_SIZE] {
        &self.0
    }
}

impl core::fmt::Debug for CmdHeader {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.decode().fmt(f)
    }
}

/// Why a data segment cannot become a PRDT entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrdtError {
    /// Zero length.
    Empty,
    /// Longer than 4 MiB (`PRDT_MAX_BYTES`).
    TooLong(u32),
    /// Odd byte count: DBC must describe an even number of bytes (AHCI
    /// §4.2.3.3, "the value shall be odd").
    OddLength(u32),
    /// Odd bus address: DBA bit 0 is reserved (word aligned).
    Misaligned(BusAddr),
    /// The HBA cannot address 64 bits (`CAP.S64A` clear) and the address
    /// has upper bits set.
    Address64(BusAddr),
    /// The command table has no room for another entry.
    TableFull,
}

/// A PRDT entry (`struct ahci_sg`), 16 bytes, little-endian.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct PrdtEntry(pub [u8; PRDT_ENTRY_SIZE]);

impl PrdtEntry {
    /// Bit 31 of dword 3: Interrupt on Completion (`AHCI_IRQ_ON_SG`).
    pub const IOC: u32 = 1 << 31;
    /// Mask of the Data Byte Count field (22 bits).
    pub const DBC_MASK: u32 = (1 << 22) - 1;

    /// Validate `len`/`addr` and encode (`ahci_fill_sg()`: `addr`,
    /// `addr_hi`, `flags_size = sg_len - 1`). `s64a` is `CAP.S64A`.
    #[inline]
    pub const fn new(addr: BusAddr, len: u32, ioc: bool, s64a: bool) -> Result<Self, PrdtError> {
        if len == 0 {
            return Err(PrdtError::Empty);
        }
        if len > PRDT_MAX_BYTES {
            return Err(PrdtError::TooLong(len));
        }
        if len & 1 != 0 {
            return Err(PrdtError::OddLength(len));
        }
        if addr.0 & 1 != 0 {
            return Err(PrdtError::Misaligned(addr));
        }
        if !s64a && addr.0 >> 32 != 0 {
            return Err(PrdtError::Address64(addr));
        }
        Ok(Self::new_unchecked(addr, len, ioc))
    }

    /// Encode without validation (the caller has checked the rules).
    #[inline]
    #[must_use]
    pub const fn new_unchecked(addr: BusAddr, len: u32, ioc: bool) -> Self {
        let mut b = [0u8; PRDT_ENTRY_SIZE];
        let a = addr.0.to_le_bytes();
        b[0] = a[0];
        b[1] = a[1];
        b[2] = a[2];
        b[3] = a[3];
        b[4] = a[4];
        b[5] = a[5];
        b[6] = a[6];
        b[7] = a[7];
        let mut dw3 = (len - 1) & Self::DBC_MASK;
        if ioc {
            dw3 |= Self::IOC;
        }
        let d = dw3.to_le_bytes();
        b[12] = d[0];
        b[13] = d[1];
        b[14] = d[2];
        b[15] = d[3];
        Self(b)
    }

    /// Data base address.
    #[inline]
    #[must_use]
    pub const fn addr(&self) -> BusAddr {
        let b = &self.0;
        BusAddr(u64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }
    /// Byte count (DBC + 1).
    #[inline]
    #[must_use]
    pub const fn byte_count(&self) -> u32 {
        let b = &self.0;
        (u32::from_le_bytes([b[12], b[13], b[14], b[15]]) & Self::DBC_MASK) + 1
    }
    /// Interrupt on Completion.
    #[inline]
    #[must_use]
    pub const fn ioc(&self) -> bool {
        self.0[15] & 0x80 != 0
    }
    /// The bytes.
    #[inline(always)]
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; PRDT_ENTRY_SIZE] {
        &self.0
    }
}

impl core::fmt::Debug for PrdtEntry {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "PrdtEntry({:#x}+{} ioc={})",
            self.addr(),
            self.byte_count(),
            self.ioc()
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn sizes_match_ahci_h() {
        assert_eq!(CMD_LIST_SIZE, 1024);
        assert_eq!(cmd_table_size(LINUX_MAX_PRDT), 0x80 + 168 * 16);
        assert_eq!(cmd_table_size(LINUX_MAX_PRDT) % CMD_TBL_ALIGN as usize, 0);
        assert_eq!(prdt_capacity(cmd_table_size(7)), 7);
        assert_eq!(prdt_capacity(0x10), 0);
    }

    #[test]
    fn header_opts_match_ahci_qc_prep() {
        // opts = cmd_fis_len | n_elem << 16 | pmp << 12 | AHCI_CMD_WRITE
        let f = CmdHeaderFields {
            cfl: 5,
            write: true,
            pmp: 3,
            prdtl: 7,
            ctba: BusAddr(0x1_2345_6780),
            ..Default::default()
        };
        assert_eq!(f.opts(), 5 | (7 << 16) | (3 << 12) | (1 << 6));
        let h = CmdHeader::encode(&f);
        assert_eq!(&h.0[8..16], &0x1_2345_6780u64.to_le_bytes());
        assert_eq!(h.decode(), f);
        // the softreset header: cmd_fis_len | AHCI_CMD_RESET | AHCI_CMD_CLR_BUSY
        let r = CmdHeaderFields {
            cfl: 5,
            reset: true,
            clear_busy: true,
            ..Default::default()
        };
        assert_eq!(r.opts(), 5 | (1 << 8) | (1 << 10));
        let a = CmdHeaderFields {
            cfl: 5,
            atapi: true,
            prefetch: true,
            ..Default::default()
        };
        assert_eq!(a.opts(), 5 | (1 << 5) | (1 << 7));
    }

    #[test]
    fn prdt_rules() {
        assert_eq!(
            PrdtEntry::new(BusAddr(0x1000), 0, false, true),
            Err(PrdtError::Empty)
        );
        assert_eq!(
            PrdtEntry::new(BusAddr(0x1000), 3, false, true),
            Err(PrdtError::OddLength(3))
        );
        assert_eq!(
            PrdtEntry::new(BusAddr(0x1001), 2, false, true),
            Err(PrdtError::Misaligned(BusAddr(0x1001)))
        );
        assert_eq!(
            PrdtEntry::new(BusAddr(0x1000), PRDT_MAX_BYTES + 2, false, true),
            Err(PrdtError::TooLong(PRDT_MAX_BYTES + 2))
        );
        assert_eq!(
            PrdtEntry::new(BusAddr(1 << 32), 2, false, false),
            Err(PrdtError::Address64(BusAddr(1 << 32)))
        );
        let e = PrdtEntry::new(BusAddr(1 << 32), PRDT_MAX_BYTES, true, true).unwrap();
        assert_eq!(e.byte_count(), PRDT_MAX_BYTES);
        assert_eq!(e.addr(), BusAddr(1 << 32));
        assert!(e.ioc());
        // flags_size = sg_len - 1
        assert_eq!(
            u32::from_le_bytes(e.0[12..16].try_into().unwrap()) & 0x3f_ffff,
            PRDT_MAX_BYTES - 1
        );
    }

    proptest! {
        #[test]
        fn header_roundtrip(cfl in 0u8..32, flags: [bool; 6], pmp in 0u8..16, prdtl: u16, prdbc: u32, ctba: u64) {
            let f = CmdHeaderFields {
                cfl, atapi: flags[0], write: flags[1], prefetch: flags[2], reset: flags[3],
                bist: flags[4], clear_busy: flags[5], pmp, prdtl, prdbc, ctba: BusAddr(ctba),
            };
            prop_assert_eq!(CmdHeader::encode(&f).decode(), f);
        }

        #[test]
        fn prdt_roundtrip(addr in (0u64..(1 << 62)).prop_map(|a| a & !1), len in 1u32..=(PRDT_MAX_BYTES / 2), ioc: bool) {
            let len = len * 2;
            let e = PrdtEntry::new(BusAddr(addr), len, ioc, true).unwrap();
            prop_assert_eq!(e.addr(), BusAddr(addr));
            prop_assert_eq!(e.byte_count(), len);
            prop_assert_eq!(e.ioc(), ioc);
        }
    }
}
