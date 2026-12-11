//! The cycle control words of both sequencers and the arithmetic around
//! them: the hardware sequencer's `HSFSTS_CTL` (`intel_spi_hw_cycle`,
//! `intel_spi_read`, `intel_spi_write`, `intel_spi_erase`), the software
//! sequencer's `SSFSTS_CTL` (`intel_spi_sw_cycle`), the 64-byte / 4 KiB
//! block split, the `FDATA` FIFO packing and the `OPMENU` lookups.

use crate::regs::{HsfstsCtl, INTEL_SPI_FIFO_SZ, SsfstsCtl};

/// `HSFSTS_CTL_FCYCLE_*`: what the hardware sequencer does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u32)]
pub enum FCycle {
    /// `HSFSTS_CTL_FCYCLE_READ`.
    Read = 0x00,
    /// `HSFSTS_CTL_FCYCLE_WRITE`.
    Write = 0x02,
    /// `HSFSTS_CTL_FCYCLE_ERASE`: a 4 KiB block (`LVSCC`/`UVSCC`'s opcode).
    Erase = 0x03,
    /// `HSFSTS_CTL_FCYCLE_ERASE_64K`.
    Erase64K = 0x04,
    /// `HSFSTS_CTL_FCYCLE_RDSFDP`.
    RdSfdp = 0x05,
    /// `HSFSTS_CTL_FCYCLE_RDID`.
    RdId = 0x06,
    /// `HSFSTS_CTL_FCYCLE_WRSR`.
    WrSr = 0x07,
    /// `HSFSTS_CTL_FCYCLE_RDSR`.
    RdSr = 0x08,
}

impl FCycle {
    /// Decode the `FCYCLE` field.
    #[must_use]
    pub const fn from_bits(v: u32) -> Option<Self> {
        Some(match v {
            0x00 => Self::Read,
            0x02 => Self::Write,
            0x03 => Self::Erase,
            0x04 => Self::Erase64K,
            0x05 => Self::RdSfdp,
            0x06 => Self::RdId,
            0x07 => Self::WrSr,
            0x08 => Self::RdSr,
            _ => return None,
        })
    }
    /// Does the cycle move data through the FIFO?
    #[must_use]
    pub const fn has_data(self) -> bool {
        !matches!(self, Self::Erase | Self::Erase64K)
    }
}

/// The `HSFSTS_CTL` value that starts `cycle` moving `len` bytes (1..=64;
/// ignored for an erase), from the register's current value `cur`: the
/// cycle and count replaced, the status bits written back as ones to
/// clear them (`AEL` too when `clear_ael`: the read, write and erase
/// paths clear it, `intel_spi_hw_cycle` does not), `FGO` set.
#[must_use]
pub fn hw_go(cur: HsfstsCtl, cycle: FCycle, len: usize, clear_ael: bool) -> HsfstsCtl {
    let mut v = cur
        .without(HsfstsCtl::FCYCLE)
        .without(HsfstsCtl::FDBC)
        .with(HsfstsCtl::FCERR, 1)
        .with(HsfstsCtl::FDONE, 1)
        .with(HsfstsCtl::FCYCLE, cycle as u32)
        .with(HsfstsCtl::FGO, 1);
    if clear_ael {
        v = v.with(HsfstsCtl::AEL, 1);
    }
    if cycle.has_data() && len > 0 {
        v = v.with(HsfstsCtl::FDBC, (len - 1) as u32);
    }
    v
}

/// Which `PREOP` byte an atomic sequence uses (`SSFSTS_CTL_SPOP`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Preop {
    /// `PREOP` bits 7:0.
    First,
    /// `PREOP` bits 15:8 (`SPOP` set).
    Second,
}

/// `intel_spi_sw_cycle`'s match of the pending prefix opcode against the
/// two programmed in `PREOP_OPTYPE`'s low half.
#[must_use]
pub const fn preop_slot(preop: u16, opcode: u8) -> Option<Preop> {
    if preop as u8 == opcode {
        Some(Preop::First)
    } else if (preop >> 8) as u8 == opcode {
        Some(Preop::Second)
    } else {
        None
    }
}

/// The `SSFSTS_CTL` value that runs `OPMENU[index]` with `len` data bytes
/// (0..=64), prefixed by `atomic`'s opcode when set: `DBC`/`DS` only with
/// data, `FCERR`/`FDONE` cleared, `SCGO` set.
#[must_use]
pub fn sw_go(index: usize, len: usize, atomic: Option<Preop>) -> SsfstsCtl {
    let mut v = SsfstsCtl(0);
    if len > 0 {
        v = v
            .with(SsfstsCtl::DBC, (len - 1) as u32)
            .with(SsfstsCtl::DS, 1);
    }
    v = v
        .with(SsfstsCtl::COP, index as u32)
        .with(SsfstsCtl::FCERR, 1)
        .with(SsfstsCtl::FDONE, 1)
        .with(SsfstsCtl::SCGO, 1);
    match atomic {
        None => {}
        Some(Preop::First) => v = v.with(SsfstsCtl::ACS, 1),
        Some(Preop::Second) => v = v.with(SsfstsCtl::ACS, 1).with(SsfstsCtl::SPOP, 1),
    }
    v
}

/// The opcodes the firmware locked into `OPMENU0`/`OPMENU1` (index 0..3
/// from `OPMENU0`'s bytes, 4..7 from `OPMENU1`'s), or all zero when either
/// register reads zero (`intel_spi_init`).
#[must_use]
pub const fn opmenu(opmenu0: u32, opmenu1: u32) -> [u8; 8] {
    let mut o = [0u8; 8];
    if opmenu0 == 0 || opmenu1 == 0 {
        return o;
    }
    let mut i = 0;
    while i < 4 {
        o[i] = (opmenu0 >> (i * 8)) as u8;
        o[i + 4] = (opmenu1 >> (i * 8)) as u8;
        i += 1;
    }
    o
}

/// `intel_spi_opcode_index` on a locked controller: the first `OPMENU`
/// slot holding `opcode`.
#[must_use]
pub const fn opcode_index(opcodes: &[u8; 8], opcode: u8) -> Option<usize> {
    let mut i = 0;
    while i < 8 {
        if opcodes[i] == opcode {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// The next block of a read or write: at most the FIFO, never crossing a
/// 4 KiB boundary ("Read cannot cross 4K boundary").
#[must_use]
pub const fn block_len(addr: u32, remaining: usize) -> usize {
    let fifo = if remaining < INTEL_SPI_FIFO_SZ {
        remaining
    } else {
        INTEL_SPI_FIFO_SZ
    };
    let to_4k = 0x1000 - (addr as usize & 0xfff);
    if fifo < to_4k { fifo } else { to_4k }
}

/// The `FDATA` dword `i` of a FIFO load of `data` (little-endian; bytes
/// past the end are `0xff`, which the controller never sends: `FDBC`
/// bounds the cycle).
#[must_use]
pub fn fifo_word(data: &[u8], i: usize) -> u32 {
    let mut b = [0xffu8; 4];
    for (k, x) in b.iter_mut().enumerate() {
        if let Some(&v) = data.get(i * 4 + k) {
            *x = v;
        }
    }
    u32::from_le_bytes(b)
}

/// Copy `FDATA` dword `i` (`word`) into its place in `buf`.
pub fn unfifo_word(buf: &mut [u8], i: usize, word: u32) {
    for (k, v) in word.to_le_bytes().into_iter().enumerate() {
        if let Some(x) = buf.get_mut(i * 4 + k) {
            *x = v;
        }
    }
}

/// `FDATA` dwords a block of `len` bytes occupies.
#[must_use]
pub const fn fifo_words(len: usize) -> usize {
    len.div_ceil(4)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hw_control_words() {
        let cur = HsfstsCtl(0x8000_e027); // FSMIE, FLOCKDN, FDV, SCIP.., stale status
        let v = hw_go(cur, FCycle::Read, 64, true);
        assert_eq!(v.get(HsfstsCtl::FCYCLE), 0);
        assert_eq!(v.get(HsfstsCtl::FDBC), 63);
        assert!(v.is_set(HsfstsCtl::FGO) && v.is_set(HsfstsCtl::AEL) && v.is_set(HsfstsCtl::FSMIE));
        let e = hw_go(HsfstsCtl(0x3f << 24), FCycle::Erase64K, 0, true);
        assert_eq!(e.get(HsfstsCtl::FDBC), 0);
        assert_eq!(e.get(HsfstsCtl::FCYCLE), 4);
        let r = hw_go(HsfstsCtl(0), FCycle::RdId, 3, false);
        assert_eq!(r.0, (2 << 24) | (6 << 17) | (1 << 16) | 0b11);
    }

    #[test]
    fn sw_control_words() {
        assert_eq!(sw_go(0, 0, None).0, (1 << 9) | 0b1100);
        let v = sw_go(5, 3, Some(Preop::Second));
        assert_eq!(v.get(SsfstsCtl::COP), 5);
        assert_eq!(v.get(SsfstsCtl::DBC), 2);
        assert!(v.is_set(SsfstsCtl::DS) && v.is_set(SsfstsCtl::ACS) && v.is_set(SsfstsCtl::SPOP));
        assert_eq!(preop_slot(0x5006, 0x06), Some(Preop::First));
        assert_eq!(preop_slot(0x0650, 0x06), Some(Preop::Second));
        assert_eq!(preop_slot(0x5050, 0x06), None);
    }

    #[test]
    fn opmenu_and_blocks() {
        let o = opmenu(0x0302_9f05, 0xd820_0601);
        assert_eq!(o, [0x05, 0x9f, 0x02, 0x03, 0x01, 0x06, 0x20, 0xd8]);
        assert_eq!(opcode_index(&o, 0x20), Some(6));
        assert_eq!(opcode_index(&o, 0x5a), None);
        assert_eq!(opmenu(0, 1), [0; 8]);
        assert_eq!(block_len(0, 200), 64);
        assert_eq!(block_len(0xff0, 200), 16);
        assert_eq!(block_len(0x1000, 5), 5);
        let d = [1, 2, 3, 4, 5];
        assert_eq!(fifo_word(&d, 1), 0xffff_ff05);
        let mut b = [0u8; 5];
        unfifo_word(&mut b, 1, 0xaabb_cc05);
        assert_eq!(b, [0, 0, 0, 0, 5]);
        assert_eq!(fifo_words(5), 2);
    }
}
