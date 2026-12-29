//! # halos-spi-nor-model
//!
//! A software SPI NOR flash, for testing SPI controller drivers and their
//! models:
//!
//! * a memory array that reads back what was programmed, where a program
//!   can only clear bits (`new = old & data`) and wraps at the page end,
//!   and an erase sets an aligned block to `0xff`;
//! * the JEDEC ID (9Fh), status register 1 with `WIP` and `WEL` (05h, 01h,
//!   06h, 04h), a program or erase opcode refused without `WEL`;
//! * an SFDP image (5Ah) built from the part's description by
//!   [`ChipConfig::sfdp`]: the header, a JESD216B Basic Flash Parameter
//!   Table and, for parts over 16 MiB, a 4-byte Address Instruction Table.
//!   The encoder is written from JESD216's table layouts, independently of
//!   `halos-spi-nor`'s decoder; only the opcode names are shared;
//! * busy times: a program or erase keeps `WIP` set until
//!   [`Chip::busy_until`], and a command issued while busy is refused.
//!
//! A controller model calls the semantic operations ([`Chip::read`],
//! [`Chip::program`], [`Chip::erase`]) for a hardware sequencer that
//! sends WREN itself, or [`Chip::exec`] with an opcode for a software
//! sequencer or a plain SPI controller.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::time::Duration;

use hw::Instant;
use spi_nor::opcode::{
    SPINOR_OP_BE_4K, SPINOR_OP_BE_4K_4B, SPINOR_OP_BE_32K, SPINOR_OP_BE_32K_4B, SPINOR_OP_PP,
    SPINOR_OP_PP_4B, SPINOR_OP_RDID, SPINOR_OP_RDSFDP, SPINOR_OP_RDSR, SPINOR_OP_READ,
    SPINOR_OP_READ_4B, SPINOR_OP_READ_FAST, SPINOR_OP_READ_FAST_4B, SPINOR_OP_SE, SPINOR_OP_SE_4B,
    SPINOR_OP_WRDI, SPINOR_OP_WREN, SPINOR_OP_WRSR, SR_WEL, SR_WIP,
};

/// One erase type of the part: bytes and opcode (3-byte address form).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Erase {
    /// Bytes (a power of two).
    pub size: u32,
    /// The 3-byte-address opcode.
    pub opcode: u8,
}

/// What the part is.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChipConfig {
    /// Bytes (a power of two).
    pub size: u64,
    /// Manufacturer, memory type, capacity (9Fh).
    pub jedec_id: [u8; 3],
    /// Page size in bytes (a power of two).
    pub page_size: u32,
    /// The erase types, as the BFPT lists them (at most four).
    pub erases: Vec<Erase>,
    /// Quad output fast read (6Bh) is advertised.
    pub quad_read: bool,
    /// The part answers RDSFDP.
    pub has_sfdp: bool,
    /// Time to program one page.
    pub t_program: Duration,
    /// Time to erase one block of each erase type, in `erases` order.
    pub t_erase: Vec<Duration>,
}

impl ChipConfig {
    /// A Winbond W25Q128JV-like part: 16 MiB, 256-byte pages, 4 KiB / 32
    /// KiB / 64 KiB erase, quad output read, typical datasheet times.
    #[must_use]
    pub fn w25q128() -> Self {
        Self {
            size: 16 << 20,
            jedec_id: [0xef, 0x40, 0x18],
            page_size: 256,
            erases: vec![
                Erase {
                    size: 4096,
                    opcode: SPINOR_OP_BE_4K,
                },
                Erase {
                    size: 32768,
                    opcode: SPINOR_OP_BE_32K,
                },
                Erase {
                    size: 65536,
                    opcode: SPINOR_OP_SE,
                },
            ],
            quad_read: true,
            has_sfdp: true,
            t_program: Duration::from_micros(400),
            t_erase: vec![
                Duration::from_millis(45),
                Duration::from_millis(120),
                Duration::from_millis(150),
            ],
        }
    }

    /// A part of `size` bytes with only 4 KiB and 64 KiB erases.
    #[must_use]
    pub fn sized(size: u64) -> Self {
        let mut c = Self::w25q128();
        c.size = size;
        c.jedec_id[2] = size.trailing_zeros() as u8;
        c.erases.remove(1);
        c.t_erase.remove(1);
        c
    }

    /// The SFDP image: header, BFPT (JESD216B, 16 dwords) at 0x30 and,
    /// for a part over 16 MiB, a 4BAIT after it.
    #[must_use]
    pub fn sfdp(&self) -> Vec<u8> {
        let big = self.size > 16 << 20;
        let nph: u8 = u8::from(big);
        let bfpt_at: u32 = 0x30;
        let bfpt_len: u8 = 16;
        let mut img = Vec::new();
        img.extend(b"SFDP");
        // Minor 6 (JESD216B), major 1, NPH, unused 0xff.
        img.extend([6, 1, nph, 0xff]);
        img.extend(header(0xff00, 6, bfpt_len, bfpt_at));
        let bait_at = bfpt_at + 4 * u32::from(bfpt_len);
        if big {
            img.extend(header(0xff84, 0, 2, bait_at));
        }
        img.resize(bfpt_at as usize, 0xff);
        for d in self.bfpt() {
            img.extend(d.to_le_bytes());
        }
        if big {
            // DWORD 1: READ, READ_FAST, 1-1-4 (if any), PP, every erase type.
            let mut d1 = 1 | 2 | (1 << 6);
            if self.quad_read {
                d1 |= 1 << 4;
            }
            let mut d2 = 0u32;
            for (i, e) in self.erases.iter().enumerate() {
                d1 |= 1 << (9 + i);
                d2 |= u32::from(four_byte_erase(e.opcode)) << (8 * i);
            }
            img.extend(u32::to_le_bytes(d1));
            img.extend(u32::to_le_bytes(d2));
        }
        img
    }

    /// The 16 BFPT dwords (JESD216B Table 4.2.1, field by field).
    #[must_use]
    pub fn bfpt(&self) -> [u32; 16] {
        let mut d = [0xffff_ffffu32; 16];
        let four_k = self.erases.iter().find(|e| e.size == 4096);
        // DWORD 1: bits 1:0 = 01 (4 KiB erase available) or 11; bits 15:8
        // its opcode; 18:17 address bytes; 22 1-1-4; everything else 0.
        let mut d1 = match four_k {
            Some(e) => 0b01 | u32::from(e.opcode) << 8,
            None => 0b11 | 0xff << 8,
        };
        d1 |= 1 << 2; // write granularity: 64 bytes or more
        let addr = u32::from(self.size > 16 << 20);
        d1 |= addr << 17;
        if self.quad_read {
            d1 |= 1 << 22;
        }
        d1 |= 0xff80_0000 & !(0x7f << 16); // reserved bits 31:23 are ones
        d[0] = d1;
        // DWORD 2: density in bits, minus one.
        d[1] = (self.size * 8 - 1) as u32;
        // DWORD 3: 1-4-4 (absent) low; 1-1-4 high: 6Bh, 0 mode, 8 wait.
        d[2] = if self.quad_read { 0x6b08 << 16 } else { 0 };
        d[3] = 0;
        d[4] = 0xffff_ffee; // no 2-2-2, no 4-4-4
        d[5] = 0x0000_ffff;
        d[6] = 0x0000_ffff;
        // DWORDs 8, 9: erase types 1..4 as (opcode << 8 | log2 size).
        let mut types = [0u32; 4];
        for (i, e) in self.erases.iter().take(4).enumerate() {
            types[i] = u32::from(e.opcode) << 8 | e.size.trailing_zeros();
        }
        d[7] = types[0] | types[1] << 16;
        d[8] = types[2] | types[3] << 16;
        // DWORD 11: page size exponent in bits 7:4.
        d[10] = self.page_size.trailing_zeros() << 4;
        // DWORD 15: QER 000b (no QE bit). DWORD 16: EN4B/EX4B, soft reset.
        d[14] = 0;
        d[15] = (1 << 24) | (1 << 14) | (1 << 12);
        d
    }
}

fn header(id: u16, minor: u8, len: u8, at: u32) -> [u8; 8] {
    let a = at.to_le_bytes();
    [id as u8, minor, 1, len, a[0], a[1], a[2], (id >> 8) as u8]
}

/// The 4-byte form of a 3-byte erase opcode (the part's datasheet).
fn four_byte_erase(op: u8) -> u8 {
    match op {
        SPINOR_OP_BE_4K => SPINOR_OP_BE_4K_4B,
        SPINOR_OP_BE_32K => SPINOR_OP_BE_32K_4B,
        SPINOR_OP_SE => SPINOR_OP_SE_4B,
        x => x,
    }
}

/// Why the chip refused a command (a real part ignores it silently; the
/// model says why, for assertions).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refused {
    /// A program or erase without the write enable latch.
    NotWriteEnabled,
    /// A command while a program or erase is in progress.
    Busy,
    /// An address past the end of the part.
    OutOfRange,
    /// An erase address not aligned to its block.
    Unaligned,
    /// An opcode the part does not implement.
    Opcode(u8),
}

/// Counters for assertions.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Bytes read from the array.
    pub bytes_read: u64,
    /// Pages programmed.
    pub programs: u64,
    /// Blocks erased.
    pub erases: u64,
    /// Bytes programmed.
    pub bytes_programmed: u64,
    /// Commands refused.
    pub refused: u64,
}

/// A data phase of an opcode-level command.
#[derive(Debug)]
pub enum Data<'a> {
    /// None.
    None,
    /// Bytes from the flash.
    In(&'a mut [u8]),
    /// Bytes to the flash.
    Out(&'a [u8]),
}

/// The flash.
#[derive(Debug, Clone)]
pub struct Chip {
    cfg: ChipConfig,
    mem: Vec<u8>,
    sfdp: Vec<u8>,
    sr: u8,
    busy_until: Instant,
    stats: Stats,
}

impl Chip {
    /// An erased part.
    #[must_use]
    pub fn new(cfg: ChipConfig) -> Self {
        let sfdp = cfg.sfdp();
        Self {
            mem: vec![0xff; cfg.size as usize],
            sfdp,
            cfg,
            sr: 0,
            busy_until: Instant::ZERO,
            stats: Stats::default(),
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ChipConfig {
        &self.cfg
    }
    /// The array.
    #[must_use]
    pub fn mem(&self) -> &[u8] {
        &self.mem
    }
    /// The array, for a test to preload (a flash descriptor, a BIOS image).
    pub fn mem_mut(&mut self) -> &mut [u8] {
        &mut self.mem
    }
    /// The SFDP image.
    #[must_use]
    pub fn sfdp(&self) -> &[u8] {
        &self.sfdp
    }
    /// Counters.
    #[must_use]
    pub fn stats(&self) -> Stats {
        self.stats
    }
    /// When the current program or erase finishes.
    #[must_use]
    pub fn busy_until(&self) -> Instant {
        self.busy_until
    }
    /// Is a program or erase in progress at `now`?
    #[must_use]
    pub fn busy(&self, now: Instant) -> bool {
        now < self.busy_until
    }
    /// Status register 1 at `now` (`WIP` while busy; `WEL` clears when
    /// the operation that consumed it finishes).
    #[must_use]
    pub fn status(&self, now: Instant) -> u8 {
        if self.busy(now) {
            self.sr | SR_WIP
        } else {
            self.sr & !SR_WIP
        }
    }

    fn refuse(&mut self, r: Refused) -> Refused {
        self.stats.refused += 1;
        r
    }

    fn check(&mut self, now: Instant, addr: u64, len: u64) -> Result<(), Refused> {
        if self.busy(now) {
            return Err(self.refuse(Refused::Busy));
        }
        if addr.checked_add(len).is_none_or(|e| e > self.cfg.size) {
            return Err(self.refuse(Refused::OutOfRange));
        }
        Ok(())
    }

    /// Read `buf.len()` bytes at `addr` (03h/0Bh and every faster read).
    pub fn read(&mut self, now: Instant, addr: u64, buf: &mut [u8]) -> Result<(), Refused> {
        self.check(now, addr, buf.len() as u64)?;
        let a = addr as usize;
        buf.copy_from_slice(&self.mem[a..a + buf.len()]);
        self.stats.bytes_read += buf.len() as u64;
        Ok(())
    }

    /// Program `data` at `addr` (02h after an implied WREN): bits can only
    /// be cleared, and an address past the page end wraps to its start.
    pub fn program(&mut self, now: Instant, addr: u64, data: &[u8]) -> Result<(), Refused> {
        self.check(now, addr, 1)?;
        let page = u64::from(self.cfg.page_size);
        let base = addr & !(page - 1);
        for (i, b) in data.iter().enumerate() {
            let a = (base + ((addr - base + i as u64) % page)) as usize;
            self.mem[a] &= b;
        }
        self.stats.programs += 1;
        self.stats.bytes_programmed += data.len() as u64;
        self.busy_until = now + self.cfg.t_program;
        Ok(())
    }

    /// Erase the `size`-byte block at `addr` (an erase opcode after an
    /// implied WREN). `size` must be one of the part's erase types.
    pub fn erase(&mut self, now: Instant, addr: u64, size: u32) -> Result<(), Refused> {
        let Some(i) = self.cfg.erases.iter().position(|e| e.size == size) else {
            return Err(self.refuse(Refused::Opcode(0)));
        };
        self.check(now, addr, u64::from(size))?;
        if !addr.is_multiple_of(u64::from(size)) {
            return Err(self.refuse(Refused::Unaligned));
        }
        self.mem[addr as usize..(addr + u64::from(size)) as usize].fill(0xff);
        self.stats.erases += 1;
        self.busy_until = now + self.cfg.t_erase[i];
        Ok(())
    }

    /// Read SFDP bytes at `addr` (beyond the image: `0xff`).
    pub fn read_sfdp(&mut self, now: Instant, addr: u32, buf: &mut [u8]) -> Result<(), Refused> {
        if !self.cfg.has_sfdp {
            return Err(self.refuse(Refused::Opcode(SPINOR_OP_RDSFDP)));
        }
        if self.busy(now) {
            return Err(self.refuse(Refused::Busy));
        }
        for (i, b) in buf.iter_mut().enumerate() {
            *b = self.sfdp.get(addr as usize + i).copied().unwrap_or(0xff);
        }
        Ok(())
    }

    /// Execute one opcode-level command: the opcode, its address (if it
    /// has one) and its data phase. Program and erase opcodes need `WEL`
    /// (set by WREN) and clear it.
    pub fn exec(
        &mut self,
        now: Instant,
        opcode: u8,
        addr: Option<u64>,
        data: Data<'_>,
    ) -> Result<(), Refused> {
        let a = addr.unwrap_or(0);
        match (opcode, data) {
            (SPINOR_OP_WREN, _) => {
                if self.busy(now) {
                    return Err(self.refuse(Refused::Busy));
                }
                self.sr |= SR_WEL;
                Ok(())
            }
            (SPINOR_OP_WRDI, _) => {
                self.sr &= !SR_WEL;
                Ok(())
            }
            (SPINOR_OP_RDSR, Data::In(b)) => {
                let s = self.status(now);
                b.fill(s);
                Ok(())
            }
            (SPINOR_OP_WRSR, Data::Out(b)) => {
                self.take_wel()?;
                // Only the protection bits are writable; nothing enforces them.
                if let Some(&v) = b.first() {
                    self.sr = (self.sr & (SR_WIP | SR_WEL)) | (v & !(SR_WIP | SR_WEL));
                }
                Ok(())
            }
            (SPINOR_OP_RDID, Data::In(b)) => {
                for (i, x) in b.iter_mut().enumerate() {
                    *x = self.cfg.jedec_id.get(i).copied().unwrap_or(0);
                }
                Ok(())
            }
            (SPINOR_OP_RDSFDP, Data::In(b)) => self.read_sfdp(now, a as u32, b),
            (
                SPINOR_OP_READ | SPINOR_OP_READ_FAST | SPINOR_OP_READ_4B | SPINOR_OP_READ_FAST_4B,
                Data::In(b),
            ) => self.read(now, a, b),
            (SPINOR_OP_PP | SPINOR_OP_PP_4B, Data::Out(b)) => {
                self.check(now, a, 1)?;
                self.take_wel()?;
                self.program(now, a, b)
            }
            (op, Data::None) => {
                let Some(e) = self
                    .cfg
                    .erases
                    .iter()
                    .find(|e| e.opcode == op || four_byte_erase(e.opcode) == op)
                    .copied()
                else {
                    return Err(self.refuse(Refused::Opcode(op)));
                };
                self.check(now, a, 1)?;
                self.take_wel()?;
                self.erase(now, a, e.size)
            }
            (op, _) => Err(self.refuse(Refused::Opcode(op))),
        }
    }

    fn take_wel(&mut self) -> Result<(), Refused> {
        if self.sr & SR_WEL == 0 {
            return Err(self.refuse(Refused::NotWriteEnabled));
        }
        self.sr &= !SR_WEL;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(us: u64) -> Instant {
        Instant::ZERO + Duration::from_micros(us)
    }

    #[test]
    fn program_clears_bits_and_wraps() {
        let mut c = Chip::new(ChipConfig::w25q128());
        c.program(t(0), 0x1fe, &[0x0f, 0xf0, 0x55]).unwrap();
        assert_eq!(&c.mem()[0x1fe..0x200], &[0x0f, 0xf0]);
        assert_eq!(c.mem()[0x100], 0x55);
        assert!(c.busy(t(1)));
        assert_eq!(c.program(t(1), 0, &[0]), Err(Refused::Busy));
        assert_eq!(c.status(t(1)) & SR_WIP, SR_WIP);
        c.program(t(500), 0x1fe, &[0xff]).unwrap();
        assert_eq!(c.mem()[0x1fe], 0x0f);
        c.erase(t(1000), 0, 4096).unwrap();
        assert_eq!(c.mem()[0x1fe], 0xff);
        assert_eq!(c.erase(t(100_000), 0x800, 4096), Err(Refused::Unaligned));
    }

    #[test]
    fn opcodes_need_wel() {
        let mut c = Chip::new(ChipConfig::w25q128());
        assert_eq!(
            c.exec(t(0), SPINOR_OP_PP, Some(0), Data::Out(&[0])),
            Err(Refused::NotWriteEnabled)
        );
        c.exec(t(0), SPINOR_OP_WREN, None, Data::None).unwrap();
        c.exec(t(0), SPINOR_OP_PP, Some(0), Data::Out(&[0]))
            .unwrap();
        let mut s = [0u8; 1];
        c.exec(t(1), SPINOR_OP_RDSR, None, Data::In(&mut s))
            .unwrap();
        assert_eq!(s[0], SR_WIP);
        let mut id = [0u8; 3];
        c.exec(t(1), SPINOR_OP_RDID, None, Data::In(&mut id))
            .unwrap();
        assert_eq!(id, [0xef, 0x40, 0x18]);
        c.exec(t(1000), SPINOR_OP_WREN, None, Data::None).unwrap();
        c.exec(t(1000), SPINOR_OP_SE, Some(0), Data::None).unwrap();
        assert_eq!(c.mem()[0], 0xff);
    }

    #[test]
    fn sfdp_parses() {
        let c = Chip::new(ChipConfig::w25q128());
        let p = spi_nor::sfdp::parse(c.sfdp()).unwrap().params;
        assert_eq!(p.size, 16 << 20);
        assert_eq!(p.page_size, 256);
        assert!(p.hwcaps.contains(spi_nor::Hwcaps::READ_1_1_4));
        let sizes: Vec<u32> = p.erase.types.iter().map(|t| t.size).collect();
        assert_eq!(sizes, [0, 4096, 32768, 65536]);
        let big = Chip::new(ChipConfig::sized(32 << 20));
        let p = spi_nor::sfdp::parse(big.sfdp()).unwrap().params;
        assert_eq!(p.size, 32 << 20);
        assert!(p.four_byte_opcodes);
        assert_eq!(p.erase.types[3].opcode, SPINOR_OP_SE_4B);
    }
}
