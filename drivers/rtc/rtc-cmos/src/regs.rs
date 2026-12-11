//! The MC146818 register map (Motorola data sheet 1984, Linux
//! `include/linux/mc146818rtc.h`), and the two-port index/data protocol
//! every access goes through.
//!
//! The chip exposes 14 registers and the rest of its address space as
//! NVRAM, all behind one *index* register and one *data* register: on a PC
//! these are I/O ports `0x70` (`RTC_PORT(0)`) and `0x71` (`RTC_PORT(1)`),
//! bytes 0 and 1 of the region the caller hands in (a
//! `hw::PortWindow` at `0x70`, or a memory window on a chipset that
//! maps them). Every register access is therefore a *pair*: write the
//! index, then read or write the data byte; the index register is
//! write-only and the pair must not be interleaved with another CMOS
//! access (Linux's `rtc_lock`). Bit 7 of the index is the historical NMI
//! disable on PC/AT; it is a [`Config`](crate::Config) field the caller
//! owns and is OR-ed into every index write (`CMOS_READ` /
//! `CMOS_WRITE` in `arch/x86/include/asm/mc146818rtc.h`).
//!
//! Register indices and bit names are Linux's (`RTC_*`).

use hw::{Mmio, bitfield};

/// `RTC_SECONDS`.
pub const RTC_SECONDS: u8 = 0;
/// `RTC_SECONDS_ALARM`.
pub const RTC_SECONDS_ALARM: u8 = 1;
/// `RTC_MINUTES`.
pub const RTC_MINUTES: u8 = 2;
/// `RTC_MINUTES_ALARM`.
pub const RTC_MINUTES_ALARM: u8 = 3;
/// `RTC_HOURS`.
pub const RTC_HOURS: u8 = 4;
/// `RTC_HOURS_ALARM`.
pub const RTC_HOURS_ALARM: u8 = 5;
/// `RTC_DAY_OF_WEEK` (Linux ignores it: "only updated by the RTC when
/// initially set to a non-zero value").
pub const RTC_DAY_OF_WEEK: u8 = 6;
/// `RTC_DAY_OF_MONTH`.
pub const RTC_DAY_OF_MONTH: u8 = 7;
/// `RTC_MONTH`.
pub const RTC_MONTH: u8 = 8;
/// `RTC_YEAR` (two digits).
pub const RTC_YEAR: u8 = 9;
/// `RTC_REG_A` = `RTC_FREQ_SELECT`.
pub const RTC_REG_A: u8 = 10;
/// `RTC_REG_B` = `RTC_CONTROL`.
pub const RTC_REG_B: u8 = 11;
/// `RTC_REG_C` = `RTC_INTR_FLAGS` (cleared by read).
pub const RTC_REG_C: u8 = 12;
/// `RTC_REG_D` = `RTC_VALID`.
pub const RTC_REG_D: u8 = 13;
/// `RTC_FREQ_SELECT`.
pub const RTC_FREQ_SELECT: u8 = RTC_REG_A;
/// `RTC_CONTROL`.
pub const RTC_CONTROL: u8 = RTC_REG_B;
/// `RTC_INTR_FLAGS`.
pub const RTC_INTR_FLAGS: u8 = RTC_REG_C;
/// `RTC_VALID`.
pub const RTC_VALID: u8 = RTC_REG_D;

/// First NVRAM byte (`NVRAM_OFFSET` in `rtc-cmos.c`: `RTC_REG_D + 1`).
pub const NVRAM_OFFSET: u8 = RTC_REG_D + 1;
/// The century byte on QEMU and most PCs; Linux takes the index from the
/// FADT (`acpi_gbl_FADT.century`) and never assumes it.
pub const PC_CENTURY_REG: u8 = 0x32;

// Register A (`RTC_FREQ_SELECT`).
/// `RTC_UIP`: update in progress. "Set to 1 244 microsecs before RTC goes
/// off the bus, reset after update (may take 1.984ms @ 32768Hz RefClock)
/// is complete, totalling to a max high interval of 2.228 ms."
pub const RTC_UIP: u8 = 0x80;
/// `RTC_DIV_CTL`: divider control bits.
pub const RTC_DIV_CTL: u8 = 0x70;
/// `RTC_REF_CLCK_4MHZ`.
pub const RTC_REF_CLCK_4MHZ: u8 = 0x00;
/// `RTC_REF_CLCK_1MHZ`.
pub const RTC_REF_CLCK_1MHZ: u8 = 0x10;
/// `RTC_REF_CLCK_32KHZ`: the PC's 32.768 kHz crystal.
pub const RTC_REF_CLCK_32KHZ: u8 = 0x20;
/// `RTC_DIV_RESET1`.
pub const RTC_DIV_RESET1: u8 = 0x60;
/// `RTC_DIV_RESET2`: what `mc146818_set_time` writes while setting the
/// clock, so the first update happens 500 ms after the write.
pub const RTC_DIV_RESET2: u8 = 0x70;
/// `RTC_AMD_BANK_SELECT`: on AMD/Hygon bit 4 selects the DV0 bank and bits
/// 5-6 are reserved; `set_time` clears it instead of writing `DIV_RESET2`.
pub const RTC_AMD_BANK_SELECT: u8 = 0x10;
/// `RTC_RATE_SELECT`: periodic interrupt / square wave rate, 0 = off.
pub const RTC_RATE_SELECT: u8 = 0x0F;

// Register B (`RTC_CONTROL`).
/// `RTC_SET`: disable updates for clock setting.
pub const RTC_SET: u8 = 0x80;
/// `RTC_PIE`: periodic interrupt enable.
pub const RTC_PIE: u8 = 0x40;
/// `RTC_AIE`: alarm interrupt enable.
pub const RTC_AIE: u8 = 0x20;
/// `RTC_UIE`: update-finished interrupt enable.
pub const RTC_UIE: u8 = 0x10;
/// `RTC_SQWE`: square wave output enable.
pub const RTC_SQWE: u8 = 0x08;
/// `RTC_DM_BINARY`: time and date values are binary (BCD when clear).
pub const RTC_DM_BINARY: u8 = 0x04;
/// `RTC_24H`: 24-hour mode (else hours bit 7 means PM).
pub const RTC_24H: u8 = 0x02;
/// `RTC_DST_EN`: automatic daylight saving (US rules only).
pub const RTC_DST_EN: u8 = 0x01;

// Register C (`RTC_INTR_FLAGS`).
/// `RTC_IRQF`: any enabled flag below is active (the interrupt line).
pub const RTC_IRQF: u8 = 0x80;
/// `RTC_PF`: periodic.
pub const RTC_PF: u8 = 0x40;
/// `RTC_AF`: alarm.
pub const RTC_AF: u8 = 0x20;
/// `RTC_UF`: update finished.
pub const RTC_UF: u8 = 0x10;
/// `RTC_IRQMASK` (`include/linux/rtc.h`): the flag bits that have an
/// enable in `RTC_CONTROL` at the same position.
pub const RTC_IRQMASK: u8 = RTC_PF | RTC_AF | RTC_UF;

// Register D (`RTC_VALID`).
/// `RTC_VRT`: valid RAM and time (battery good).
pub const RTC_VRT: u8 = 0x80;

/// `RTC_ALARM_DONT_CARE`: an alarm byte with both MSBs set matches any
/// value.
pub const RTC_ALARM_DONT_CARE: u8 = 0xC0;

hw::regs! {
    /// The four ports of the CMOS window (`RTC_PORT(0..=3)`, `0x70..=0x73`
    /// on a PC). Every chip register is behind the index/data pair; see
    /// [`Regs`].
    pub map CMOS {
        /// The index register (`RTC_PORT(0)`, byte 0 of the window).
        INDEX: u8 = 0;
        /// The data register (`RTC_PORT(1)`, byte 1 of the window).
        DATA: u8 = 1;
        /// Bank-2 index register (`RTC_PORT(2)`, port `0x72`) for NVRAM bytes
        /// 128..256 on chipsets that have them (`cmos_read_bank2`).
        INDEX2: u8 = 2;
        /// Bank-2 data register (`RTC_PORT(3)`, port `0x73`).
        DATA2: u8 = 3;
    }
}
/// Bit 7 of the index byte: the PC/AT NMI disable.
pub const INDEX_NMI_DISABLE: u8 = 0x80;

bitfield! {
    /// Register A (`RTC_FREQ_SELECT`).
    pub struct RegA(u8) {
        /// `RTC_RATE_SELECT`.
        RATE_SELECT: [0..4],
        /// `RTC_DIV_CTL` (`DV0..DV2`).
        DIV_CTL: [4..7],
        /// `RTC_UIP`.
        UIP: [7],
    }
}

bitfield! {
    /// Register B (`RTC_CONTROL`).
    pub struct RegB(u8) {
        /// `RTC_DST_EN`.
        DST_EN: [0],
        /// `RTC_24H`.
        H24: [1],
        /// `RTC_DM_BINARY`.
        DM_BINARY: [2],
        /// `RTC_SQWE`.
        SQWE: [3],
        /// `RTC_UIE`.
        UIE: [4],
        /// `RTC_AIE`.
        AIE: [5],
        /// `RTC_PIE`.
        PIE: [6],
        /// `RTC_SET`.
        SET: [7],
    }
}

bitfield! {
    /// Register C (`RTC_INTR_FLAGS`); reading it clears every flag.
    pub struct RegC(u8) {
        /// `RTC_UF`.
        UF: [4],
        /// `RTC_AF`.
        AF: [5],
        /// `RTC_PF`.
        PF: [6],
        /// `RTC_IRQF`.
        IRQF: [7],
    }
}

bitfield! {
    /// Register D (`RTC_VALID`).
    pub struct RegD(u8) {
        /// `RTC_VRT`.
        VRT: [7],
    }
}

/// The two-port CMOS access protocol over the caller's register window:
/// `CMOS_READ(addr)` is `outb(addr, 0x70); inb(0x71)` and `CMOS_WRITE`
/// its mirror (`rtc_cmos_read`/`rtc_cmos_write` in `arch/x86/kernel/rtc.c`).
///
/// Holds the caller's NMI-disable choice for bit 7 of every index write.
/// All methods take `&self` as [`Mmio`] does; exclusive access to the
/// index/data pair is the caller's business, as it is Linux's
/// (`rtc_lock`).
#[derive(Debug, Clone, Copy)]
pub struct Regs<M> {
    mmio: M,
    nmi_mask: u8,
}

impl<M: Mmio> Regs<M> {
    /// The register pair behind `mmio`, with `nmi_mask` (0 or
    /// [`INDEX_NMI_DISABLE`]) OR-ed into every index.
    #[inline]
    pub const fn new(mmio: M, nmi_mask: u8) -> Self {
        Self {
            mmio,
            nmi_mask: nmi_mask & INDEX_NMI_DISABLE,
        }
    }

    /// The register window.
    #[inline]
    pub const fn mmio(&self) -> &M {
        &self.mmio
    }

    /// `CMOS_READ(addr)`: index write, data read. Indices are 7 bits; bit
    /// 7 is replaced by the NMI mask.
    #[inline]
    pub fn read(&self, addr: u8) -> u8 {
        self.mmio.write(INDEX, (addr & 0x7f) | self.nmi_mask);
        self.mmio.read(DATA)
    }

    /// `CMOS_WRITE(val, addr)`: index write, data write.
    #[inline]
    pub fn write(&self, addr: u8, val: u8) {
        self.mmio.write(INDEX, (addr & 0x7f) | self.nmi_mask);
        self.mmio.write(DATA, val);
    }

    /// `cmos_read_bank2(addr)`: NVRAM bytes 128..256 through ports
    /// `0x72`/`0x73`; `addr` is the offset from 128.
    #[inline]
    pub fn read_bank2(&self, addr: u8) -> u8 {
        self.mmio.write(INDEX2, addr);
        self.mmio.read(DATA2)
    }

    /// `cmos_write_bank2(val, addr)`.
    #[inline]
    pub fn write_bank2(&self, addr: u8, val: u8) {
        self.mmio.write(INDEX2, addr);
        self.mmio.write(DATA2, val);
    }

    /// Register A.
    #[inline]
    pub fn reg_a(&self) -> RegA {
        RegA(self.read(RTC_REG_A))
    }
    /// Register B.
    #[inline]
    pub fn reg_b(&self) -> RegB {
        RegB(self.read(RTC_REG_B))
    }
    /// Register C (clears the flags).
    #[inline]
    pub fn reg_c(&self) -> RegC {
        RegC(self.read(RTC_REG_C))
    }
    /// Register D.
    #[inline]
    pub fn reg_d(&self) -> RegD {
        RegD(self.read(RTC_REG_D))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn pair_protocol_and_nmi_mask() {
        let m = ArrayMmio::<1>::new();
        let r = Regs::new(&m, INDEX_NMI_DISABLE);
        r.write(RTC_YEAR, 0x24);
        assert_eq!(m.read8(0), RTC_YEAR | 0x80);
        assert_eq!(m.read8(1), 0x24);
        let r = Regs::new(&m, 0);
        r.write(0xff, 1);
        assert_eq!(m.read8(0), 0x7f);
        assert_eq!(r.read(0x0a), 1);
        assert_eq!(m.read8(0), 0x0a);
        r.write_bank2(5, 9);
        assert_eq!(m.read8(2), 5);
        assert_eq!(r.read_bank2(5), 9);
        assert!(RegB(RTC_24H | RTC_DM_BINARY).is_set(RegB::H24));
        assert!(RegC(RTC_IRQF | RTC_AF).is_set(RegC::AF));
        assert_eq!(RegA(0x26).get(RegA::RATE_SELECT), 6);
        assert_eq!(RegA(0x26).get(RegA::DIV_CTL), 2);
        assert!(RegD(RTC_VRT).is_set(RegD::VRT));
    }
}
