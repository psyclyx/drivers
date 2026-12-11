//! The PL031 register map (ARM DDI 0224, chapter 3) with the names of
//! `rtc-pl031.c`. All registers are 32-bit; the ST variants add a
//! periodic timer and a year register.

use hw::bitfield;

bitfield! {
    /// Control register (`RTC_CR`).
    pub struct Cr(u32) {
        /// Counter enable (`RTC_CR_EN`). On the ST variants the clockwatch
        /// bit is used instead.
        EN: [0],
        /// Clockwatch enable (`RTC_CR_CWEN`), ST variants only.
        CWEN: [26],
    }
}

bitfield! {
    /// The interrupt bits shared by `IMSC`, `RIS`, `MIS` and `ICR`.
    pub struct Irq(u32) {
        /// Alarm interrupt (`RTC_BIT_AI`).
        AI: [0],
        /// Periodic interrupt (`RTC_BIT_PI`), ST variants only.
        PI: [1],
    }
}

impl Irq {
    /// The alarm interrupt (`AI`) is among these causes.
    #[inline]
    #[must_use]
    pub const fn alarm(self) -> bool {
        self.is_set(Self::AI)
    }
}

bitfield! {
    /// Timer control (`RTC_TCR`), ST variants only.
    pub struct Tcr(u32) {
        /// Periodic timer enable (`RTC_TCR_EN`).
        EN: [1],
    }
}

hw::regs! {
    /// The PL031 registers (`rtc-pl031.c`'s `RTC_*` offsets).
    pub map PL031 {
        /// Data read register (`RTC_DR`): the counter, seconds (ST v2: the packed date).
        DR: u32 = 0x00;
        /// Match register (`RTC_MR`): the alarm.
        MR: u32 = 0x04;
        /// Data load register (`RTC_LR`): writes set the counter.
        LR: u32 = 0x08;
        /// Control register (`RTC_CR`).
        CR: Cr = 0x0c;
        /// Interrupt mask set/clear (`RTC_IMSC`): 1 enables.
        IMSC: Irq = 0x10;
        /// Raw interrupt status (`RTC_RIS`).
        RIS: Irq = 0x14;
        /// Masked interrupt status (`RTC_MIS`): `RIS & IMSC`.
        MIS: Irq = 0x18;
        /// Interrupt clear (`RTC_ICR`), write 1 to clear.
        ICR: Irq = 0x1c;
        /// Timer data read (`RTC_TDR`), ST.
        TDR: u32 = 0x20;
        /// Timer data load (`RTC_TLR`), ST.
        TLR: u32 = 0x24;
        /// Timer control (`RTC_TCR`), ST.
        TCR: Tcr = 0x28;
        /// Year data read (`RTC_YDR`), ST v2: BCD year.
        YDR: u32 = 0x30;
        /// Year match (`RTC_YMR`), ST v2.
        YMR: u32 = 0x34;
        /// Year data load (`RTC_YLR`), ST v2.
        YLR: u32 = 0x38;
    }
}
/// The ST periodic timer's clock (`RTC_TIMER_FREQ`), Hz.
pub const TIMER_FREQ: u32 = 32768;
/// Bytes in the register page (one PrimeCell page).
pub const SIZE: usize = 0x1000;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_and_bits_match_linux() {
        assert_eq!(DR.offset, 0x00);
        assert_eq!(MR.offset, 0x04);
        assert_eq!(LR.offset, 0x08);
        assert_eq!(CR.offset, 0x0c);
        assert_eq!(IMSC.offset, 0x10);
        assert_eq!(RIS.offset, 0x14);
        assert_eq!(MIS.offset, 0x18);
        assert_eq!(ICR.offset, 0x1c);
        assert_eq!(TDR.offset, 0x20);
        assert_eq!(TCR.offset, 0x28);
        assert_eq!(YDR.offset, 0x30);
        assert_eq!(YMR.offset, 0x34);
        assert_eq!(YLR.offset, 0x38);
        assert_eq!(Cr::EN.mask(), 1);
        assert_eq!(Cr::CWEN.mask(), 1 << 26);
        assert_eq!(Irq::AI.mask(), 1);
        assert_eq!(Irq::PI.mask(), 2);
        assert_eq!(Tcr::EN.mask(), 1 << 1);
    }
}
