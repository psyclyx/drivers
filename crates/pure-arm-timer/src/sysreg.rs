//! The caller's register access: [`SysReg`] for the system-register form
//! (`arch_timer_reg_read_cp15` / `arch_timer_reg_write_cp15`) and
//! [`MemFrame`] for the memory-mapped `CNTBaseN` frame
//! (`arch_timer_reg_read`/`write` with `ARCH_TIMER_MEM_*` access).

use pure_hw::Mmio;

use crate::regs::{Cntkctl, Ctl, frame};

/// Which of the two EL1-visible timers (`ARCH_TIMER_PHYS_ACCESS` /
/// `ARCH_TIMER_VIRT_ACCESS`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Timer {
    /// `CNTP_*`: the physical timer against `CNTPCT`.
    Phys,
    /// `CNTV_*`: the virtual timer against `CNTVCT` (`CNTPCT - CNTVOFF`).
    Virt,
}

/// The timer registers, as the caller reaches them.
///
/// A bare-metal caller implements this with `mrs`/`msr` (and the `isb`
/// Linux puts after a `CTL` write and before a counter read, see
/// `arch_timer_reg_write_cp15` and `arch_timer_read_cntpct_el0`); a test
/// uses [`MemFrame`] over a model. Methods take `&self` like
/// [`Mmio`](pure_hw::Mmio): the counter moves behind the driver's back.
pub trait SysReg {
    /// `CNTFRQ_EL0`: the counter frequency in Hz.
    fn cntfrq(&self) -> u32;
    /// `CNTPCT_EL0` or `CNTVCT_EL0`, ordered against preceding instructions.
    fn counter(&self, timer: Timer) -> u64;
    /// `CNTP_CTL_EL0` / `CNTV_CTL_EL0`.
    fn ctl(&self, timer: Timer) -> Ctl;
    /// Write `CNTP_CTL_EL0` / `CNTV_CTL_EL0`, then `isb`.
    fn set_ctl(&self, timer: Timer, v: Ctl);
    /// `CNTP_CVAL_EL0` / `CNTV_CVAL_EL0`.
    fn cval(&self, timer: Timer) -> u64;
    /// Write `CNTP_CVAL_EL0` / `CNTV_CVAL_EL0`.
    fn set_cval(&self, timer: Timer, v: u64);
    /// `CNTKCTL_EL1`. A memory frame has `CNTEL0ACR` instead; the default
    /// reads as zero for implementations without it.
    fn cntkctl(&self) -> Cntkctl {
        Cntkctl(0)
    }
    /// Write `CNTKCTL_EL1`, then `isb`. The default discards it.
    fn set_cntkctl(&self, v: Cntkctl) {
        let _ = v;
    }
}

impl<S: SysReg + ?Sized> SysReg for &S {
    #[inline(always)]
    fn cntfrq(&self) -> u32 {
        (**self).cntfrq()
    }
    #[inline(always)]
    fn counter(&self, timer: Timer) -> u64 {
        (**self).counter(timer)
    }
    #[inline(always)]
    fn ctl(&self, timer: Timer) -> Ctl {
        (**self).ctl(timer)
    }
    #[inline(always)]
    fn set_ctl(&self, timer: Timer, v: Ctl) {
        (**self).set_ctl(timer, v);
    }
    #[inline(always)]
    fn cval(&self, timer: Timer) -> u64 {
        (**self).cval(timer)
    }
    #[inline(always)]
    fn set_cval(&self, timer: Timer, v: u64) {
        (**self).set_cval(timer, v);
    }
    #[inline(always)]
    fn cntkctl(&self) -> Cntkctl {
        (**self).cntkctl()
    }
    #[inline(always)]
    fn set_cntkctl(&self, v: Cntkctl) {
        (**self).set_cntkctl(v);
    }
}

/// A memory-mapped timer frame (`CNTBaseN`) as a [`SysReg`]: what Linux
/// drives through `arch_timer_mem_*` with `ARCH_TIMER_MEM_PHYS_ACCESS`.
/// `CNTEL0ACR` stands in for `CNTKCTL`.
#[derive(Debug, Clone, Copy)]
pub struct MemFrame<M> {
    regs: M,
}

impl<M: Mmio> MemFrame<M> {
    /// The frame at `regs`.
    pub const fn new(regs: M) -> Self {
        Self { regs }
    }
    /// The region.
    pub fn regs(&self) -> &M {
        &self.regs
    }
}

impl<M: Mmio> SysReg for MemFrame<M> {
    #[inline(always)]
    fn cntfrq(&self) -> u32 {
        self.regs.read(frame::CNTFRQ)
    }
    #[inline(always)]
    fn counter(&self, timer: Timer) -> u64 {
        match timer {
            Timer::Phys => self.regs.read(frame::CNTPCT),
            Timer::Virt => self.regs.read(frame::CNTVCT),
        }
    }
    #[inline(always)]
    fn ctl(&self, timer: Timer) -> Ctl {
        match timer {
            Timer::Phys => self.regs.read(frame::CNTP_CTL),
            Timer::Virt => self.regs.read(frame::CNTV_CTL),
        }
    }
    #[inline(always)]
    fn set_ctl(&self, timer: Timer, v: Ctl) {
        match timer {
            Timer::Phys => self.regs.write(frame::CNTP_CTL, v),
            Timer::Virt => self.regs.write(frame::CNTV_CTL, v),
        }
    }
    #[inline(always)]
    fn cval(&self, timer: Timer) -> u64 {
        match timer {
            Timer::Phys => self.regs.read(frame::CNTP_CVAL),
            Timer::Virt => self.regs.read(frame::CNTV_CVAL),
        }
    }
    #[inline(always)]
    fn set_cval(&self, timer: Timer, v: u64) {
        match timer {
            Timer::Phys => self.regs.write(frame::CNTP_CVAL, v),
            Timer::Virt => self.regs.write(frame::CNTV_CVAL, v),
        }
    }
    #[inline(always)]
    fn cntkctl(&self) -> Cntkctl {
        Cntkctl(self.regs.read(frame::CNTEL0ACR))
    }
    #[inline(always)]
    fn set_cntkctl(&self, v: Cntkctl) {
        self.regs.write(frame::CNTEL0ACR, v.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::ArrayMmio;

    #[test]
    fn frame_maps_each_register() {
        let m = ArrayMmio::<16>::new();
        let f = MemFrame::new(&m);
        m.set_word(0x10, 62_500_000);
        m.set_word(0x00, 0x1234);
        m.set_word(0x04, 0x1);
        m.set_word(0x08, 0x10);
        assert_eq!(f.cntfrq(), 62_500_000);
        assert_eq!(f.counter(Timer::Phys), 0x1_0000_1234);
        assert_eq!(f.counter(Timer::Virt), 0x10);
        f.set_cval(Timer::Virt, 0x5_0000_0006);
        assert_eq!(m.word(0x30), 6);
        assert_eq!(m.word(0x34), 5);
        assert_eq!(f.cval(Timer::Virt), 0x5_0000_0006);
        f.set_cval(Timer::Phys, 9);
        assert_eq!(f.cval(Timer::Phys), 9);
        f.set_ctl(Timer::Phys, Ctl(1));
        f.set_ctl(Timer::Virt, Ctl(3));
        assert_eq!(f.ctl(Timer::Phys), Ctl(1));
        assert_eq!(f.ctl(Timer::Virt), Ctl(3));
        assert_eq!(m.word(0x2c), 1);
        assert_eq!(m.word(0x3c), 3);
        f.set_cntkctl(Cntkctl(0x202));
        assert_eq!(f.cntkctl(), Cntkctl(0x202));
        let r: &MemFrame<&ArrayMmio<16>> = &f;
        assert_eq!(r.cntfrq(), 62_500_000);
        assert_eq!(r.ctl(Timer::Virt), Ctl(3));
        r.set_ctl(Timer::Virt, Ctl(0));
        r.set_cval(Timer::Phys, 1);
        assert_eq!(r.cval(Timer::Phys), 1);
        assert_eq!(r.counter(Timer::Virt), 0x10);
        r.set_cntkctl(Cntkctl(1));
        assert_eq!(r.cntkctl(), Cntkctl(1));
        assert_eq!(f.regs().word(0x3c), 0);
    }

    struct Bare;
    impl SysReg for Bare {
        fn cntfrq(&self) -> u32 {
            1
        }
        fn counter(&self, _: Timer) -> u64 {
            0
        }
        fn ctl(&self, _: Timer) -> Ctl {
            Ctl(0)
        }
        fn set_ctl(&self, _: Timer, _: Ctl) {}
        fn cval(&self, _: Timer) -> u64 {
            0
        }
        fn set_cval(&self, _: Timer, _: u64) {}
    }

    #[test]
    fn cntkctl_defaults() {
        let b = Bare;
        assert_eq!(b.cntkctl(), Cntkctl(0));
        b.set_cntkctl(Cntkctl(0xff));
        assert_eq!(b.cntkctl(), Cntkctl(0));
    }
}
