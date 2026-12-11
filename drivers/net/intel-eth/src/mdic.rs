//! Clause-22 PHY access through `MDIC` (Linux `e1000e_read_phy_reg_mdic()`,
//! `igb_read_phy_reg_mdic()`, `igc_read_phy_reg_mdic()` and their write
//! twins): write the opcode, poll `READY`, check `E`.
//!
//! e1000e adds three things the others do not (`e1000e_read_phy_reg_mdic()`):
//! a check that `MDIC.REGADD` echoes the register asked for
//! ([`Mdic::check_offset`]), retries after a failed transaction
//! ([`Mdic::retry`]: `phy->retry_count` on MTP/PTP) and a pause after every
//! transaction on the 82579 ([`Mdic::gap`]: "to avoid reading duplicate
//! data in the next MDIC transaction").
//!
//! The caller holds whatever semaphore guards the PHY; [`Mdic`] is only the
//! transaction.

use core::marker::PhantomData;
use core::time::Duration;

use hw::error::Kind;
use hw::{Bound, Diag, Mmio, Sleep, wait};

use crate::error::{Fault, Invalid, Vocab, Wait, fault, invalid, label};
use crate::regs::{MDIC, Mdic as MdicReg};

/// `MAX_PHY_REG_ADDRESS`: clause 22 has 32 registers.
pub const MAX_PHY_REG_ADDRESS: u32 = 0x1F;

/// The `MDIC` transaction for one PHY address, reporting in the driver's
/// vocabulary `V`.
pub struct Mdic<V> {
    /// The PHY's MDIO address.
    pub addr: u8,
    /// `MDIC.READY`: Linux's `E1000_GEN_POLL_TIMEOUT * 3` iterations of
    /// `udelay(50)` (igb/igc) or `udelay(50)`×640 (e1000e).
    pub ready: Bound,
    /// Sleep one poll interval before the first `READY` read (igc: "Poll
    /// the ready bit"; Linux `udelay(50)` precedes the first read).
    pub settle_first: bool,
    /// Fail a transaction whose `MDIC.REGADD` is not the register asked for
    /// (e1000e: "MDI Read offset error").
    pub check_offset: bool,
    /// Further attempts after a failed transaction (Linux `retry_max`).
    pub retries: u32,
    /// The pause before each retry (Linux `mdelay(10)`).
    pub retry_delay: Duration,
    /// A pause after every transaction, whatever its outcome (82579:
    /// `udelay(100)`); zero for none.
    pub gap: Duration,
    _v: PhantomData<fn() -> V>,
}

impl<V> Clone for Mdic<V> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<V> Copy for Mdic<V> {}
impl<V> core::fmt::Debug for Mdic<V> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Mdic")
            .field("addr", &self.addr)
            .field("ready", &self.ready)
            .field("settle_first", &self.settle_first)
            .field("check_offset", &self.check_offset)
            .field("retries", &self.retries)
            .field("retry_delay", &self.retry_delay)
            .field("gap", &self.gap)
            .finish()
    }
}
impl<V> PartialEq for Mdic<V> {
    fn eq(&self, o: &Self) -> bool {
        self.addr == o.addr
            && self.ready == o.ready
            && self.settle_first == o.settle_first
            && self.check_offset == o.check_offset
            && self.retries == o.retries
            && self.retry_delay == o.retry_delay
            && self.gap == o.gap
    }
}
impl<V> Eq for Mdic<V> {}

/// The `MDIC` value that starts a read of `reg` at `addr`.
#[inline]
#[must_use]
pub const fn read_command(addr: u8, reg: u32) -> MdicReg {
    MdicReg(0)
        .with(MdicReg::REG, reg)
        .with(MdicReg::PHY, addr as u32)
        .with(MdicReg::OP, MdicReg::OP_READ)
}

/// The `MDIC` value that starts a write of `data` to `reg` at `addr`.
#[inline]
#[must_use]
pub const fn write_command(addr: u8, reg: u32, data: u16) -> MdicReg {
    MdicReg(0)
        .with(MdicReg::DATA, data as u32)
        .with(MdicReg::REG, reg)
        .with(MdicReg::PHY, addr as u32)
        .with(MdicReg::OP, MdicReg::OP_WRITE)
}

/// Should a transaction that failed with `kind` on attempt `attempt`
/// (0-based) be tried again, given `retries` further attempts? Never for a
/// device that has gone: all-ones will not turn into an answer.
#[inline]
#[must_use]
pub fn should_retry(kind: Kind, attempt: u32, retries: u32) -> bool {
    attempt < retries && kind != Kind::Gone
}

impl<V: Vocab> Mdic<V> {
    /// For the PHY at `addr`, `READY` polled within `ready`.
    #[must_use]
    pub const fn new(addr: u8, ready: Bound) -> Self {
        Self {
            addr,
            ready,
            settle_first: false,
            check_offset: false,
            retries: 0,
            retry_delay: Duration::ZERO,
            gap: Duration::ZERO,
            _v: PhantomData,
        }
    }

    /// Sleep one poll interval before the first `READY` read.
    #[must_use]
    pub const fn settle_first(mut self) -> Self {
        self.settle_first = true;
        self
    }

    /// Check that `MDIC.REGADD` echoes the register asked for.
    #[must_use]
    pub const fn check_offset(mut self) -> Self {
        self.check_offset = true;
        self
    }

    /// Retry a failed transaction `retries` more times, sleeping `delay`
    /// before each. A device that is gone is not retried.
    #[must_use]
    pub const fn retry(mut self, retries: u32, delay: Duration) -> Self {
        self.retries = retries;
        self.retry_delay = delay;
        self
    }

    /// Sleep `gap` after every transaction (zero: none).
    #[must_use]
    pub const fn gap(mut self, gap: Duration) -> Self {
        self.gap = gap;
        self
    }

    /// The same transaction for another PHY address.
    #[must_use]
    pub const fn at(mut self, addr: u8) -> Self {
        self.addr = addr;
        self
    }

    /// One MDI read of `reg` (0..=31).
    pub async fn read<H, M>(&self, hal: &H, regs: &M, reg: u32) -> Result<u16, hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        if reg > MAX_PHY_REG_ADDRESS {
            return Err(invalid(Invalid::PhyRegister(reg)));
        }
        let m = self
            .transact(hal, regs, reg, read_command(self.addr, reg))
            .await?;
        Ok(m.get(MdicReg::DATA) as u16)
    }

    /// One MDI write of `data` to `reg` (0..=31).
    pub async fn write<H, M>(
        &self,
        hal: &H,
        regs: &M,
        reg: u32,
        data: u16,
    ) -> Result<(), hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        if reg > MAX_PHY_REG_ADDRESS {
            return Err(invalid(Invalid::PhyRegister(reg)));
        }
        self.transact(hal, regs, reg, write_command(self.addr, reg, data))
            .await
            .map(drop)
    }

    /// Issue `cmd` and wait for it, retried as configured.
    // linux: e1000e_read_phy_reg_mdic(), e1000e_write_phy_reg_mdic()
    async fn transact<H, M>(
        &self,
        hal: &H,
        regs: &M,
        reg: u32,
        cmd: MdicReg,
    ) -> Result<MdicReg, hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        let mut attempt = 0;
        loop {
            regs.write(MDIC, cmd);
            let outcome = self.wait_ready(hal, regs, reg).await;
            // linux: "Allow some time after each MDIC transaction to avoid
            // reading duplicate data in the next MDIC transaction."
            if !self.gap.is_zero() {
                hal.sleep(self.gap).await;
            }
            match outcome {
                Err(e) if should_retry(e.kind(), attempt, self.retries) => {
                    // linux: "Perform retry on PHY transaction..."
                    attempt += 1;
                    hal.sleep(self.retry_delay).await;
                }
                done => return done,
            }
        }
    }

    async fn wait_ready<H, M>(&self, hal: &H, regs: &M, reg: u32) -> Result<MdicReg, hw::Error<V>>
    where
        H: Sleep + Diag + ?Sized,
        M: Mmio,
    {
        if self.settle_first {
            hal.sleep(self.ready.poll).await;
        }
        let m = wait::bit(
            hal,
            label::<V>(Wait::MdicReady),
            regs,
            MDIC,
            MdicReg::READY,
            true,
            self.ready,
        )
        .await?;
        if m.is_set(MdicReg::ERROR) {
            // linux: hw_dbg("MDI Error\n")
            return Err(fault(Fault::Mdi { reg: reg as u8 }));
        }
        if self.check_offset && m.get(MdicReg::REG) != reg {
            // linux: e_dbg("MDI Read offset error - requested %d, returned %d\n", ..)
            return Err(fault(Fault::MdicOffset {
                requested: reg as u8,
                returned: m.get(MdicReg::REG) as u8,
            }));
        }
        Ok(m)
    }
}

#[cfg(test)]
mod tests {
    use core::cell::Cell;
    use core::pin::pin;
    use core::task::Poll;
    use std::vec::Vec;

    use hw::time::{ms, us};
    use hw::{Mmio, NopHal, exec};

    use super::*;

    mod v {
        hw::errors! {
            pub enum Wait { MdicReady => "MDIC.READY" }
            pub enum Invalid { PhyRegister(u32) => "PHY register {}" }
            pub enum Fault {
                Mdi { reg: u8 } => "MDI error {reg}",
                MdicOffset { requested: u8, returned: u8 } => "offset {requested} {returned}",
            }
        }
        impl From<crate::Wait> for Wait {
            fn from(_: crate::Wait) -> Self {
                Self::MdicReady
            }
        }
        impl From<crate::Invalid> for Invalid {
            fn from(i: crate::Invalid) -> Self {
                match i {
                    crate::Invalid::PhyRegister(r) => Self::PhyRegister(r),
                    crate::Invalid::NvmRange { .. } => Self::PhyRegister(u32::MAX),
                }
            }
        }
        impl From<crate::Fault> for Fault {
            fn from(f: crate::Fault) -> Self {
                match f {
                    crate::Fault::Mdi { reg } => Self::Mdi { reg },
                    crate::Fault::MdicOffset {
                        requested,
                        returned,
                    } => Self::MdicOffset {
                        requested,
                        returned,
                    },
                }
            }
        }
    }
    use v::{Error, Vocab};

    /// An `MDIC` that answers each command with the next scripted
    /// completion (`READY` plus the given flags and register), all ones
    /// when `gone`, and counts the commands written.
    struct Phy {
        answers: Vec<u32>,
        next: Cell<usize>,
        cmds: Cell<u32>,
        gone: bool,
    }

    impl Phy {
        fn new(answers: &[u32]) -> Self {
            Self {
                answers: answers.to_vec(),
                next: Cell::new(0),
                cmds: Cell::new(0),
                gone: false,
            }
        }
    }

    impl Mmio for Phy {
        fn read32(&self, offset: usize) -> u32 {
            assert_eq!(offset, MDIC.offset);
            if self.gone {
                return u32::MAX;
            }
            let i = self.next.get().saturating_sub(1);
            self.answers[i.min(self.answers.len() - 1)]
        }
        fn write32(&self, offset: usize, _: u32) {
            assert_eq!(offset, MDIC.offset);
            self.cmds.set(self.cmds.get() + 1);
            self.next.set(self.next.get() + 1);
        }
        fn read8(&self, _: usize) -> u8 {
            unreachable!()
        }
        fn read16(&self, _: usize) -> u16 {
            unreachable!()
        }
        fn read64(&self, _: usize) -> u64 {
            unreachable!()
        }
        fn write8(&self, _: usize, _: u8) {}
        fn write16(&self, _: usize, _: u16) {}
        fn write64(&self, _: usize, _: u64) {}
    }

    fn done(reg: u32, data: u16) -> u32 {
        MdicReg(0)
            .with(MdicReg::READY, 1)
            .with(MdicReg::REG, reg)
            .with(MdicReg::DATA, u32::from(data))
            .0
    }
    fn error(reg: u32) -> u32 {
        done(reg, 0) | MdicReg(0).with(MdicReg::ERROR, 1).0
    }

    fn read(m: Mdic<Vocab>, phy: &Phy, reg: u32) -> Result<u16, Error> {
        let hal = NopHal::<(), ()>::new();
        let f = pin!(m.read(&hal, phy, reg));
        match exec::step(f) {
            Poll::Ready(r) => r,
            Poll::Pending => panic!("NopHal sleeps complete at once"),
        }
    }

    fn mdic() -> Mdic<Vocab> {
        Mdic::new(1, Bound::new(ms(1), us(50)))
    }

    #[test]
    fn a_failed_transaction_is_retried_and_then_succeeds() {
        let phy = Phy::new(&[error(2), done(2, 0x1234)]);
        assert_eq!(read(mdic().retry(2, ms(10)), &phy, 2), Ok(0x1234));
        assert_eq!(phy.cmds.get(), 2);
        // Without retries the first failure is the answer.
        let phy = Phy::new(&[error(2), done(2, 0x1234)]);
        assert_eq!(
            read(mdic(), &phy, 2),
            Err(Error::Device(v::Fault::Mdi { reg: 2 }))
        );
        assert_eq!(phy.cmds.get(), 1);
    }

    #[test]
    fn retries_stop_after_the_last_attempt() {
        let phy = Phy::new(&[error(3)]);
        assert!(read(mdic().retry(2, ms(10)), &phy, 3).is_err());
        assert_eq!(phy.cmds.get(), 3, "one attempt plus two retries");
    }

    #[test]
    fn a_gone_device_is_not_retried() {
        let mut phy = Phy::new(&[done(1, 0)]);
        phy.gone = true;
        assert_eq!(read(mdic().retry(2, ms(10)), &phy, 1), Err(Error::Gone));
        assert_eq!(phy.cmds.get(), 1);
    }

    #[test]
    fn the_echoed_offset_is_checked_only_when_asked() {
        let phy = Phy::new(&[done(5, 0xbeef)]);
        assert_eq!(read(mdic(), &phy, 4), Ok(0xbeef));
        let phy = Phy::new(&[done(5, 0xbeef)]);
        assert_eq!(
            read(mdic().check_offset(), &phy, 4),
            Err(Error::Device(v::Fault::MdicOffset {
                requested: 4,
                returned: 5
            }))
        );
    }

    #[test]
    fn retry_policy() {
        use hw::error::Kind;
        assert!(should_retry(Kind::Timeout, 0, 1));
        assert!(should_retry(Kind::Device, 1, 2));
        assert!(!should_retry(Kind::Device, 2, 2));
        assert!(!should_retry(Kind::Gone, 0, 2));
        assert!(!should_retry(Kind::Timeout, 0, 0));
    }
}
