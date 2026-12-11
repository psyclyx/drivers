//! Clause-22 PHY access through `MDIC` (Linux `e1000e_read_phy_reg_mdic()`,
//! `igb_read_phy_reg_mdic()`, `igc_read_phy_reg_mdic()` and their write
//! twins): write the opcode, poll `READY`, check `E`.
//!
//! The caller holds whatever semaphore guards the PHY; [`Mdic`] is only the
//! transaction.

use core::marker::PhantomData;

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
            .finish()
    }
}
impl<V> PartialEq for Mdic<V> {
    fn eq(&self, o: &Self) -> bool {
        self.addr == o.addr && self.ready == o.ready && self.settle_first == o.settle_first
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

impl<V: Vocab> Mdic<V> {
    /// For the PHY at `addr`, `READY` polled within `ready`.
    #[must_use]
    pub const fn new(addr: u8, ready: Bound) -> Self {
        Self {
            addr,
            ready,
            settle_first: false,
            _v: PhantomData,
        }
    }

    /// Sleep one poll interval before the first `READY` read.
    #[must_use]
    pub const fn settle_first(mut self) -> Self {
        self.settle_first = true;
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
        regs.write(MDIC, read_command(self.addr, reg));
        let m = self.wait_ready(hal, regs, reg).await?;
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
        regs.write(MDIC, write_command(self.addr, reg, data));
        self.wait_ready(hal, regs, reg).await.map(drop)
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
        Ok(m)
    }
}
