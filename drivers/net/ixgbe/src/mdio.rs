//! Clause-45 MDIO through `MSCA`/`MSRWD` (Linux `ixgbe_phy.c`
//! `ixgbe_read_phy_reg_mdi()`, `ixgbe_write_phy_reg_mdi()`,
//! `ixgbe_read_phy_reg_generic()`, `ixgbe_write_phy_reg_generic()`).
//!
//! Every access is two MDIO cycles: an address cycle naming the register,
//! then the read or write, each started by setting `MSCA.MDI_COMMAND` and
//! finished when the MAC clears it (100 polls of 10 µs). The `_generic`
//! forms hold the port's PHY semaphore around the pair.

use hw::{Bound, Diag, Mmio, Sleep, wait};

use crate::ctx::Hw;
use crate::error::{Result, Wait};
use crate::regs::{MSCA, MSRWD, MSRWD_READ_DATA_SHIFT, Msca};
use crate::sem::Semaphore;

/// The `MSCA` value for one cycle: `op` (`Msca::OP_*`) on register `reg`
/// of MMD `dev` at PHY address `addr`, started.
#[inline]
#[must_use]
pub const fn command(op: u32, addr: u8, dev: u8, reg: u16) -> Msca {
    Msca(0)
        .with(Msca::NP_ADDR, reg as u32)
        .with(Msca::DEV_TYPE, dev as u32)
        .with(Msca::PHY_ADDR, addr as u32)
        .with(Msca::OP_CODE, op)
        .with(Msca::MDI_COMMAND, 1)
}

/// One PHY's clause-45 access: its address and the cycle bound. `Copy`,
/// holds no state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mdio {
    /// PHY address (`phy.mdio.prtad`).
    pub addr: u8,
    /// `MSCA.MDI_COMMAND` to clear: `IXGBE_MDIO_COMMAND_TIMEOUT` (100) ×
    /// `udelay(10)`.
    pub cycle: Bound,
    /// The port's `SW_FW_SYNC` PHY bit (`phy.phy_semaphore_mask`).
    pub semaphore_mask: u32,
}

impl Mdio {
    /// One cycle: write `MSCA`, wait for `MDI_COMMAND` to clear. Linux
    /// sleeps before the first look ("Check every 10 usec").
    async fn cycle<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        cmd: Msca,
    ) -> Result<()> {
        hw.write(MSCA, cmd);
        hw.sleep(self.cycle.poll).await;
        wait::bit(
            hw.hal,
            Wait::MdiCommand,
            hw.regs,
            MSCA,
            Msca::MDI_COMMAND,
            false,
            self.cycle,
        )
        .await?;
        Ok(())
    }

    /// `ixgbe_read_phy_reg_mdi()`: address cycle, read cycle, `MSRWD`
    /// bits 31:16. The caller holds the PHY semaphore.
    pub async fn read_mdi<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        dev: u8,
        reg: u16,
    ) -> Result<u16> {
        self.cycle(hw, command(Msca::OP_ADDR_CYCLE, self.addr, dev, reg))
            .await?;
        self.cycle(hw, command(Msca::OP_READ, self.addr, dev, reg))
            .await?;
        Ok((hw.read(MSRWD) >> MSRWD_READ_DATA_SHIFT) as u16)
    }

    /// `ixgbe_write_phy_reg_mdi()`: data into `MSRWD`, address cycle,
    /// write cycle.
    pub async fn write_mdi<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        dev: u8,
        reg: u16,
        data: u16,
    ) -> Result<()> {
        hw.write(MSRWD, u32::from(data));
        self.cycle(hw, command(Msca::OP_ADDR_CYCLE, self.addr, dev, reg))
            .await?;
        self.cycle(hw, command(Msca::OP_WRITE, self.addr, dev, reg))
            .await
    }

    /// `ixgbe_read_phy_reg_generic()`: [`read_mdi`](Self::read_mdi) under
    /// the PHY semaphore.
    pub async fn read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        dev: u8,
        reg: u16,
    ) -> Result<u16> {
        sem.acquire(hw, self.semaphore_mask).await?;
        let r = self.read_mdi(hw, dev, reg).await;
        sem.release(hw, self.semaphore_mask).await;
        r
    }

    /// `ixgbe_write_phy_reg_generic()`.
    pub async fn write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        dev: u8,
        reg: u16,
        data: u16,
    ) -> Result<()> {
        sem.acquire(hw, self.semaphore_mask).await?;
        let r = self.write_mdi(hw, dev, reg, data).await;
        sem.release(hw, self.semaphore_mask).await;
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_follow_ixgbe_type_h() {
        // read of 1.2 (PMA/PMD DEVID1) at PHY 0
        let c = command(Msca::OP_READ, 0, 1, 2);
        assert_eq!(c.0, 0x0C00_0000 | 0x4000_0000 | (1 << 16) | 2);
        let a = command(Msca::OP_ADDR_CYCLE, 5, 7, 0xC400);
        assert_eq!(a.0, 0x4000_0000 | (5 << 21) | (7 << 16) | 0xC400);
        assert_eq!(command(Msca::OP_WRITE, 0, 0, 0).0, 0x4400_0000);
    }
}
