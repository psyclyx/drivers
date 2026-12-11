//! The borrowed hardware context every component method takes, and the
//! table of every bounded wait and fixed delay in the control path.
//!
//! Linux threads a `struct e1000_hw *hw` through every function; it owns
//! the register mapping and all state. Here the state is split into the
//! owned components ([`crate::mac::Mac`], [`crate::phy::Phy`],
//! [`crate::nvm::Nvm`], [`crate::sem::Semaphore`]) and the *context* is just
//! three borrows: the caller's `Hal`, the register region, and the wait
//! bounds. It is `Copy`, costs nothing, and lets a component method read a
//! register without owning anything.

use core::time::Duration;

use pure_hw::mmio::Access;
use pure_hw::wait::{wait_bit, wait_for};
use pure_hw::{Bits, Field, Hal, Mmio, Reg, Register};

use crate::error::{Error, Wait};
use crate::regs::STATUS;

/// Every bounded wait (`bound`, polled every `poll`) and every fixed delay
/// in the control path, with Linux's values. Tests shorten them; kernels
/// use [`Timeouts::LINUX`].
///
/// A bound is written as Linux's loop count times its per-iteration sleep
/// so the derivation can be checked against the source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `MDIC.READY`: `E1000_GEN_POLL_TIMEOUT * 3` (1920) iterations of
    /// `udelay(50)` (`igb_read_phy_reg_mdic()`).
    pub mdic_ready: Duration,
    /// Poll interval for `mdic_ready`.
    pub mdic_poll: Duration,
    /// `EERD/EEWR.DONE`: 100000 iterations of `udelay(5)`
    /// (`igb_poll_eerd_eewr_done()`).
    pub eerd_done: Duration,
    /// Poll interval for `eerd_done`.
    pub eerd_poll: Duration,
    /// `EECD.GNT`: `E1000_NVM_GRANT_ATTEMPTS` (1000) iterations of `udelay(5)`
    /// (`igb_acquire_nvm()`).
    pub nvm_grant: Duration,
    /// Poll interval for `nvm_grant`.
    pub nvm_grant_poll: Duration,
    /// `STATUS.GIO_MASTER_ENABLE` clear: `MASTER_DISABLE_TIMEOUT` (800)
    /// iterations of `udelay(100)` (`igb_disable_pcie_master()`).
    pub master_disable: Duration,
    /// Poll interval for `master_disable`.
    pub master_disable_poll: Duration,
    /// `EECD.AUTO_RD`: `AUTO_READ_DONE_TIMEOUT` (10) iterations of
    /// `usleep_range(1000, 2000)` (`igb_get_auto_rd_done()`).
    pub auto_rd_done: Duration,
    /// Poll interval for `auto_rd_done`.
    pub auto_rd_poll: Duration,
    /// `EEMNGCTL` config done: `PHY_CFG_TIMEOUT` (100) iterations of
    /// `usleep_range(1000, 2000)` (`igb_get_cfg_done_82575()`).
    pub phy_cfg_done: Duration,
    /// Poll interval for `phy_cfg_done`.
    pub phy_cfg_poll: Duration,
    /// Per-attempt sleep while polling `SWSM.SMBI`/`SWESMBI`: `udelay(50)`;
    /// the bound is `word_size + 1` attempts ([`Timeouts::swsm`]).
    pub swsm_poll: Duration,
    /// `SW_FW_SYNC` resource free: 200 iterations of `mdelay(5)`
    /// (`igb_acquire_swfw_sync_82575()`).
    pub swfw_sync: Duration,
    /// Poll interval for `swfw_sync`.
    pub swfw_sync_poll: Duration,
    /// PHY link after autoneg restart: `COPPER_LINK_UP_LIMIT` (10) ×
    /// `udelay(10)` (`igb_setup_copper_link()`).
    pub copper_link_up: Duration,
    /// Poll interval for `copper_link_up`.
    pub copper_link_poll: Duration,
    /// PHY link after forcing speed/duplex: `PHY_FORCE_LIMIT` (20) ×
    /// 100 ms (`igb_phy_force_speed_duplex_m88()`).
    pub phy_force_link: Duration,
    /// Poll interval for `phy_force_link`.
    pub phy_force_poll: Duration,
    /// Autoneg complete: `PHY_AUTO_NEG_LIMIT` (45) × `msleep(100)`
    /// (`igb_wait_autoneg()`).
    pub autoneg_complete: Duration,
    /// Poll interval for `autoneg_complete`.
    pub autoneg_poll: Duration,
    /// `EECD.FLUDONE_I210`: `E1000_FLUDONE_ATTEMPTS` (20000) × `udelay(5)`
    /// (`igb_pool_flash_update_done_i210()`).
    pub flash_update: Duration,
    /// Poll interval for `flash_update`.
    pub flash_update_poll: Duration,

    // Fixed delays.
    /// After disabling Tx and Rx before a MAC reset:
    /// `usleep_range(10000, 20000)` (`igb_reset_hw_82575()`).
    pub after_tx_rx_disable: Duration,
    /// "Add delay to insure DEV_RST has time to complete":
    /// `usleep_range(5000, 6000)` (`igb_reset_hw_82580()`).
    pub after_dev_rst: Duration,
    /// `CTRL.PHY_RST` held: `phy->reset_delay_us` (100 µs).
    pub phy_reset_assert: Duration,
    /// After releasing `PHY_RST`: `udelay(150)`.
    pub phy_reset_settle: Duration,
    /// After `BMCR.RESET`: `udelay(1)` (`igb_phy_sw_reset()`).
    pub phy_sw_reset_settle: Duration,
    /// Between the two PHY id reads: `udelay(20)` (`igb_get_phy_id()`).
    pub phy_id_gap: Duration,
    /// After an IGP PHY reset: `msleep(100)` ("Wait 100ms for MAC to
    /// configure PHY from NVM settings", `igb_copper_link_setup_igp()`).
    pub after_igp_phy_reset: Duration,
    /// SFP cage power-up before touching an SGMII PHY: `msleep(300)`.
    pub sfp_power_up: Duration,
    /// After `BMCR.PDOWN`: `usleep_range(1000, 2000)`
    /// (`igb_power_down_phy_copper()`).
    pub power_down_settle: Duration,
    /// Between I210 PLL workaround attempts: `usleep_range(1000, 2000)`
    /// (`igb_pll_workaround_i210()`).
    pub pll_retry: Duration,
    /// The watchdog's wait for the partner's receiver after a gigabit
    /// link-up: 20 retries of `msleep(100)` on `PHY_1000T_STATUS`
    /// (`igb_watchdog_task()`, "exceed max 2 second" is only logged).
    pub remote_rx_status: Duration,
    /// Poll interval for `remote_rx_status`.
    pub remote_rx_poll: Duration,
    /// After disabling the Tx queues in `igb_configure_tx()` and Rx/Tx in
    /// `igb_down()`: `usleep_range(10000, 20000)` / `(10000, 11000)`.
    pub queue_disable_settle: Duration,
    /// Between PF mailbox lock attempts: `mbx->usec_delay` (0 for the PF)
    /// — kept for symmetry with the VF side.
    pub mbx_poll: Duration,
}

impl Timeouts {
    /// The Linux values, each bound written as Linux's loop count times its
    /// per-iteration sleep so the derivation reads off the source.
    #[allow(clippy::duration_suboptimal_units)]
    pub const LINUX: Self = Self {
        mdic_ready: Duration::from_micros(1920 * 50),
        mdic_poll: Duration::from_micros(50),
        eerd_done: Duration::from_micros(100_000 * 5),
        eerd_poll: Duration::from_micros(5),
        nvm_grant: Duration::from_micros(1000 * 5),
        nvm_grant_poll: Duration::from_micros(5),
        master_disable: Duration::from_micros(800 * 100),
        master_disable_poll: Duration::from_micros(100),
        auto_rd_done: Duration::from_millis(10),
        auto_rd_poll: Duration::from_millis(1),
        phy_cfg_done: Duration::from_millis(100),
        phy_cfg_poll: Duration::from_millis(1),
        swsm_poll: Duration::from_micros(50),
        swfw_sync: Duration::from_millis(200 * 5),
        swfw_sync_poll: Duration::from_millis(5),
        copper_link_up: Duration::from_micros(10 * 10),
        copper_link_poll: Duration::from_micros(10),
        phy_force_link: Duration::from_millis(20 * 100),
        phy_force_poll: Duration::from_millis(100),
        autoneg_complete: Duration::from_millis(45 * 100),
        autoneg_poll: Duration::from_millis(100),
        flash_update: Duration::from_micros(20_000 * 5),
        flash_update_poll: Duration::from_micros(5),

        after_tx_rx_disable: Duration::from_millis(10),
        after_dev_rst: Duration::from_millis(5),
        phy_reset_assert: Duration::from_micros(100),
        phy_reset_settle: Duration::from_micros(150),
        phy_sw_reset_settle: Duration::from_micros(1),
        phy_id_gap: Duration::from_micros(20),
        after_igp_phy_reset: Duration::from_millis(100),
        sfp_power_up: Duration::from_millis(300),
        power_down_settle: Duration::from_millis(1),
        pll_retry: Duration::from_millis(1),
        remote_rx_status: Duration::from_millis(20 * 100),
        remote_rx_poll: Duration::from_millis(100),
        queue_disable_settle: Duration::from_millis(10),
        mbx_poll: Duration::ZERO,
    };

    /// The `SWSM` semaphore bound: `word_size + 1` attempts of
    /// [`swsm_poll`](Self::swsm_poll) (`igb_get_hw_semaphore()`,
    /// `timeout = hw->nvm.word_size + 1`). With a 256-word NVM and the
    /// Linux poll this is 12.85 ms.
    #[must_use]
    pub fn swsm(&self, word_size: u16) -> Duration {
        self.swsm_poll * (u32::from(word_size) + 1)
    }
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// The borrowed context a component method runs in.
pub struct Hw<'a, H: Hal> {
    /// The caller's environment.
    pub hal: &'a H,
    /// BAR0.
    pub regs: &'a H::Mmio,
    /// Wait bounds.
    pub t: &'a Timeouts,
}

impl<H: Hal> Clone for Hw<'_, H> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<H: Hal> Copy for Hw<'_, H> {}

impl<'a, H: Hal> Hw<'a, H> {
    /// Bundle the borrows.
    #[inline(always)]
    pub fn new(hal: &'a H, regs: &'a H::Mmio, t: &'a Timeouts) -> Self {
        Self { hal, regs, t }
    }

    /// `rd32(reg)`.
    #[inline(always)]
    pub fn read<T: Access>(&self, reg: Reg<T>) -> T {
        self.regs.read(reg)
    }
    /// `wr32(reg, v)`.
    #[inline(always)]
    pub fn write<T: Access>(&self, reg: Reg<T>, v: T) {
        self.regs.write(reg, v);
    }
    /// Read-modify-write.
    #[inline(always)]
    pub fn modify<T: Access>(&self, reg: Reg<T>, f: impl FnOnce(T) -> T) {
        self.regs.modify(reg, f);
    }
    /// `wrfl()`: a `STATUS` read that forces posted writes out.
    #[inline(always)]
    pub fn flush(&self) {
        let _ = self.regs.read(STATUS);
    }
    /// Does `STATUS` read all ones (the device has left the bus)?
    #[inline]
    pub fn is_gone(&self) -> bool {
        self.regs.read(STATUS).0 == u32::MAX
    }
    /// `Hal::sleep`.
    #[inline]
    pub async fn sleep(&self, d: Duration) {
        self.hal.sleep(d).await;
    }

    /// Poll `probe` every `poll` for at most `bound`; a miss becomes
    /// [`Error::Timeout`] tagged with `what`. For probes that are more than
    /// one field of one register; otherwise [`wait_bit`](Self::wait_bit).
    pub async fn wait<T>(
        &self,
        what: Wait,
        bound: Duration,
        poll: Duration,
        probe: impl FnMut() -> Option<T>,
    ) -> Result<T, Error> {
        wait_for(self.hal, bound, poll, probe)
            .await
            .map_err(|timeout| Error::Timeout {
                waiting_for: what,
                timeout,
            })
    }

    /// Poll `reg` on BAR0 every `poll` until `bit` reads `want`, for at
    /// most `bound` ([`pure_hw::wait::wait_bit`]). A miss becomes
    /// [`Error::Timeout`] tagged with `what`; an all-ones read becomes
    /// [`Error::ControllerGone`]. Returns the register value seen.
    pub async fn wait_bit<T: Access + Register>(
        &self,
        what: Wait,
        reg: Reg<T>,
        bit: Field<<T as Register>::Raw>,
        want: bool,
        bound: Duration,
        poll: Duration,
    ) -> Result<T, Error>
    where
        <T as Register>::Raw: Bits,
    {
        wait_bit(self.hal, self.regs, reg, bit, want, bound, poll)
            .await
            .map_err(|e| Error::from_wait(what, e))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_derivations() {
        let t = Timeouts::LINUX;
        assert_eq!(t.mdic_ready, Duration::from_millis(96));
        assert_eq!(t.eerd_done, Duration::from_millis(500));
        assert_eq!(t.nvm_grant, Duration::from_millis(5));
        assert_eq!(t.master_disable, Duration::from_millis(80));
        assert_eq!(t.swsm(255), Duration::from_micros(256 * 50));
        assert_eq!(t.swfw_sync, Duration::from_secs(1));
        assert_eq!(t.autoneg_complete, Duration::from_millis(4500));
        assert_eq!(t.phy_force_link, Duration::from_secs(2));
        assert_eq!(t.flash_update, Duration::from_millis(100));
        assert_eq!(Timeouts::default(), Timeouts::LINUX);
    }
}
