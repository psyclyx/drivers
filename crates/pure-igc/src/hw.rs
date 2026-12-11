//! The borrowed hardware context every component method takes, and the
//! table of every bounded wait and fixed delay in the control path.
//!
//! Linux threads a `struct igc_hw *hw` through every function; it owns the
//! register mapping and all state. Here the state is split into owned
//! components ([`crate::mac::Mac`], [`crate::phy::Phy`],
//! [`crate::nvm::Nvm`], [`crate::sem::Semaphore`]) and the context is
//! three borrows: the caller's `Hal`, the register region and the wait
//! bounds. Same shape as `pure_igb::hw`.

use core::time::Duration;

use pure_hw::mmio::Access;
use pure_hw::wait::{wait_bit, wait_for};
use pure_hw::{Bits, Field, Hal, Mmio, Reg, Register};

use crate::error::{Error, Wait};
use crate::regs::STATUS;

/// Every bounded wait (`x`, polled every `x_poll`) and every fixed delay
/// in the control path, with Linux's values. Tests shorten them; kernels
/// use [`Timeouts::LINUX`]. A bound is written as Linux's loop count times
/// its per-iteration sleep so the derivation can be checked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `MDIC.READY`: `IGC_GEN_POLL_TIMEOUT` (1920) × `udelay(50)`
    /// (`igc_read_phy_reg_mdic()`).
    pub mdic_ready: Duration,
    /// Poll interval for `mdic_ready`.
    pub mdic_poll: Duration,
    /// `EERD.DONE` / `EEWR.DONE`: 100000 × `udelay(5)`
    /// (`igc_poll_eerd_eewr_done()`, `igc_write_nvm_srwr()`).
    pub eerd_done: Duration,
    /// Poll interval for `eerd_done`.
    pub eerd_poll: Duration,
    /// `EECD.FLUDONE`: `IGC_FLUDONE_ATTEMPTS` (20000) × `udelay(5)`
    /// (`igc_pool_flash_update_done_i225()`).
    pub flash_update: Duration,
    /// Poll interval for `flash_update`.
    pub flash_update_poll: Duration,
    /// `STATUS.GIO_MASTER_ENABLE` clear: `MASTER_DISABLE_TIMEOUT` (800) ×
    /// `usleep_range(2000, 3000)` (`igc_disable_pcie_master()`; igb sleeps
    /// 100 µs per try, the I225 2 ms).
    pub master_disable: Duration,
    /// Poll interval for `master_disable`.
    pub master_disable_poll: Duration,
    /// `EECD.AUTO_RD`: `AUTO_READ_DONE_TIMEOUT` (10) ×
    /// `usleep_range(1000, 2000)` (`igc_get_auto_rd_done()`).
    pub auto_rd_done: Duration,
    /// Poll interval for `auto_rd_done`.
    pub auto_rd_poll: Duration,
    /// Per-attempt sleep while polling `SWSM`: `usleep_range(500, 600)`;
    /// the bound is `word_size + 1` attempts ([`Timeouts::swsm`]).
    pub swsm_poll: Duration,
    /// `SW_FW_SYNC` resource free: 200 × `mdelay(5)`
    /// (`igc_acquire_swfw_sync_i225()`).
    pub swfw_sync: Duration,
    /// Poll interval for `swfw_sync`.
    pub swfw_sync_poll: Duration,
    /// `PHPM.RST_COMP` after a PHY reset: 10000 × `udelay(1)`
    /// (`igc_phy_hw_reset()`; a miss is only logged).
    pub phy_reset_complete: Duration,
    /// Poll interval for `phy_reset_complete`.
    pub phy_reset_poll: Duration,
    /// PHY link after autoneg restart: `COPPER_LINK_UP_LIMIT` (10) ×
    /// `udelay(10)` (`igc_setup_copper_link()`).
    pub copper_link_up: Duration,
    /// Poll interval for `copper_link_up`.
    pub copper_link_poll: Duration,
    /// Rx queues to stop in `igc_rx_fifo_flush_base()`: 10 ×
    /// `usleep_range(1000, 2000)` (a miss is only logged).
    pub rx_queue_disable: Duration,
    /// Poll interval for `rx_queue_disable`.
    pub rx_queue_disable_poll: Duration,
    /// The watchdog's wait for the partner's receiver after a 1000 Mb/s
    /// link-up: 20 × `msleep(100)` on `PHY_1000T_STATUS` (only logged).
    pub remote_rx_status: Duration,
    /// Poll interval for `remote_rx_status`.
    pub remote_rx_poll: Duration,

    // Fixed delays.
    /// After disabling Tx and Rx before the MAC reset:
    /// `usleep_range(10000, 20000)` (`igc_reset_hw_base()`).
    pub after_tx_rx_disable: Duration,
    /// `CTRL.PHY_RST` held: `phy->reset_delay_us` (100 µs).
    pub phy_reset_assert: Duration,
    /// Before and after polling `RST_COMP`: `usleep_range(100, 150)`
    /// ("SW should guarantee 100us for the completion of the PHY reset").
    pub phy_reset_settle: Duration,
    /// Between the two PHY id reads: `usleep_range(200, 500)`.
    pub phy_id_gap: Duration,
    /// After `BMCR.PDOWN`: `usleep_range(1000, 2000)`.
    pub power_down_settle: Duration,
    /// After disabling Rx/Tx in `igc_down()`: `usleep_range(10000, 20000)`.
    pub queue_disable_settle: Duration,
    /// `igc_rx_fifo_flush_base()`'s flush window: `usleep_range(2000, 3000)`.
    pub rx_fifo_flush: Duration,
    /// `IGC_FLAG_NEED_LINK_UPDATE`: after a link change while the carrier
    /// is up, report the link down for `HZ` (1 s) before believing it.
    pub link_update_debounce: Duration,
}

impl Timeouts {
    /// The Linux values.
    #[allow(clippy::duration_suboptimal_units)]
    pub const LINUX: Self = Self {
        mdic_ready: Duration::from_micros(1920 * 50),
        mdic_poll: Duration::from_micros(50),
        eerd_done: Duration::from_micros(100_000 * 5),
        eerd_poll: Duration::from_micros(5),
        flash_update: Duration::from_micros(20_000 * 5),
        flash_update_poll: Duration::from_micros(5),
        master_disable: Duration::from_millis(800 * 2),
        master_disable_poll: Duration::from_millis(2),
        auto_rd_done: Duration::from_millis(10),
        auto_rd_poll: Duration::from_millis(1),
        swsm_poll: Duration::from_micros(500),
        swfw_sync: Duration::from_millis(200 * 5),
        swfw_sync_poll: Duration::from_millis(5),
        phy_reset_complete: Duration::from_micros(10_000),
        phy_reset_poll: Duration::from_micros(1),
        copper_link_up: Duration::from_micros(10 * 10),
        copper_link_poll: Duration::from_micros(10),
        rx_queue_disable: Duration::from_millis(10),
        rx_queue_disable_poll: Duration::from_millis(1),
        remote_rx_status: Duration::from_millis(20 * 100),
        remote_rx_poll: Duration::from_millis(100),

        after_tx_rx_disable: Duration::from_millis(10),
        phy_reset_assert: Duration::from_micros(100),
        phy_reset_settle: Duration::from_micros(100),
        phy_id_gap: Duration::from_micros(200),
        power_down_settle: Duration::from_millis(1),
        queue_disable_settle: Duration::from_millis(10),
        rx_fifo_flush: Duration::from_millis(2),
        link_update_debounce: Duration::from_secs(1),
    };

    /// The `SWSM` bound: `word_size + 1` attempts of
    /// [`swsm_poll`](Self::swsm_poll) (`igc_get_hw_semaphore_i225()`,
    /// `timeout = hw->nvm.word_size + 1`).
    #[must_use]
    pub fn swsm(&self, word_size: u16) -> Duration {
        self.swsm_poll * (u32::from(word_size) + 1)
    }

    /// How many polls of `poll` fit in `bound` (at least one): Linux's
    /// loop count, recovered for the loops that count attempts.
    #[must_use]
    pub fn attempts(bound: Duration, poll: Duration) -> u32 {
        let n = bound.as_nanos() / poll.as_nanos().max(1);
        u32::try_from(n).unwrap_or(u32::MAX).max(1)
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
    /// Does `STATUS` read all ones (`igc_rd32()`'s "PCIe link lost")?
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
    /// [`Error::Timeout`] tagged with `what`.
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

    /// Poll `reg` until `bit` reads `want` ([`pure_hw::wait::wait_bit`]);
    /// a miss is [`Error::Timeout`] tagged with `what`, an all-ones read
    /// [`Error::ControllerGone`].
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
        assert_eq!(t.flash_update, Duration::from_millis(100));
        assert_eq!(t.master_disable, Duration::from_millis(1600));
        assert_eq!(t.swsm(255), Duration::from_millis(128));
        assert_eq!(t.swfw_sync, Duration::from_secs(1));
        assert_eq!(t.phy_reset_complete, Duration::from_millis(10));
        assert_eq!(t.remote_rx_status, Duration::from_secs(2));
        assert_eq!(Timeouts::attempts(t.swfw_sync, t.swfw_sync_poll), 200);
        assert_eq!(Timeouts::attempts(t.copper_link_up, t.copper_link_poll), 10);
        assert_eq!(Timeouts::attempts(Duration::ZERO, Duration::ZERO), 1);
        assert_eq!(Timeouts::default(), Timeouts::LINUX);
    }
}
