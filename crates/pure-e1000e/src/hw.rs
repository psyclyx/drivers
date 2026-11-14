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
    /// `MDIC.READY`: `E1000_GEN_POLL_TIMEOUT * 3` iterations of `udelay(50)`
    /// (`e1000e_read_phy_reg_mdic()`, "Increasing the time out as testing
    /// showed failures with the lower time out").
    pub mdic_ready: Duration,
    /// Poll interval for `mdic_ready`.
    pub mdic_poll: Duration,
    /// `mdelay(10)` between MDIC retries when retries are enabled.
    pub mdic_retry_delay: Duration,
    /// `udelay(100)` after every MDIC transaction on 82579 ("avoid reading
    /// duplicate data in the next MDIC transaction").
    pub mdic_pch2lan_gap: Duration,
    /// `EERD/EEWR.DONE`: 100000 iterations of `udelay(5)`
    /// (`e1000e_poll_eerd_eewr_done()`).
    pub eerd_done: Duration,
    /// Poll interval for `eerd_done`.
    pub eerd_poll: Duration,
    /// `EECD.GNT`: `E1000_NVM_GRANT_ATTEMPTS` (1000) iterations of `udelay(5)`
    /// (`e1000e_acquire_nvm()`).
    pub nvm_grant: Duration,
    /// Poll interval for `nvm_grant`.
    pub nvm_grant_poll: Duration,
    /// `STATUS.GIO_MASTER_ENABLE` clear: `MASTER_DISABLE_TIMEOUT` (800)
    /// iterations of `usleep_range(100, 200)` (`e1000e_disable_pcie_master()`).
    pub master_disable: Duration,
    /// Poll interval for `master_disable`.
    pub master_disable_poll: Duration,
    /// `EECD.AUTO_RD`: `AUTO_READ_DONE_TIMEOUT` (10) iterations of
    /// `usleep_range(1000, 2000)` (`e1000e_get_auto_rd_done()`).
    pub auto_rd_done: Duration,
    /// Poll interval for `auto_rd_done`.
    pub auto_rd_poll: Duration,
    /// `EEMNGCTL` config done: `PHY_CFG_TIMEOUT` (100) iterations of
    /// `usleep_range(1000, 2000)` (`e1000_get_cfg_done_82571()`).
    pub phy_cfg_done: Duration,
    /// Poll interval for `phy_cfg_done`.
    pub phy_cfg_poll: Duration,
    /// Per-attempt sleep while polling `SWSM.SMBI`/`SWESMBI`:
    /// `usleep_range(50, 100)`; the bound is `word_size + 1` attempts
    /// ([`Timeouts::swsm`]).
    pub swsm_poll: Duration,
    /// `EXTCNF_CTRL.MDIO_SW_OWNERSHIP`: `MDIO_OWNERSHIP_TIMEOUT` (10)
    /// iterations of `usleep_range(2000, 4000)` (`e1000_get_hw_semaphore_82573()`).
    pub mdio_ownership: Duration,
    /// Poll interval for `mdio_ownership`.
    pub mdio_ownership_poll: Duration,
    /// `EXTCNF_CTRL.SWFLAG` clear: `PHY_CFG_TIMEOUT` (100) × `mdelay(1)`
    /// (`e1000_acquire_swflag_ich8lan()`).
    pub swflag_clear: Duration,
    /// `EXTCNF_CTRL.SWFLAG` latched: `SW_FLAG_TIMEOUT` (1000) × `mdelay(1)`.
    pub swflag_set: Duration,
    /// Poll interval for the two `swflag` waits.
    pub swflag_poll: Duration,
    /// `STATUS.LAN_INIT_DONE`: `E1000_ICH8_LAN_INIT_TIMEOUT` (1500) ×
    /// `usleep_range(100, 200)` (`e1000_lan_init_done_ich8lan()`).
    pub lan_init_done: Duration,
    /// Poll interval for `lan_init_done`.
    pub lan_init_poll: Duration,
    /// `FWSM.RSPCIPHY`: 30 × `usleep_range(10000, 11000)`
    /// (`e1000_check_reset_block_ich8lan()`).
    pub reset_block: Duration,
    /// Poll interval for `reset_block`.
    pub reset_block_poll: Duration,
    /// Flash cycle done: `ICH_FLASH_READ_COMMAND_TIMEOUT` (10 000 000) ×
    /// `udelay(1)` ("Requires up to 10 seconds when MNG might be accessing
    /// part", `ich8lan.h`).
    pub flash_cycle: Duration,
    /// Poll interval for `flash_cycle` and `flash_idle`.
    pub flash_poll: Duration,
    /// `STATUS.LU` on fiber/serdes: `FIBER_LINK_UP_LIMIT` (50) ×
    /// `usleep_range(10000, 11000)` (`e1000_poll_fiber_serdes_link_generic()`).
    pub fiber_link_up: Duration,
    /// Poll interval for `fiber_link_up`.
    pub fiber_link_poll: Duration,
    /// PHY link after autoneg restart: `COPPER_LINK_UP_LIMIT` (10) ×
    /// `udelay(10)` (`e1000e_setup_copper_link()`).
    pub copper_link_up: Duration,
    /// Poll interval for `copper_link_up`.
    pub copper_link_poll: Duration,
    /// PHY link after forcing speed/duplex: `PHY_FORCE_LIMIT` (20) ×
    /// 100 ms (`e1000e_phy_force_speed_duplex_m88()`).
    pub phy_force_link: Duration,
    /// Poll interval for `phy_force_link`.
    pub phy_force_poll: Duration,
    /// Autoneg complete: `PHY_AUTO_NEG_LIMIT` (45) × `msleep(100)`
    /// (`e1000_wait_autoneg()`).
    pub autoneg_complete: Duration,
    /// Poll interval for `autoneg_complete`.
    pub autoneg_poll: Duration,
    /// `FWSM.ULP_CFG_DONE` clear: 250 × `usleep_range(10000, 11000)`
    /// (`e1000_disable_ulp_lpt_lp()`).
    pub ulp_cfg_done: Duration,
    /// Poll interval for `ulp_cfg_done`.
    pub ulp_cfg_poll: Duration,
    /// `CTRL_EXT.LPCD` after a LANPHYPC toggle: 20 × `usleep_range(5000, 6000)`
    /// (`e1000_toggle_lanphypc_pch_lpt()`).
    pub lanphypc_done: Duration,
    /// Poll interval for `lanphypc_done`.
    pub lanphypc_poll: Duration,
    /// `STATUS.PCIM_STATE` clear: 100 × `usleep_range(10000, 20000)`
    /// (`e1000_watchdog_task()` DMoff exit).
    pub dmoff_exit: Duration,
    /// Poll interval for `dmoff_exit`.
    pub dmoff_poll: Duration,
    /// `FEXT.PHY_CABLE_DISCONNECTED`: 100 × `msleep(50)` (`e1000_enable_ulp_lpt_lp()`).
    pub cable_disconnected: Duration,
    /// Poll interval for `cable_disconnected`.
    pub cable_disconnected_poll: Duration,
    /// `EECD.FLUPD` clear: `E1000_FLASH_UPDATES` (2000) × `usleep_range(1000, 2000)`.
    pub flash_update: Duration,
    /// Poll interval for `flash_update`.
    pub flash_update_poll: Duration,

    // Fixed delays.
    /// After disabling Tx and Rx before a MAC reset: `usleep_range(10000, 11000)`
    /// (`e1000_reset_hw_82571()`, `e1000_reset_hw_ich8lan()`).
    pub after_tx_rx_disable: Duration,
    /// After the global reset on 82573/82574/82583: `msleep(25)`.
    pub after_mac_reset_82573: Duration,
    /// After the global reset on ICH: `msleep(20)` ("cannot issue a flush
    /// here because it hangs the hardware").
    pub after_mac_reset_ich: Duration,
    /// Before `CTRL_EXT.EE_RST` on flash parts: `usleep_range(10, 20)`.
    pub before_ee_rst: Duration,
    /// `CTRL.PHY_RST` held: `phy->reset_delay_us` (100 µs).
    pub phy_reset_assert: Duration,
    /// After releasing `PHY_RST`: `usleep_range(150, 300)`.
    pub phy_reset_settle: Duration,
    /// `e1000e_get_cfg_done_generic()`: `mdelay(10)`.
    pub phy_cfg_done_generic: Duration,
    /// After an IGP PHY reset before touching it: `msleep(100)` ("Wait 100ms
    /// for MAC to configure PHY from NVM settings", `e1000e_copper_link_setup_igp()`).
    pub after_igp_phy_reset: Duration,
    /// "Allow time for h/w to get to quiescent state after reset":
    /// `usleep_range(10000, 11000)` (`e1000_post_phy_reset_ich8lan()`).
    pub post_phy_reset_quiesce: Duration,
    /// Between the two PHY id reads: `usleep_range(20, 40)`.
    pub phy_id_gap: Duration,
    /// After writing `CTRL` with `LRST` clear on fiber: `usleep_range(1000, 2000)`.
    pub link_reset_settle: Duration,
    /// After clearing `RCTL.EN` in `e1000_configure_rx()`: `usleep_range(10000, 11000)`.
    pub rctl_disable_settle: Duration,
    /// Around the K1 speed-bypass dance: `usleep_range(20, 40)`.
    pub k1_settle: Duration,
    /// LANPHYPC override pulse: `usleep_range(10, 20)`.
    pub lanphypc_pulse: Duration,
    /// After LANPHYPC toggle, pre-LPT: `msleep(50)`.
    pub lanphypc_settle_pre_lpt: Duration,
    /// After LANPHYPC toggle, LPT+: `msleep(30)`.
    pub lanphypc_settle_lpt: Duration,
    /// "Wait 50 milliseconds for MAC to finish any retries" after forcing
    /// SMBus mode.
    pub smbus_settle: Duration,
    /// After a Kumeran access: `udelay(2)`.
    pub kmrn_access: Duration,
    /// After `BMCR.PDOWN`: `usleep_range(1000, 2000)`.
    pub power_down_settle: Duration,
    /// Before re-reading the sticky `RXCW` bits: `usleep_range(10, 20)`.
    pub rxcw_sticky: Duration,
    /// Before each flash cycle attempt: `udelay(1)`.
    pub flash_cycle_gap: Duration,
    /// After the flush descriptor in `e1000_flush_tx_ring()`: `usleep_range(200, 250)`.
    pub flush_tx: Duration,
    /// Around `e1000_flush_rx_ring()`: `usleep_range(100, 150)`.
    pub flush_rx: Duration,
    /// "Wait for basic configuration completes" after ULP disable with
    /// force: `msleep(50)`.
    pub ulp_force_settle: Duration,
    /// `e1000_link_stall_workaround_hv()`: `msleep(200)`.
    pub link_stall: Duration,
    /// Kumeran lock-loss retry: `mdelay(5)`.
    pub kmrn_lock_loss_retry: Duration,
    /// Gate/ungate automatic PHY configuration on 82579: `usleep_range(10000, 11000)`.
    pub gate_phy_cfg: Duration,
    /// `e1000e_determine_phy_address()`: `usleep_range(1000, 2000)` between tries.
    pub phy_addr_probe_gap: Duration,
    /// Between PHY id retries in `e1000_init_phy_params_ich8lan()`: `usleep_range(1000, 1100)`.
    pub phy_id_retry_gap: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        mdic_ready: Duration::from_millis(96),
        mdic_poll: Duration::from_micros(50),
        mdic_retry_delay: Duration::from_millis(10),
        mdic_pch2lan_gap: Duration::from_micros(100),
        eerd_done: Duration::from_millis(500),
        eerd_poll: Duration::from_micros(5),
        nvm_grant: Duration::from_millis(5),
        nvm_grant_poll: Duration::from_micros(5),
        master_disable: Duration::from_millis(80),
        master_disable_poll: Duration::from_micros(100),
        auto_rd_done: Duration::from_millis(10),
        auto_rd_poll: Duration::from_millis(1),
        phy_cfg_done: Duration::from_millis(100),
        phy_cfg_poll: Duration::from_millis(1),
        swsm_poll: Duration::from_micros(50),
        mdio_ownership: Duration::from_millis(10 * 2),
        mdio_ownership_poll: Duration::from_millis(2),
        swflag_clear: Duration::from_millis(100),
        swflag_set: Duration::from_millis(1000),
        swflag_poll: Duration::from_millis(1),
        lan_init_done: Duration::from_millis(150),
        lan_init_poll: Duration::from_micros(100),
        reset_block: Duration::from_millis(30 * 10),
        reset_block_poll: Duration::from_millis(10),
        flash_cycle: Duration::from_secs(10),
        flash_poll: Duration::from_micros(1),
        fiber_link_up: Duration::from_millis(50 * 10),
        fiber_link_poll: Duration::from_millis(10),
        copper_link_up: Duration::from_micros(10 * 10),
        copper_link_poll: Duration::from_micros(10),
        phy_force_link: Duration::from_secs(2),
        phy_force_poll: Duration::from_millis(100),
        autoneg_complete: Duration::from_millis(45 * 100),
        autoneg_poll: Duration::from_millis(100),
        ulp_cfg_done: Duration::from_millis(250 * 10),
        ulp_cfg_poll: Duration::from_millis(10),
        lanphypc_done: Duration::from_millis(20 * 5),
        lanphypc_poll: Duration::from_millis(5),
        dmoff_exit: Duration::from_secs(1),
        dmoff_poll: Duration::from_millis(10),
        cable_disconnected: Duration::from_secs(5),
        cable_disconnected_poll: Duration::from_millis(50),
        flash_update: Duration::from_millis(2000),
        flash_update_poll: Duration::from_millis(1),

        after_tx_rx_disable: Duration::from_millis(10),
        after_mac_reset_82573: Duration::from_millis(25),
        after_mac_reset_ich: Duration::from_millis(20),
        before_ee_rst: Duration::from_micros(10),
        phy_reset_assert: Duration::from_micros(100),
        phy_reset_settle: Duration::from_micros(150),
        phy_cfg_done_generic: Duration::from_millis(10),
        after_igp_phy_reset: Duration::from_millis(100),
        post_phy_reset_quiesce: Duration::from_millis(10),
        phy_id_gap: Duration::from_micros(20),
        link_reset_settle: Duration::from_millis(1),
        rctl_disable_settle: Duration::from_millis(10),
        k1_settle: Duration::from_micros(20),
        lanphypc_pulse: Duration::from_micros(10),
        lanphypc_settle_pre_lpt: Duration::from_millis(50),
        lanphypc_settle_lpt: Duration::from_millis(30),
        smbus_settle: Duration::from_millis(50),
        kmrn_access: Duration::from_micros(2),
        power_down_settle: Duration::from_millis(1),
        rxcw_sticky: Duration::from_micros(10),
        flash_cycle_gap: Duration::from_micros(1),
        flush_tx: Duration::from_micros(200),
        flush_rx: Duration::from_micros(100),
        ulp_force_settle: Duration::from_millis(50),
        link_stall: Duration::from_millis(200),
        kmrn_lock_loss_retry: Duration::from_millis(5),
        gate_phy_cfg: Duration::from_millis(10),
        phy_addr_probe_gap: Duration::from_millis(1),
        phy_id_retry_gap: Duration::from_millis(1),
    };

    /// The `SWSM` semaphore bound: `word_size + 1` attempts of
    /// [`swsm_poll`](Self::swsm_poll) (`e1000e_get_hw_semaphore()`,
    /// `timeout = hw->nvm.word_size + 1`). With a 2048-word NVM and the
    /// Linux poll this is about 100 ms.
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
    /// The ICH flash register window, if this part has one and the caller
    /// mapped it (`hw->flash_address`). `None` on 82571-class parts and on
    /// SPT+ where the flash registers live inside BAR0.
    pub flash: Option<&'a H::Mmio>,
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
    pub fn new(hal: &'a H, regs: &'a H::Mmio, flash: Option<&'a H::Mmio>, t: &'a Timeouts) -> Self {
        Self {
            hal,
            regs,
            flash,
            t,
        }
    }

    /// `er32(reg)`.
    #[inline(always)]
    pub fn read<T: Access>(&self, reg: Reg<T>) -> T {
        self.regs.read(reg)
    }
    /// `ew32(reg, v)`.
    #[inline(always)]
    pub fn write<T: Access>(&self, reg: Reg<T>, v: T) {
        self.regs.write(reg, v);
    }
    /// Read-modify-write.
    #[inline(always)]
    pub fn modify<T: Access>(&self, reg: Reg<T>, f: impl FnOnce(T) -> T) {
        self.regs.modify(reg, f);
    }
    /// `e1e_flush()`: a `STATUS` read that forces posted writes out.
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
        assert_eq!(t.master_disable, Duration::from_millis(80));
        assert_eq!(t.swsm(2047), Duration::from_micros(2048 * 50));
        assert_eq!(t.swsm(63), Duration::from_micros(3200));
        assert_eq!(t.lan_init_done, Duration::from_millis(150));
        assert_eq!(t.autoneg_complete, Duration::from_millis(4500));
        assert_eq!(Timeouts::default(), Timeouts::LINUX);
    }
}
