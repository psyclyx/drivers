//! The borrowed hardware context every component method takes, and the
//! table of every bounded wait and fixed delay in the control path.
//!
//! Linux threads `struct rtl8169_private *tp` through every function; it
//! owns the register mapping and all state. Here the state is split into
//! owned components ([`crate::phy::Phy`], the queues, the controller) and
//! the *context* is three borrows: the caller's `Hal`, the register region
//! and the wait bounds. It is `Copy`, costs nothing, and lets a component
//! method read a register without owning anything.
//!
//! Every bound is Linux's `rtl_loop_wait(tp, cond, usecs, n)` written as
//! `n * usecs`, with the per-iteration `fsleep(usecs)` as the poll.

use core::time::Duration;

use pure_hw::mmio::Access;
use pure_hw::wait::{wait_bit, wait_for};
use pure_hw::{Bits, Field, Hal, Mmio, Reg, Register};

use crate::error::{Error, Wait};
use crate::regs::{CHIP_CMD, TX_CONFIG};

/// Every bounded wait (`bound`, polled every `poll`) and every fixed delay
/// in the control path, with Linux's values. Tests shorten them; kernels
/// use [`Timeouts::LINUX`].
///
/// A bound is written as Linux's loop count times its per-iteration sleep
/// so the derivation can be checked against the `rtl_loop_wait_*()` call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `ERIAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_eriar_cond, 100, 100)`.
    pub eriar: Duration,
    /// Poll interval for `eriar`.
    pub eriar_poll: Duration,
    /// `GPHY_OCP.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_ocp_gphy_cond, 25, 10)`.
    pub gphy_ocp: Duration,
    /// Poll interval for `gphy_ocp`.
    pub gphy_ocp_poll: Duration,
    /// `PHYAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_phyar_cond, 25, 20)`.
    pub phyar: Duration,
    /// Poll interval for `phyar`.
    pub phyar_poll: Duration,
    /// "According to hardware specs a 20us delay is required after
    /// write/read complete indication, but before sending next command"
    /// (`r8169_mdio_write()`/`r8169_mdio_read()`: `udelay(20)`).
    pub phyar_gap: Duration,
    /// `EPHYAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_ephyar_cond, 10, 100)`.
    pub ephyar: Duration,
    /// Poll interval for `ephyar`.
    pub ephyar_poll: Duration,
    /// `udelay(10)` after an EPHY write (`rtl_ephy_write()`).
    pub ephyar_gap: Duration,
    /// `OCPAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_ocpar_cond, 100, 20)`.
    pub ocpar: Duration,
    /// Poll interval for `ocpar`.
    pub ocpar_poll: Duration,
    /// `CSIAR.FLAG`: `rtl_loop_wait_{low,high}(tp, &rtl_csiar_cond, 10, 100)`.
    pub csiar: Duration,
    /// Poll interval for `csiar`.
    pub csiar_poll: Duration,
    /// `EFUSEAR.FLAG`: `rtl_loop_wait_high(tp, &rtl_efusear_cond, 100, 300)`.
    pub efusear: Duration,
    /// Poll interval for `efusear`.
    pub efusear_poll: Duration,
    /// Counter command bits: `rtl_loop_wait_low(tp, &rtl_counters_cond, 10, 1000)`.
    pub counters: Duration,
    /// Poll interval for `counters`.
    pub counters_poll: Duration,
    /// `ChipCmd.CmdReset`: `rtl_loop_wait_low(tp, &rtl_chipcmd_cond, 100, 100)`.
    pub chip_reset: Duration,
    /// Poll interval for `chip_reset`.
    pub chip_reset_poll: Duration,
    /// `TxPoll.NPQ`: `rtl_loop_wait_low(tp, &rtl_npq_cond, 20, 2000)` (8168dp cleanup).
    pub npq: Duration,
    /// Poll interval for `npq`.
    pub npq_poll: Duration,
    /// `TXCFG_EMPTY` in `rtl8169_cleanup()`: `rtl_loop_wait_high(tp, &rtl_txcfg_empty_cond, 100, 666)`.
    pub txcfg_empty_cleanup: Duration,
    /// `TXCFG_EMPTY` in `rtl_wait_txrx_fifo_empty()`: `rtl_loop_wait_high(.., 100, 42)`.
    pub txcfg_empty: Duration,
    /// `MCU.RXTX_EMPTY`: `rtl_loop_wait_high(tp, &rtl_rxtx_empty_cond, 100, 42)`.
    pub rxtx_empty: Duration,
    /// `IntrMitigate 0x0103`: `rtl_loop_wait_high(tp, &rtl_rxtx_empty_cond_2, 100, 42)`.
    pub rxtx_empty_2: Duration,
    /// Poll interval for the three FIFO-empty waits.
    pub fifo_empty_poll: Duration,
    /// `MCU.LINK_LIST_RDY`: `rtl_loop_wait_high(tp, &rtl_link_list_ready_cond, 100, 42)`.
    pub link_list_ready: Duration,
    /// Poll interval for `link_list_ready`.
    pub link_list_poll: Duration,
    /// 8168dp DASH: `rtl_loop_wait_{high,low}(tp, &rtl_dp_ocp_read_cond, 10000, 10)`.
    pub dash_dp: Duration,
    /// 8168ep DASH start: `rtl_loop_wait_high(tp, &rtl_ep_ocp_read_cond, 10000, 30)`.
    pub dash_ep_start: Duration,
    /// 8168ep DASH stop: `rtl_loop_wait_low(tp, &rtl_ep_ocp_read_cond, 10000, 10)`.
    pub dash_ep_stop: Duration,
    /// Poll interval for the DASH waits.
    pub dash_poll: Duration,
    /// `IBISR0 & 0x20`: `rtl_loop_wait_high(tp, &rtl_ocp_tx_cond, 50000, 2000)`
    /// (`rtl8168ep_stop_cmac()`).
    pub ocp_tx: Duration,
    /// Poll interval for `ocp_tx`.
    pub ocp_tx_poll: Duration,
    /// MAC OCP `0xe00e` bit 13: `rtl_loop_wait_low(tp, &rtl_mac_ocp_e00e_cond, 1000, 10)`.
    pub mac_ocp_e00e: Duration,
    /// Poll interval for `mac_ocp_e00e`.
    pub mac_ocp_e00e_poll: Duration,
    /// `R8127_SDS_CMD.EXEC`: `rtl_loop_wait_low(tp, &r8127_sds_cmd_cond, 10, 100)`.
    pub sds_cmd: Duration,
    /// Poll interval for `sds_cmd`.
    pub sds_cmd_poll: Duration,
    /// `BMCR.RESET` after a firmware load: `phy_read_poll_timeout(.., 50000, 600000, true)`.
    pub phy_reset: Duration,
    /// Poll interval for `phy_reset`.
    pub phy_reset_poll: Duration,

    // Fixed delays.
    /// `fsleep(2000)` after setting `RXDV_GATED_EN` (`rtl_enable_rxdvgate()`).
    pub rxdv_gate_settle: Duration,
    /// `msleep(1)` after clearing `CmdTxEnb|CmdRxEnb` in `rtl_hw_init_8168g()`/`8125()`.
    pub hw_init_settle: Duration,
    /// `fsleep(100)` after `StopReq` in the default `rtl8169_cleanup()` branch.
    pub stop_req_settle: Duration,
    /// `fsleep(2000)` after `rtl_enable_rxdvgate()` in `rtl8169_cleanup()` (8168g+).
    pub cleanup_rxdv_settle: Duration,
    /// `mdelay(3)` in `rtl_hw_start_8411_2()`.
    pub rtl8411_2_settle: Duration,
    /// `udelay(1)` between the `0xeb54` toggles of `rtl_hw_start_8125_common()`.
    pub eb54_pulse: Duration,
    /// `msleep(100)` after disabling ALDPS before a RAM code load
    /// (`rtl8105e_hw_phy_config()`, `rtl8106e_hw_phy_config()`).
    pub aldps_disable_100: Duration,
    /// `msleep(20)` after disabling ALDPS (`rtl8402_hw_phy_config()`).
    pub aldps_disable_20: Duration,
    /// `udelay(1)` in `r8127_sfp_sds_phy_reset()`.
    pub sds_reset_low: Duration,
    /// `usleep_range(10, 20)` in `r8127_sfp_sds_phy_reset()`.
    pub sds_reset_high: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        eriar: Duration::from_millis(10),
        eriar_poll: Duration::from_micros(100),
        gphy_ocp: Duration::from_micros(25 * 10),
        gphy_ocp_poll: Duration::from_micros(25),
        phyar: Duration::from_micros(25 * 20),
        phyar_poll: Duration::from_micros(25),
        phyar_gap: Duration::from_micros(20),
        ephyar: Duration::from_millis(1),
        ephyar_poll: Duration::from_micros(10),
        ephyar_gap: Duration::from_micros(10),
        ocpar: Duration::from_millis(2),
        ocpar_poll: Duration::from_micros(100),
        csiar: Duration::from_millis(1),
        csiar_poll: Duration::from_micros(10),
        efusear: Duration::from_millis(30),
        efusear_poll: Duration::from_micros(100),
        counters: Duration::from_millis(10),
        counters_poll: Duration::from_micros(10),
        chip_reset: Duration::from_millis(10),
        chip_reset_poll: Duration::from_micros(100),
        npq: Duration::from_millis(40),
        npq_poll: Duration::from_micros(20),
        txcfg_empty_cleanup: Duration::from_micros(100 * 666),
        txcfg_empty: Duration::from_micros(100 * 42),
        rxtx_empty: Duration::from_micros(100 * 42),
        rxtx_empty_2: Duration::from_micros(100 * 42),
        fifo_empty_poll: Duration::from_micros(100),
        link_list_ready: Duration::from_micros(100 * 42),
        link_list_poll: Duration::from_micros(100),
        dash_dp: Duration::from_millis(10 * 10),
        dash_ep_start: Duration::from_millis(10 * 30),
        dash_ep_stop: Duration::from_millis(10 * 10),
        dash_poll: Duration::from_millis(10),
        ocp_tx: Duration::from_secs(100),
        ocp_tx_poll: Duration::from_millis(50),
        mac_ocp_e00e: Duration::from_millis(10),
        mac_ocp_e00e_poll: Duration::from_millis(1),
        sds_cmd: Duration::from_millis(1),
        sds_cmd_poll: Duration::from_micros(10),
        phy_reset: Duration::from_millis(600),
        phy_reset_poll: Duration::from_millis(50),

        rxdv_gate_settle: Duration::from_micros(2000),
        hw_init_settle: Duration::from_millis(1),
        stop_req_settle: Duration::from_micros(100),
        cleanup_rxdv_settle: Duration::from_micros(2000),
        rtl8411_2_settle: Duration::from_millis(3),
        eb54_pulse: Duration::from_micros(1),
        aldps_disable_100: Duration::from_millis(100),
        aldps_disable_20: Duration::from_millis(20),
        sds_reset_low: Duration::from_micros(1),
        sds_reset_high: Duration::from_micros(10),
    };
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
    /// The MMIO BAR.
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

    /// `RTL_R8/16/32(tp, reg)`.
    #[inline(always)]
    pub fn read<T: Access>(&self, reg: Reg<T>) -> T {
        self.regs.read(reg)
    }
    /// `RTL_W8/16/32(tp, reg, v)`.
    #[inline(always)]
    pub fn write<T: Access>(&self, reg: Reg<T>, v: T) {
        self.regs.write(reg, v);
    }
    /// Read-modify-write.
    #[inline(always)]
    pub fn modify<T: Access>(&self, reg: Reg<T>, f: impl FnOnce(T) -> T) {
        self.regs.modify(reg, f);
    }
    /// `r8169_mod_reg8_cond()`: set or clear `bits` in an 8-bit register,
    /// writing only if the value changes.
    #[inline]
    pub fn mod_reg8_cond(&self, reg: Reg<u8>, bits: u8, cond: bool) {
        let old = self.read(reg);
        let new = if cond { old | bits } else { old & !bits };
        if new != old {
            self.write(reg, new);
        }
    }
    /// `rtl_mod_config2()`/`rtl_mod_config5()` and friends: clear then set
    /// in an 8-bit register, always writing.
    #[inline]
    pub fn mod_reg8(&self, reg: Reg<u8>, clear: u8, set: u8) {
        let v = self.read(reg);
        self.write(reg, (v & !clear) | set);
    }
    /// `rtl_pci_commit()`: "Read an arbitrary register to commit a
    /// preceding PCI write" (`RTL_R8(tp, ChipCmd)`).
    #[inline(always)]
    pub fn pci_commit(&self) {
        let _ = self.regs.read(CHIP_CMD);
    }
    /// Does `TxConfig` read all ones (the device has left the bus;
    /// `rtl_init_one()`, `rtl_task()`)?
    #[inline]
    pub fn is_gone(&self) -> bool {
        self.regs.read(TX_CONFIG) == u32::MAX
    }
    /// `Hal::sleep` (`fsleep`/`udelay`/`msleep`).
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

    /// `rtl_loop_wait_high()`/`rtl_loop_wait_low()` for one register bit
    /// ([`pure_hw::wait::wait_bit`]). A miss becomes [`Error::Timeout`]
    /// tagged with `what`; an all-ones read becomes [`Error::ControllerGone`].
    /// Returns the register value seen.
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
        // rtl_loop_wait(tp, &rtl_eriar_cond, 100, 100): 100 iterations of 100 us.
        assert_eq!(t.eriar, Duration::from_millis(10));
        // rtl_loop_wait(tp, &rtl_ocp_gphy_cond, 25, 10).
        assert_eq!(t.gphy_ocp, Duration::from_micros(250));
        // rtl_loop_wait(tp, &rtl_phyar_cond, 25, 20).
        assert_eq!(t.phyar, Duration::from_micros(500));
        // rtl_loop_wait(tp, &rtl_chipcmd_cond, 100, 100).
        assert_eq!(t.chip_reset, Duration::from_millis(10));
        // rtl_loop_wait(tp, &rtl_ocp_tx_cond, 50000, 2000).
        assert_eq!(t.ocp_tx, Duration::from_secs(100));
        // rtl_loop_wait(tp, &rtl_npq_cond, 20, 2000).
        assert_eq!(t.npq, Duration::from_millis(40));
        assert_eq!(t.txcfg_empty_cleanup, Duration::from_micros(66_600));
        assert_eq!(t.efusear, Duration::from_millis(30));
        assert_eq!(Timeouts::default(), Timeouts::LINUX);
    }
}
