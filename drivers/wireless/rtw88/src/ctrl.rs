//! The control path: [`Controller`], [`Config`], [`Timeouts`], [`Retries`],
//! [`Recovery`], and the lifecycle of Linux `main.c`/`mac.c`/`pci.c`/`fw.c`:
//! `rtw_chip_parameter_setup()`, `rtw_chip_efuse_info_setup()`,
//! `rtw_pci_phy_cfg()`, `rtw_power_on()` (`rtw_hci_setup()`,
//! `rtw_mac_power_on()`, `rtw_download_firmware()`, `rtw_mac_init()`'s
//! transport half, `rtw_hci_start()`, the general/PHY-DM info H2Cs),
//! `rtw_power_off()`, the H2C channel (`rtw_fw_send_h2c_command()`,
//! `rtw_fw_send_h2c_packet()`), the firmware-crash interrupt
//! (`rtw_fw_c2h_cmd_isr()`), and LPS deep power-mode changes
//! (`rtw_power_mode_change()`, `rtw_pci_deep_ps()`).
//!
//! The controller owns the register handle, the chip row, the lifecycle
//! state, the H2C mailbox and sequence counters, and the ring layout it
//! last programmed. It never owns a ring: methods that send through one
//! take it by `&mut`.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::wait::{self, Bound};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, PciConfig, PciKey, Sleep, lifecycle, log};

use crate::chip::ChipInfo;
use crate::error::{Error, Fault, Invalid, Unsupported, Wait};
use crate::fifo::{self, FifoLayout};
use crate::irq::{IrqHandle, Masks};
use crate::mac::Switch;
use crate::pcie::{PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, tolerate};
use crate::power::Env;
use crate::queue::TxQueue;
use crate::quirks::{self, Quirks};
use crate::regs::{self, bits::*};
use crate::rsvd::RsvdPage;
use crate::rx::{RxBuf, RxNext, RxRing};
use crate::tx::{RingId, RingPlan, TxRing};
use crate::wire::efuse::{self, EfuseError, EfuseInfo};
use crate::wire::fw::{FW_FEATURE_LCLK, FW_FEATURE_PG, FW_FEATURE_TX_WAKE, FwImage, FwVersion};
use crate::wire::h2c::{
    self, C2h, H2C_BOXES, H2C_CMD_SIZE, HW_FEATURE_LEN, HwCap, command_words, fw_rf,
};
use crate::wire::txdesc::TxDesc;

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `do_pwr_poll_cmd()`: `read_poll_timeout_atomic(.., 50, 50 * RTW_PWR_POLLING_CNT)`.
    pub pwr_poll: Bound,
    /// `rtw_dump_physical_efuse_map()`: `udelay(1)` up to 1000000 times per byte.
    pub efuse: Bound,
    /// `check_hw_ready()`: 1000 looks 10 µs apart (LLT, beacon valid, DDMA,
    /// firmware ready, LTE coex).
    pub hw_ready: Bound,
    /// `en_download_firmware_legacy()`: 10 looks 20 ms apart.
    pub fwdl_enable: Bound,
    /// `download_firmware_validate_legacy()`: 10 looks 20 ms apart.
    pub fw_ready_legacy: Bound,
    /// `rtw_fw_send_h2c_command()`: `read_poll_timeout_atomic(.., 100, 3000)`.
    pub h2c_box: Bound,
    /// `rtw_dbi_write8()`/`rtw_mdio_write()`: `RTW_PCI_WR_RETRY_CNT` looks 10 µs apart.
    pub pcie_flag: Bound,
    /// `rtw_power_mode_change()`: `read_poll_timeout_atomic(.., 100, 15000)`.
    pub cpwm: Bound,
    /// `COEX_REQUEST_TIMEOUT`: a C2H answering an H2C query.
    pub c2h: Bound,
    /// `__pci_flush_queue()`: 30 looks 1 µs apart.
    pub tx_flush: Bound,
    /// `__rtw_mac_flush_prio_queue()`: 5 looks 20 ms apart.
    pub prio_flush: Bound,
    /// `__rtw_mac_init_system_cfg_legacy()`: `mdelay(2)` after `REG_CR` and `REG_HWSEQ_CTRL`.
    pub cr_settle: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        pwr_poll: Bound::new(ms(1000), us(50)),
        efuse: Bound::new(s(1), us(1)),
        hw_ready: Bound::new(ms(10), us(10)),
        fwdl_enable: Bound::new(ms(200), ms(20)),
        fw_ready_legacy: Bound::new(ms(200), ms(20)),
        h2c_box: Bound::new(us(3000), us(100)),
        pcie_flag: Bound::new(us(200), us(10)),
        cpwm: Bound::new(ms(15), us(100)),
        c2h: Bound::new(ms(10), us(100)),
        tx_flush: Bound::new(us(30), us(1)),
        prio_flush: Bound::new(ms(100), ms(20)),
        cr_settle: ms(2),
    };
}

/// Linux's repeat counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `rtw_mac_power_on()`: power-on attempts (the second after a
    /// power-off, when the MAC was found already on).
    pub power_on: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self { power_on: 2 };
}

/// How far a failure escalates: what the caller must do next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing: carry on.
    None,
    /// Restart the device: [`Controller::stop`], reset the rings, and
    /// [`Controller::bring_up`] again (`rtw_fw_recovery()` →
    /// `ieee80211_restart_hw()`).
    Restart,
}

/// What each recoverable failure escalates to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Recovery {
    /// A firmware crash (`C2HCMD` with `REG_MCU_TST_CFG == VAL_FW_TRIGGER`):
    /// Linux dumps and restarts.
    pub fw_crash: Escalation,
    /// The firmware never acknowledged a power-mode change
    /// (`rtw_power_mode_change()`): Linux warns, dumps and carries on.
    pub lps_ack: Escalation,
}

impl Recovery {
    /// Linux's policy.
    pub const LINUX: Self = Self {
        fw_crash: Escalation::Restart,
        lps_ack: Escalation::None,
    };
}

/// Everything decided before attach.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The function's identity.
    pub key: PciKey,
    /// The chip row.
    pub chip: &'static ChipInfo,
    /// Platform quirks ([`quirks::dmi_quirks`], [`quirks::rx_no_aspm`]).
    pub quirks: Quirks,
    /// The interrupt masks (`rtw_pci_init()`).
    pub masks: Masks,
    /// Recovery policy.
    pub recovery: Recovery,
    /// Bounds and delays.
    pub timeouts: Timeouts,
    /// Repeat counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults for a function the rtw88 id tables bind; `None`
    /// for one they do not.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let chip = quirks::board_for(key)?;
        Some(Self {
            key,
            chip,
            quirks: quirks::quirks_for(key),
            masks: Masks::LINUX,
            recovery: Recovery::LINUX,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        })
    }
}

/// Where the device is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached; nothing written.
    New,
    /// The MAC is powered (`rtw_mac_power_on()`).
    PoweredOn,
    /// Firmware running (`RTW_FLAG_FW_RUNNING`).
    FwReady,
    /// The TX FIFO, queue mapping and H2C queue are configured (`rtw_mac_init()`).
    Configured,
    /// Interrupts on (`rtw_hci_start()`).
    Running,
    /// Powered off.
    Stopped,
    /// A sequence failed part-way, or the firmware crashed: power off and start over.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        PoweredOn => Reset,
        FwReady => Configured,
        Configured => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// `enum rtw_lps_deep_mode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeepMode {
    /// `LPS_DEEP_MODE_NONE`.
    None,
    /// `LPS_DEEP_MODE_LCLK`.
    Lclk,
    /// `LPS_DEEP_MODE_PG`.
    Pg,
}

/// What the driver learned at run time (never mixed into [`Config`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// The e-fuse, once read ([`Controller::probe`]).
    pub efuse: Option<EfuseInfo>,
    /// The firmware's hardware feature report.
    pub hw_cap: Option<HwCap>,
    /// `PCI_EXP_LNKCTL` as [`Controller::init_pci`] read it.
    pub link_ctrl: Option<u16>,
}

/// What [`Controller::probe`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Probe {
    /// The firmware that ran.
    pub fw: FwVersion,
    /// The e-fuse.
    pub efuse: EfuseInfo,
    /// The hardware feature report (`None` where the chip has none).
    pub hw_cap: Option<HwCap>,
}

/// An H2C the caller may wait on: what answers it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct C2hWait {
    /// The C2H id.
    pub id: u8,
    /// A sequence number the answer must carry in its first payload
    /// byte's high nibble (`C2H_BT_MP_INFO`), if any.
    pub seq: Option<u8>,
}

/// The firmware state Linux dumps (`rtw_fw_dump_dbg_info()`'s H2C/C2H rows).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwDump {
    /// `REG_MCUFW_CTRL`.
    pub mcufw_ctrl: u32,
    /// `REG_HMETFR`.
    pub hmetfr: u32,
    /// `REG_FWIMR`.
    pub fwimr: u32,
    /// `REG_FWISR`.
    pub fwisr: u32,
    /// `REG_CPWM`.
    pub cpwm: u32,
    /// `REG_FW_DBG6`.
    pub dbg6: u32,
    /// `REG_FW_DBG7`.
    pub dbg7: u32,
}

impl core::fmt::Display for FwDump {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "MCUFW_CTRL={:#x} HMETFR={:#x} FWIMR={:#x} FWISR={:#x} CPWM={:#x} DBG6={:#x} DBG7={:#x}",
            self.mcufw_ctrl, self.hmetfr, self.fwimr, self.fwisr, self.cpwm, self.dbg6, self.dbg7
        )
    }
}

/// The ring order of `rtw_pci_reset_buf_desc()`.
const SETUP_ORDER: [RingId; 9] = [
    RingId::Tx(TxQueue::Bcn),
    RingId::Tx(TxQueue::H2c),
    RingId::Tx(TxQueue::Bk),
    RingId::Tx(TxQueue::Be),
    RingId::Tx(TxQueue::Vo),
    RingId::Tx(TxQueue::Vi),
    RingId::Tx(TxQueue::Mgmt),
    RingId::Tx(TxQueue::Hi0),
    RingId::Rx,
];

/// The driver half of one rtw88 PCIe function.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    cut: u8,
    rf_2t2r: bool,
    state: State,
    h2c_box: u8,
    h2c_seq: u16,
    fifo: Option<FifoLayout>,
    rsvd_boundary: u16,
    fw: Option<FwImage>,
    detected: Detected,
    link_usage: u8,
    deep_ps: bool,
    rings: [Option<RingPlan>; 9],
}

impl<M: Mmio> Controller<M> {
    /// Attach: `rtw_chip_parameter_setup()` reads `REG_SYS_CFG1` (cut, RF
    /// paths); nothing is written.
    pub fn new(regs: M, cfg: Config) -> Result<Self, Error> {
        let v = regs.read(regs::SYS_CFG1);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(Self {
            cut: ((v >> BIT_SHIFT_CHIP_VER) & BIT_MASK_CHIP_VER) as u8,
            rf_2t2r: v & BIT_RF_TYPE_ID != 0,
            regs,
            fifo: fifo::for_chip(cfg.chip),
            cfg,
            state: State::New,
            h2c_box: 0,
            h2c_seq: 0,
            rsvd_boundary: 0,
            fw: None,
            detected: Detected::default(),
            link_usage: 1,
            deep_ps: false,
            rings: [None; 9],
        })
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The chip row.
    #[must_use]
    pub const fn chip(&self) -> &'static ChipInfo {
        self.cfg.chip
    }
    /// `hal.cut_version`.
    #[must_use]
    pub const fn cut(&self) -> u8 {
        self.cut
    }
    /// `hal.rf_path_num`: 2 on 2T2R parts, else 1.
    #[must_use]
    pub const fn rf_paths(&self) -> u8 {
        if self.rf_2t2r { 2 } else { 1 }
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The running firmware's version.
    #[must_use]
    pub fn firmware(&self) -> Option<FwVersion> {
        self.fw.map(|f| f.version)
    }
    /// Does the running firmware have `feature` (`rtw_fw_feature_check()`)?
    #[must_use]
    pub fn fw_has(&self, feature: u32) -> bool {
        self.fw.is_some_and(|f| f.has(feature))
    }
    /// What the driver learned at run time.
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The TX FIFO layout (`None` if the chip row cannot have one).
    #[must_use]
    pub const fn fifo(&self) -> Option<FifoLayout> {
        self.fifo
    }
    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The next H2C packet sequence number.
    #[must_use]
    pub const fn h2c_seq(&self) -> u16 {
        self.h2c_seq
    }

    /// The interrupt context's handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(self.regs.clone(), self.cfg.masks, self.cfg.chip.is_3081())
    }

    fn irq_ref(&self) -> IrqHandle<&M> {
        IrqHandle::new(&self.regs, self.cfg.masks, self.cfg.chip.is_3081())
    }

    fn env<'a, H: ?Sized>(&'a self, hal: &'a H) -> Env<'a, H, M> {
        Env {
            hal,
            regs: &self.regs,
            t: &self.cfg.timeouts,
            chip: self.cfg.chip,
            cut: self.cut,
        }
    }

    fn fail<H: Diag + ?Sized, T>(&mut self, hal: &H, r: Result<T, Error>) -> Result<T, Error> {
        if r.is_err() {
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        r
    }

    fn require(&self, ok: &[State]) -> Result<(), Error> {
        if ok.contains(&self.state) {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }

    // ------------------------------------------------------------------
    // Rings
    // ------------------------------------------------------------------

    /// `rtw_pci_setup()` (`rtw_hci_setup()`): program every ring in
    /// `rings` (remembered for later resets), clear all indexes
    /// (`TXBD_RWPTR_CLR`, and the H2C queue's on 3081 parts), and reset the
    /// DMA interface and RX tag (`rtw_pci_dma_reset()`). The rings must be
    /// idle (fresh, or [`reset`](TxRing::reset)), since their host indexes
    /// go back to 0.
    pub fn setup<B: Barrier + ?Sized>(&mut self, b: &B, rings: &[RingPlan]) {
        for p in rings {
            if let Some(i) = SETUP_ORDER.iter().position(|r| *r == p.ring) {
                self.rings[i] = Some(*p);
            }
        }
        self.hci_setup(b);
    }

    /// `rtw_pci_reset_buf_desc()` over the remembered rings.
    fn reprogram<B: Barrier + ?Sized>(&self, b: &B) {
        // The rings' descriptors (zeroed, or RX buffers described) are
        // published by the ring registers below: Linux's writel() orders them.
        b.fence(Fence::DmaWrite);
        let r = &self.regs;
        let at = regs::PCI_CTRL.offset + 3;
        r.write8(at, r.read8(at) | 0xf7);
        let is_3081 = self.cfg.chip.is_3081();
        for p in self.rings.iter().flatten() {
            let addr = p.addr.0 as u32;
            match p.ring {
                RingId::Tx(TxQueue::Bcn) => r.write32(TxQueue::Bcn.desa(), addr),
                RingId::Tx(TxQueue::H2c) if !is_3081 => {}
                RingId::Tx(q) => {
                    if let Some(num) = q.num() {
                        r.write16(num, p.len & TRX_BD_IDX_MASK as u16);
                    }
                    r.write32(q.desa(), addr);
                }
                RingId::Rx => {
                    r.write(regs::RXBD_NUM_MPDUQ, p.len & TRX_BD_IDX_MASK as u16);
                    r.write(regs::RXBD_DESA_MPDUQ, addr);
                }
            }
        }
        // reset read/write point
        r.write(regs::TXBD_RWPTR_CLR, 0xffff_ffff);
        // reset H2C Queue index in a single write
        if is_3081 {
            let v = r.read(regs::H2CQ_CSR) | BIT_CLR_H2CQ_HOST_IDX | BIT_CLR_H2CQ_HW_IDX;
            r.write(regs::H2CQ_CSR, v);
        }
    }

    /// `rtw_pci_setup()`: the rings reprogrammed, then `rtw_pci_dma_reset()`:
    /// reset the DMA interface and the RX tag.
    fn hci_setup<B: Barrier + ?Sized>(&self, b: &B) {
        self.reprogram(b);
        let r = &self.regs;
        let v = r.read(regs::PCI_CTRL) | BIT_RST_TRXDMA_INTF | BIT_RX_TAG_EN;
        r.write(regs::PCI_CTRL, v);
    }

    // ------------------------------------------------------------------
    // Probe: e-fuse, PCIe PHY
    // ------------------------------------------------------------------

    /// `rtw_chip_efuse_info_setup()`: program `rings` (`rtw_hci_setup()`),
    /// power on, ask for the hardware feature report, download `file`, read
    /// the physical e-fuse into `phy` and replay it into `log` (each at
    /// least the chip's `phy_efuse_size`/`log_efuse_size`), read the report,
    /// power off.
    /// Linux does this once at probe, before the PCIe PHY setup.
    pub async fn probe<H, D>(
        &mut self,
        hal: &H,
        rings: &[RingPlan],
        rsvd: &mut RsvdPage<D>,
        file: &[u8],
        phy: &mut [u8],
        log: &mut [u8],
    ) -> Result<Probe, Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let chip = self.cfg.chip;
        let (ps, ls) = (
            usize::from(chip.phy_efuse_size),
            usize::from(chip.log_efuse_size),
        );
        if phy.len() < ps || log.len() < ls {
            return Err(EfuseError::Buffer.into());
        }
        // linux: rtw_chip_efuse_enable()
        self.setup(hal, rings);
        self.power_on(hal).await?;
        self.regs
            .write8(regs::C2HEVT.offset, h2c::c2h::HW_FEATURE_DUMP);
        let r = async {
            let fw = self.download_firmware(hal, rsvd, file).await?;
            let env = self.env(hal);
            env.dump_efuse(&mut phy[..ps]).await?;
            log[..ls].fill(0xff);
            efuse::logical_map(
                &phy[..ps],
                ps - usize::from(chip.ptct_efuse_size),
                &mut log[..ls],
            )?;
            let info = EfuseInfo::parse(&chip.efuse, &log[..ls]).ok_or(EfuseError::Buffer)?;
            let hw_cap = self.read_hw_feature()?;
            Ok(Probe {
                fw,
                efuse: info,
                hw_cap,
            })
        }
        .await;
        // linux: rtw_chip_efuse_disable(): rtw_hci_stop() + rtw_mac_power_off()
        let off = self.stop(hal).await;
        let p = self.fail(hal, r)?;
        off?;
        self.detected.efuse = Some(p.efuse);
        self.detected.hw_cap = p.hw_cap;
        Ok(p)
    }

    /// `rtw_dump_hw_feature()`: the report the firmware left in
    /// `REG_C2HEVT` (cleared after reading); `None` on chips without one.
    fn read_hw_feature(&self) -> Result<Option<HwCap>, Error> {
        if !self.cfg.chip.hw_feature_report {
            return Ok(None);
        }
        let r = &self.regs;
        let base = regs::C2HEVT.offset;
        let id = r.read8(base);
        if id != h2c::c2h::HW_FEATURE_REPORT {
            if r.read(regs::SYS_CFG1) == u32::MAX {
                return Err(Error::Gone);
            }
            return Err(Fault::HwFeature(id).into());
        }
        let mut rep = [0u8; HW_FEATURE_LEN];
        for (i, b) in rep.iter_mut().enumerate() {
            *b = r.read8(base + 2 + i);
        }
        r.write8(base, 0);
        Ok(Some(HwCap::decode(&rep, self.rf_paths())))
    }

    /// `rtw_pci_phy_cfg()`: the chip's PCIe PHY parameters for this cut,
    /// CLKREQ (`rtw_pci_link_cfg()`: when configuration space has it on
    /// and ASPM is not disabled), RTL8821CE's completion-timeout disable,
    /// RTL8822CE's RFE-5 tweak. Run after [`probe`](Self::probe) (it reads
    /// the RFE option) and before [`bring_up`](Self::bring_up).
    pub async fn init_pci<H, C>(&mut self, hal: &H, pci: &C) -> Result<(), Error>
    where
        H: Sleep + Diag + ?Sized,
        C: PciConfig + ?Sized,
    {
        let chip = self.cfg.chip;
        let env = self.env(hal);
        env.phy_params().await?;
        // linux: rtw_pci_link_cfg()
        if chip.pcie_clkdly_zero {
            let r = env.dbi_write8(RTK_PCIE_CLKDLY_CTRL, 0).await;
            tolerate(hal, Wait::Dbi, r)?;
        }
        let cap = hw::pci::pcie::ExpCap::find(pci);
        let lnk = cap.map(|c| c.read16(pci, hw::pci::pcie::PCI_EXP_LNKCTL));
        if let Some(l) = lnk {
            if l & (1 << 8) != 0 && !self.cfg.quirks.contains(Quirks::NO_ASPM) {
                env.dbi_update(RTK_PCIE_LINK_CFG, BIT_CLKREQ_SW_EN, true)
                    .await?;
            }
        } else {
            log!(hal, Error, "failed to read PCI cap");
        }
        if chip.pcie_comp_timeout_dis
            && let Some(c) = cap
        {
            let v = c.read16(pci, hw::pci::pcie::PCI_EXP_DEVCTL2);
            c.write16(
                pci,
                hw::pci::pcie::PCI_EXP_DEVCTL2,
                v | PCI_EXP_DEVCTL2_COMP_TMOUT_DIS,
            );
        }
        if let (Some(rfe), Some(e)) = (chip.cf_l_rfe, self.detected.efuse)
            && e.rfe_option == rfe
        {
            env.mask32(regs::ANAPARSW_MAC_0.offset, BIT_CF_L_V2, 1);
        }
        self.detected.link_ctrl = lnk;
        Ok(())
    }

    /// `rtw_pci_link_ps()`: enter (or leave) ASPM L1 when the link has it
    /// on, counting users as Linux does (the first `leave` and the last
    /// `enter` touch the device).
    pub async fn link_ps<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        enter: bool,
    ) -> Result<(), Error> {
        let l1 = self.detected.link_ctrl.is_some_and(|l| l & 0x2 != 0);
        if !l1 || self.cfg.quirks.contains(Quirks::NO_ASPM) {
            return Ok(());
        }
        let touch = if enter {
            if self.link_usage == 0 {
                false
            } else {
                self.link_usage -= 1;
                self.link_usage == 0
            }
        } else {
            self.link_usage = self.link_usage.saturating_add(1);
            self.link_usage == 1
        };
        if touch {
            self.env(hal)
                .dbi_update(RTK_PCIE_LINK_CFG, BIT_L1_SW_EN, enter)
                .await?;
        }
        Ok(())
    }

    /// `rtw_pci_suspend()`/`rtw_pci_resume()`: RTL8822CE boards with RFE
    /// option 6 hold CLKREQ# low across suspend.
    pub async fn suspend_pad<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        suspend: bool,
    ) -> Result<(), Error> {
        if let (Some(rfe), Some(e)) = (self.cfg.chip.clkreq_pad_low_rfe, self.detected.efuse)
            && e.rfe_option == rfe
        {
            // linux: rtw_pci_clkreq_pad_low(enable): enable clears CLKREQ_N_PAD
            self.env(hal)
                .dbi_update(RTK_PCIE_LINK_CFG, BIT_CLKREQ_N_PAD, !suspend)
                .await?;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Power
    // ------------------------------------------------------------------

    /// `rtw_mac_power_on()`: pre-system configuration, the power-on
    /// sequence (after a power-off if the MAC was already on), and the
    /// system configuration the download needs.
    pub async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let env = self.env(hal);
        let r = async {
            let mut sw = Switch::Already;
            for attempt in 0..self.cfg.retries.power_on.max(1) {
                env.pre_system_cfg();
                sw = env.power_switch(true).await?;
                if sw == Switch::Done {
                    break;
                }
                if attempt + 1 < self.cfg.retries.power_on {
                    // linux: rtw_mac_power_on() ignores the power-off between attempts
                    let off = env.power_switch(false).await.map(drop);
                    tolerate(hal, Wait::PowerOff, off)?;
                }
            }
            if sw == Switch::Already {
                return Err(Invalid::State.into());
            }
            env.init_system_cfg(self.cfg.timeouts.cr_settle).await;
            Ok(())
        }
        .await;
        if let Err(ref e) = r {
            log!(hal, Error, "mac power on failed: {e}");
        } else {
            lifecycle::enter(hal, &mut self.state, State::PoweredOn);
        }
        self.fail(hal, r)
    }

    /// `rtw_power_off()`'s transport half: interrupts off
    /// (`rtw_pci_stop()`), the rings reprogrammed empty
    /// (`rtw_pci_dma_release()`: the caller resets its ring values too),
    /// then the power-off sequence (`rtw_mac_power_off()`, whose
    /// "already off" Linux ignores).
    pub async fn stop<H: Sleep + Diag + Barrier + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.irq_ref().disable();
        self.reprogram(hal);
        self.deep_ps = false;
        let r = self.env(hal).power_switch(false).await.map(drop);
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Stopped);
        }
        self.fail(hal, r)
    }

    // ------------------------------------------------------------------
    // Firmware
    // ------------------------------------------------------------------

    /// `rtw_download_firmware()`: parse `file` for this chip's CPU and
    /// download it (3081: reserved page + DDMA through `rsvd`; 8051: the
    /// register window), validate, reprogram the rings
    /// (`rtw_hci_setup()`), and restart the H2C counters. RTL8821CE then
    /// re-enables its BT device. Returns the version.
    pub async fn download_firmware<H, D>(
        &mut self,
        hal: &H,
        rsvd: &mut RsvdPage<D>,
        file: &[u8],
    ) -> Result<FwVersion, Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        self.require(&[State::PoweredOn])?;
        let img = FwImage::parse(file, self.cfg.chip.wcpu)?;
        let r = if self.cfg.chip.is_3081() {
            self.download_3081(hal, rsvd, file, &img).await
        } else {
            self.download_legacy(hal, file, &img).await
        };
        let r = self.fail(hal, r);
        if let Err(ref e) = r {
            log!(hal, Error, "failed to download firmware: {e}");
            return Err(*e);
        }
        // linux: reset desc and index
        self.hci_setup(hal);
        self.h2c_box = 0;
        self.h2c_seq = 0;
        self.fw = Some(img);
        lifecycle::enter(hal, &mut self.state, State::FwReady);
        log!(
            hal,
            Info,
            "Firmware version {}, H2C version {}",
            img.version,
            img.version.h2c_version
        );
        if self.cfg.chip.recover_bt_device {
            // linux: rtw_fw_set_recover_bt_device() through the mailbox
            self.h2c_command(hal, &h2c::recover_bt_device()).await?;
        }
        Ok(img.version)
    }

    /// `__rtw_download_firmware()`.
    async fn download_3081<H, D>(
        &mut self,
        hal: &H,
        rsvd: &mut RsvdPage<D>,
        file: &[u8],
        img: &FwImage,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        let env = self.env(hal);
        let lte = if self.cfg.chip.ltecoex {
            Some(env.ltecoex_read(0x38).await?)
        } else {
            None
        };
        env.wlan_cpu_enable(false);
        let bckp = env.dlfw_backup();
        env.dlfw_reset_platform();
        let r = async {
            env.dlfw_start(rsvd, file, img, false).await?;
            env.dlfw_restore(&bckp);
            env.dlfw_end_flow();
            env.wlan_cpu_enable(true);
            if let Some(v) = lte {
                env.ltecoex_write(0x38, v).await?;
            }
            env.dlfw_validate().await
        }
        .await;
        if let Err(ref e) = r
            && *e != Error::Gone
        {
            // linux: dlfw_fail: Disable FWDL_EN
            env.dlfw_fail();
        }
        r
    }

    /// `__rtw_download_firmware_legacy()`.
    async fn download_legacy<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        file: &[u8],
        img: &FwImage,
    ) -> Result<(), Error> {
        let env = self.env(hal);
        env.legacy_dl_enable().await?;
        let (o, l) = img.code();
        let r = env
            .legacy_download(&file[o as usize..(o + l) as usize])
            .await;
        // linux: en_download_firmware_legacy(false), whatever happened
        env.clr8(regs::MCUFW_CTRL.offset, BIT_MCUFWDL_EN as u8);
        r?;
        env.legacy_validate().await
    }

    /// `rtw_fw_write_data_rsvd_page()`: `payload` into the reserved page at
    /// `pg_addr` through the beacon queue (beacons, the driver's reserved
    /// packets). `band_2g` picks the 2 GHz descriptor rates.
    pub async fn write_rsvd_page<H, D>(
        &mut self,
        hal: &H,
        rsvd: &mut RsvdPage<D>,
        pg_addr: u16,
        payload: &[u8],
        band_2g: bool,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
    {
        self.require(&[State::FwReady, State::Configured, State::Running])?;
        self.env(hal)
            .write_rsvd_page(rsvd, pg_addr, payload, self.rsvd_boundary, band_2g)
            .await
    }

    // ------------------------------------------------------------------
    // MAC init, start
    // ------------------------------------------------------------------

    /// `rtw_init_trx_cfg()`: the queue-to-priority mapping and MAC enables
    /// (`txdma_queue_mapping()`), the TX FIFO pages and boundaries with
    /// the link-list self-init (`priority_queue_cfg()`), and the H2C queue
    /// (`init_h2c()`, 3081). The chip's own protocol registers
    /// (`chip->ops->mac_init`) are the MAC's and come after this, before
    /// [`init_drv_info`](Self::init_drv_info).
    pub async fn init_trx<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.require(&[State::FwReady])?;
        let Some(l) = self.fifo else {
            log!(hal, Error, "wrong rsvd driver address");
            return self.fail(hal, Err(Fault::FifoLayout.into()));
        };
        let env = self.env(hal);
        let r = async {
            env.txdma_queue_mapping();
            env.priority_queue_cfg(&l).await?;
            if self.cfg.chip.is_3081() {
                env.init_h2c(&l)?;
            }
            Ok(())
        }
        .await;
        if r.is_ok() {
            self.rsvd_boundary = l.rsvd_boundary;
        }
        self.fail(hal, r)
    }

    /// `rtw_drv_info_cfg()` + `rtw_hci_interface_cfg()`: PHY status in front
    /// of every frame, and RTL8822C's AUX clock.
    pub fn init_drv_info<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.require(&[State::FwReady])?;
        self.env(hal).drv_info_cfg();
        lifecycle::enter(hal, &mut self.state, State::Configured);
        Ok(())
    }

    /// `rtw_pci_start()` (`rtw_hci_start()`): interrupts on.
    pub fn start<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.require(&[State::Configured])?;
        self.irq_ref().enable(false);
        lifecycle::enter(hal, &mut self.state, State::Running);
        Ok(())
    }

    /// `rtw_power_on()` as far as the transport goes: program the rings,
    /// power on, download, the transport half of `rtw_mac_init()`, start,
    /// then (3081) the general-info and PHY-DM-info H2C packets through
    /// `h2cq`. The chip's BB/RF tables (`phy_set_param`), its MAC protocol
    /// init and coex are the 802.11 MAC's.
    #[allow(clippy::too_many_arguments)]
    pub async fn bring_up<H, D, QD, QM>(
        &mut self,
        hal: &H,
        rings: &[RingPlan],
        rsvd: &mut RsvdPage<D>,
        h2cq: &mut TxRing<QD, QM>,
        file: &[u8],
    ) -> Result<FwVersion, Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        QD: DmaBuffer,
        QM: Mmio,
    {
        self.setup(hal, rings);
        self.power_on(hal).await?;
        let r = async {
            let v = self.download_firmware(hal, rsvd, file).await?;
            self.init_trx(hal).await?;
            self.init_drv_info(hal)?;
            self.start(hal)?;
            Ok(v)
        }
        .await;
        let v = match r {
            Ok(v) => v,
            Err(e) => {
                // linux: rtw_power_on()'s err_off: rtw_mac_power_off()
                if e != Error::Gone {
                    let off = self.env(hal).power_switch(false).await.map(drop);
                    tolerate(hal, Wait::PowerOff, off)?;
                }
                return Err(e);
            }
        };
        if self.cfg.chip.is_3081() {
            self.send_general_info(hal, h2cq)?;
            self.send_phydm_info(hal, h2cq)?;
        }
        Ok(v)
    }

    /// `rtw_fw_send_general_info()` (3081).
    pub fn send_general_info<B, QD, QM>(
        &mut self,
        b: &B,
        h2cq: &mut TxRing<QD, QM>,
    ) -> Result<u16, Error>
    where
        B: Barrier + ?Sized,
        QD: DmaBuffer,
        QM: Mmio,
    {
        let tb = self.fifo.map_or(0, |l| l.fw_tx_boundary());
        self.submit_h2c_packet(b, h2cq, h2c::pkt::GENERAL_INFO, &h2c::general_info(tb))
    }

    /// `rtw_fw_send_phydm_info()` (3081).
    pub fn send_phydm_info<B, QD, QM>(
        &mut self,
        b: &B,
        h2cq: &mut TxRing<QD, QM>,
    ) -> Result<u16, Error>
    where
        B: Barrier + ?Sized,
        QD: DmaBuffer,
        QM: Mmio,
    {
        let rfe = self.detected.efuse.map_or(0, |e| e.rfe_option);
        let (rf, ant) = if self.rf_2t2r {
            (fw_rf::T2R2, 0x3)
        } else {
            (fw_rf::T1R1, 0x1)
        };
        // linux: RX_ANT_STATUS gets antenna_tx and TX_ANT_STATUS antenna_rx (equal here)
        let p = h2c::phydm_info(rfe, rf, self.cut, ant, ant);
        self.submit_h2c_packet(b, h2cq, h2c::pkt::PHYDM_INFO, &p)
    }

    // ------------------------------------------------------------------
    // H2C / C2H
    // ------------------------------------------------------------------

    /// One try of `rtw_fw_send_h2c_command()` without the wait: if the
    /// next mailbox is free (`HMETFR`), write the command (extension word
    /// first) and move to the next mailbox. `Ok(false)`: still busy.
    pub fn try_h2c_command(&mut self, cmd: &[u8; H2C_CMD_SIZE]) -> Result<bool, Error> {
        self.require(&[State::FwReady, State::Configured, State::Running])?;
        let st = self.regs.read8(regs::HMETFR.offset);
        if st == 0xff && self.regs.read(regs::SYS_CFG1) == u32::MAX {
            return Err(Error::Gone);
        }
        if (st >> self.h2c_box) & 1 != 0 {
            return Ok(false);
        }
        self.write_box(*cmd);
        Ok(true)
    }

    fn write_box(&mut self, cmd: [u8; H2C_CMD_SIZE]) {
        let (msg, ext) = command_words(&cmd);
        self.regs.write(regs::hmebox_ex(self.h2c_box), ext);
        self.regs.write(regs::hmebox(self.h2c_box), msg);
        self.h2c_box = (self.h2c_box + 1) % H2C_BOXES;
    }

    /// `rtw_fw_send_h2c_command()`: wait (bounded) for the next mailbox to
    /// be free, then write the command. Linux logs and drops the command
    /// when the wait times out; here that is the error.
    pub async fn h2c_command<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        cmd: &[u8; H2C_CMD_SIZE],
    ) -> Result<(), Error> {
        self.require(&[State::FwReady, State::Configured, State::Running])?;
        let b = self.h2c_box;
        let r = wait::field(
            hal,
            Wait::H2cBox(b),
            &self.regs,
            hw::Reg::<u8>::new(regs::HMETFR.offset),
            hw::bits::Field::new(u32::from(b), 1),
            0,
            self.cfg.timeouts.h2c_box,
        )
        .await;
        if let Err(e) = r {
            if !matches!(e, hw::Waited::Gone { .. }) {
                log!(hal, Error, "failed to send h2c command");
                let d = self.fw_dump();
                log!(hal, Debug, "{d}");
            }
            return Err(e.into());
        }
        self.write_box(*cmd);
        Ok(())
    }

    /// `rtw_fw_send_h2c_packet()` (3081): the 32-byte packet with this
    /// controller's sequence number onto `h2cq`, and its doorbell. A full
    /// queue is reaped first (Linux would fail with `-ENOSPC`). Returns the
    /// sequence number used.
    pub fn submit_h2c_packet<B, QD, QM>(
        &mut self,
        b: &B,
        h2cq: &mut TxRing<QD, QM>,
        sub_cmd: u16,
        payload: &[u8],
    ) -> Result<u16, Error>
    where
        B: Barrier + ?Sized,
        QD: DmaBuffer,
        QM: Mmio,
    {
        self.require(&[State::FwReady, State::Configured, State::Running])?;
        if !self.cfg.chip.is_3081() {
            return Err(Unsupported::Sequence {
                chip: self.cfg.chip.name,
                what: "the H2C queue",
            }
            .into());
        }
        if h2cq.queue() != TxQueue::H2c {
            return Err(Invalid::Queue(h2cq.queue() as u8).into());
        }
        let seq = self.h2c_seq;
        let pkt = h2c::packet(sub_cmd, seq, payload).ok_or(Invalid::H2cTooLong(payload.len()))?;
        if h2cq.avail() == 0 {
            h2cq.reclaim()?;
        }
        h2cq.submit_inline(&TxDesc::h2c(pkt.len() as u16), &pkt)?;
        h2cq.kick(b);
        self.h2c_seq = seq.wrapping_add(1);
        Ok(seq)
    }

    /// An H2C command and the C2H that answers it (`rtw_coex_info_request()`'s
    /// shape): send `cmd` through the mailbox, then poll `rxq` under
    /// [`Timeouts::c2h`] until a C2H matching `want` arrives; its packet goes
    /// to `answer`, every other packet seen meanwhile to `deliver` (each
    /// read before it is released).
    pub async fn h2c_query<H, RD, RM, A, F>(
        &mut self,
        hal: &H,
        cmd: &[u8; H2C_CMD_SIZE],
        rxq: &mut RxRing<RD, RM>,
        want: C2hWait,
        mut answer: A,
        mut deliver: F,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        RD: DmaBuffer,
        RM: Mmio,
        A: FnMut(&RxRing<RD, RM>, &RxBuf, C2h),
        F: FnMut(&RxRing<RD, RM>, &RxBuf),
    {
        self.h2c_command(hal, cmd).await?;
        let r = wait::until(
            hal,
            Wait::C2h(want.id),
            self.cfg.timeouts.c2h,
            || match poll_c2h(hal, rxq, want, &mut answer, &mut deliver) {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            },
        )
        .await;
        match r {
            Ok(r) => r,
            Err(e) => {
                log!(hal, Error, "coex request time out");
                Err(e.into())
            }
        }
    }

    // ------------------------------------------------------------------
    // Interrupt follow-up, recovery, power save
    // ------------------------------------------------------------------

    /// `rtw_fw_c2h_cmd_isr()` after an [`Irq::c2h_cmd`](crate::irq::Irq::c2h_cmd):
    /// a firmware crash (`REG_MCU_TST_CFG == VAL_FW_TRIGGER`) is cleared,
    /// logged with the firmware state, and escalated per
    /// [`Recovery::fw_crash`]; anything else is "unhandled".
    pub fn on_c2h_cmd<H: Diag + ?Sized>(&mut self, hal: &H) -> Result<Escalation, Error> {
        let v = self.regs.read(regs::MCU_TST_CFG);
        if v == 0xff && self.regs.read(regs::SYS_CFG1) == u32::MAX {
            return Err(Error::Gone);
        }
        if v != VAL_FW_TRIGGER {
            log!(hal, Warn, "unhandled firmware c2h interrupt");
            return Ok(Escalation::None);
        }
        let d = self.fw_dump();
        log!(hal, Error, "firmware crash, start reset and recover: {d}");
        // linux: __fw_recovery_work(): rtw_write8(rtwdev, REG_MCU_TST_CFG, 0)
        self.regs.write(regs::MCU_TST_CFG, 0);
        lifecycle::enter(hal, &mut self.state, State::Failed);
        Ok(self.cfg.recovery.fw_crash)
    }

    /// `rtw_pci_io_slot_reset()`: after a PCIe error the slot was reset;
    /// Linux recovers the firmware as after a crash (`rtw_fw_recovery()`),
    /// so this escalates per [`Recovery::fw_crash`].
    pub fn on_slot_reset<H: Diag + ?Sized>(&mut self, hal: &H) -> Escalation {
        log!(hal, Warn, "PCIe slot reset, recovering the firmware");
        lifecycle::enter(hal, &mut self.state, State::Failed);
        self.cfg.recovery.fw_crash
    }

    /// The firmware state Linux dumps on an H2C or crash failure.
    pub fn fw_dump(&self) -> FwDump {
        let r = &self.regs;
        FwDump {
            mcufw_ctrl: r.read(regs::MCUFW_CTRL),
            hmetfr: r.read(regs::HMETFR),
            fwimr: r.read(regs::FWIMR),
            fwisr: r.read(regs::FWISR),
            cpwm: r.read(regs::CPWM),
            dbg6: r.read(regs::FW_DBG6),
            dbg7: r.read(regs::FW_DBG7),
        }
    }

    /// `rtw_update_lps_deep_mode()`: PG if the chip and firmware both have
    /// it, else LCLK likewise, else none (or none when disabled by quirk).
    #[must_use]
    pub fn deep_mode(&self) -> DeepMode {
        let c = self.cfg.chip.lps_deep_mode;
        if self.cfg.quirks.contains(Quirks::NO_LPS_DEEP) || c == 0 {
            DeepMode::None
        } else if c & 2 != 0 && self.fw_has(FW_FEATURE_PG) {
            DeepMode::Pg
        } else if c & 1 != 0 && self.fw_has(FW_FEATURE_LCLK) {
            DeepMode::Lclk
        } else {
            DeepMode::None
        }
    }

    /// Does the firmware wake for TX itself (`FW_FEATURE_TX_WAKE`)? If not,
    /// the caller leaves deep power save ([`deep_ps`](Self::deep_ps)) before
    /// every TX doorbell, as `rtw_pci_tx_kick_off_queue()` does.
    #[must_use]
    pub fn tx_wakes(&self) -> bool {
        self.fw_has(FW_FEATURE_TX_WAKE)
    }

    /// Is the controller in LPS deep (`RTW_FLAG_LEISURE_PS_DEEP`)?
    #[must_use]
    pub const fn in_deep_ps(&self) -> bool {
        self.deep_ps
    }

    /// `rtw_power_mode_change()`: request a power mode through RPWM
    /// (toggle bit, `LCLK`/`PG` when entering, `ACK`, `TX_WAKE` if the
    /// firmware has it) and wait for CPWM's toggle. A missing
    /// acknowledgement is logged with the firmware state and escalates
    /// per [`Recovery::lps_ack`] (Linux: carry on).
    pub async fn power_mode<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        enter: bool,
    ) -> Result<Escalation, Error> {
        let r = &self.regs;
        let req0 = r.read(regs::PCIE_HRPWM);
        let confirm = r.read(regs::PCIE_HCPWM);
        // toggle to request power mode, others remain 0
        let mut req = req0 ^ (req0 | BIT_RPWM_TOGGLE);
        if enter {
            req |= POWER_MODE_LCLK;
            if self.deep_mode() == DeepMode::Pg {
                req |= POWER_MODE_PG;
            }
        }
        req |= POWER_MODE_ACK;
        if self.tx_wakes() {
            req |= POWER_TX_WAKE;
        }
        r.write(regs::PCIE_HRPWM, req);
        let w = wait::until(hal, Wait::Cpwm, self.cfg.timeouts.cpwm, || {
            let p = r.read(regs::PCIE_HCPWM);
            if p == 0xff && r.read(regs::SYS_CFG1) == u32::MAX {
                return Some(Err(Error::Gone));
            }
            ((p ^ confirm) & BIT_RPWM_TOGGLE != 0).then_some(Ok(()))
        })
        .await;
        match w {
            Ok(Ok(())) => Ok(Escalation::None),
            Ok(Err(e)) => Err(e),
            Err(_) => {
                let d = self.fw_dump();
                log!(
                    hal,
                    Warn,
                    "firmware failed to ack driver for {} Deep Power mode: {d}",
                    if enter { "entering" } else { "leaving" }
                );
                Ok(self.cfg.recovery.lps_ack)
            }
        }
    }

    /// `rtw_pci_deep_ps()`: enter LPS deep when not in it and the TX path
    /// is idle (`tx_idle`: no data queue has a frame in flight) or the
    /// firmware wakes for TX; leave it when in it. Returns the escalation
    /// of the power-mode change (`None` when nothing changed).
    pub async fn deep_ps<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        enter: bool,
        tx_idle: bool,
    ) -> Result<Escalation, Error> {
        if enter && !self.deep_ps {
            if !self.tx_wakes() && !tx_idle {
                log!(
                    hal,
                    Debug,
                    "TX path not empty, cannot enter deep power save state"
                );
                return Ok(Escalation::None);
            }
            self.deep_ps = true;
            return self.power_mode(hal, true).await;
        }
        if !enter && self.deep_ps {
            self.deep_ps = false;
            return self.power_mode(hal, false).await;
        }
        Ok(Escalation::None)
    }

    /// `__pci_flush_queue()`: wait (Linux: 30 µs) for `ring`'s device index
    /// to reach its host index. Linux only logs a timeout; so may the caller.
    pub async fn flush_tx<H, D, RM>(&self, hal: &H, ring: &TxRing<D, RM>) -> Result<(), Error>
    where
        H: Sleep + Diag + ?Sized,
        D: DmaBuffer,
        RM: Mmio,
    {
        if !ring.queue().flushable() {
            return Ok(());
        }
        wait::until(
            hal,
            Wait::TxFlush(ring.queue() as u8),
            self.cfg.timeouts.tx_flush,
            || match ring.drained() {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }

    /// `rtw_mac_flush_prio_queues()`: wait for each priority queue in
    /// `mask` (bit = [`DmaMapping`](crate::chip::DmaMapping)) to hand back
    /// all its pages.
    pub async fn flush_prio_queues<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        mask: u8,
    ) -> Result<(), Error> {
        let env = self.env(hal);
        for q in 0..4u8 {
            if mask & (1 << q) != 0 {
                env.flush_prio_queue(q).await?;
            }
        }
        Ok(())
    }
}

/// One look at the RX ring for the C2H `want`; everything else to `deliver`.
fn poll_c2h<B, RD, RM, A, F>(
    b: &B,
    rxq: &mut RxRing<RD, RM>,
    want: C2hWait,
    answer: &mut A,
    deliver: &mut F,
) -> Result<bool, Error>
where
    B: Barrier + ?Sized,
    RD: DmaBuffer,
    RM: Mmio,
    A: FnMut(&RxRing<RD, RM>, &RxBuf, C2h),
    F: FnMut(&RxRing<RD, RM>, &RxBuf),
{
    let n = rxq.poll(b, u16::MAX)?;
    let mut found = false;
    while !found {
        let RxNext::Buf(buf) = rxq.next_buf() else {
            break;
        };
        match rxq.c2h(&buf) {
            Some(c) if c.id == want.id && want.seq.is_none_or(|s| seq_matches(rxq, &buf, s)) => {
                answer(rxq, &buf, c);
                found = true;
            }
            _ => deliver(rxq, &buf),
        }
        rxq.release(&buf);
    }
    if n > 0 {
        rxq.publish(b);
    }
    Ok(found)
}

/// `C2H_BT_MP_INFO`'s sequence: the high nibble of the first payload byte.
fn seq_matches<RD: DmaBuffer, RM: Mmio>(rxq: &RxRing<RD, RM>, buf: &RxBuf, seq: u8) -> bool {
    let mut b = [0u8; 3];
    rxq.read(buf, 0, &mut b) == 3 && b[2] >> 4 == seq & 0xf
}
