//! The control path: [`Controller`], [`Config`], [`Timeouts`], [`Retries`],
//! and the lifecycle of Linux `core.c`/`mac.c`/`pci.c`/`fw.c`:
//! `rtw89_mac_pwr_on()`, `rtw89_mac_partial_init()`, `rtw89_fw_download()`,
//! `rtw89_mac_init()`'s PCIe post-init, `rtw89_pci_ops_start()`/`_stop()`,
//! `rtw89_core_stop()`, the H2C command channel (`rtw89_h2c_tx()`,
//! `rtw89_fw_msg_reg()`), and SER (`rtw89_ser_notify()` and the handlers).
//!
//! The controller owns the register handle, the chip row, the lifecycle
//! state, the H2C sequence number and the SER machine. It never owns a
//! ring: methods that program rings take their [`RingPlan`]s, methods that
//! send commands take the [`FwCmdRing`] (and the RXQ [`RxRing`] to see the
//! answer) by `&mut`.

#![allow(clippy::wildcard_imports)] // the register bit names are a table

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::wait::{self, Bound};
use hw::{
    Barrier, Diag, DmaBuffer, Fence, Hal, Instant, Mmio, PciConfig, PciKey, Sleep, lifecycle, log,
};

use crate::chip::{ChipInfo, Generation};
use crate::error::{Error, Fault, Invalid, Unsupported, Wait};
use crate::fwcmd::FwCmdRing;
use crate::irq::{IntrMode, IrqHandle};
use crate::mac::FwDump;
use crate::prog::{Efuse, Env, Facts};
use crate::quirks::{self, Quirks};
use crate::regs::{self, bits::*};
use crate::rx::{RxNext, RxRing};
use crate::ser::{self, Escalation, Plan, Ser, SerAction};
use crate::tx::{Channel, RingPlan};
use crate::wire::fw::{self, FwBin, FwType, FwVersion, HDR_MAX};
use crate::wire::h2c::{
    Ack, H2C_CAT_MAC, H2C_CL_MAC_FWDL, H2C_FUNC_MAC_FWHDR_DL, H2cHdr, RegMsg, ax_forces_rec_ack,
};
use crate::wire::rxdesc::RxType;

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `pwr_cmd_poll()`: `read_poll_timeout(.., 1000, 1000 * PWR_POLL_CNT)`.
    pub pwr_cmd_poll: Bound,
    /// A power function's `read_poll_timeout(.., 1000, 20000)`.
    pub pwr_func_poll: Bound,
    /// `rtw8922a_pwr_on_func()`/`_off_func()`: `read_poll_timeout(.., 1000, 3000000)`.
    pub pwr_func_poll_be: Bound,
    /// `rtw89_mac_reset_pwr_state_be()`: `read_poll_timeout(.., 1000, 2000000)`.
    pub pwr_state_be: Bound,
    /// `rtw89_pci_ser_setting_be()`: `read_poll_timeout_atomic(.., 1, 1000)`.
    pub pcie_ser_clear: Bound,
    /// `rtw89_mac_write_xtal_si_ax()`: `read_poll_timeout(.., 50, 50000)`.
    pub xtal_si: Bound,
    /// `rtw89_pci_check_mdio()`: `read_poll_timeout(.., 10, 2000)`.
    pub mdio: Bound,
    /// `rtw89_pci_rst_bdram_ax()`: `read_poll_timeout_atomic(.., 1, RTW89_PCI_POLL_BDRAM_RST_CNT)`.
    pub bdram_reset: Bound,
    /// `rtw89_pci_poll_{tx,rx}dma_ch_idle_ax()`: `read_poll_timeout(.., 10, 100)`.
    pub dma_idle: Bound,
    /// `rtw89_pci_poll_{tx,rx}dma_ch_idle_be()`: `read_poll_timeout(.., 10, 1000)`.
    pub dma_idle_be: Bound,
    /// `rtw89_pci_rst_bdram_be()`: `read_poll_timeout(.., 50, 500000)`.
    pub bdram_bound: Bound,
    /// `rtw89_pci_poll_io_idle_ax()`: `read_poll_timeout_atomic(.., 10, 1000)`.
    pub io_idle: Bound,
    /// `chk_dle_rdy_ax()`: `read_poll_timeout(.., 1, 2000)`.
    pub dle_ready: Bound,
    /// `rtw89_fwdl_check_path_ready_ax()`: `(1, FWDL_WAIT_CNT)`.
    pub path_ready: Bound,
    /// `rtw89_fwdl_check_path_ready_be()`: `(1, 1000000)`.
    pub path_ready_be: Bound,
    /// `rtw89_fw_check_rdy()`: `(1, FWDL_WAIT_CNT)`.
    pub fw_ready: Bound,
    /// `mdelay(5)` before the final ready check (`__rtw89_fw_download()`).
    pub fwdl_settle: Duration,
    /// Room on the FWCMD ring during a download. Linux checks once and
    /// fails with `-ENOSPC`; this waits within the bound.
    pub fwcmd_room: Bound,
    /// `RTW89_WAIT_FOR_COND_TIMEOUT`: an H2C's done-ack.
    pub h2c_done: Bound,
    /// `rtw89_fw_write_h2c_reg()`: `read_poll_timeout(.., 1000, 5000)`.
    pub h2c_reg: Bound,
    /// `rtw89_fw_read_c2h_reg()`: `(1, RTW89_C2H_TIMEOUT)`.
    pub c2h_reg: Bound,
    /// `rtw89_mac_set_err_status()`: `read_poll_timeout(.., 1000, 100000)`.
    pub halt_h2c: Bound,
    /// `rtw89_mac_get_err_status()`: `read_poll_timeout(.., 1000, 100000)`.
    pub halt_c2h: Bound,
    /// `ser_set_alarm(ser, 1000, ..)`: each SER handshake step.
    pub ser_step: Duration,
    /// `SER_RECFG_TIMEOUT`: the level-2 restart.
    pub ser_l2: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        pwr_cmd_poll: Bound::new(ms(2000), ms(1)),
        pwr_func_poll: Bound::new(ms(20), ms(1)),
        pwr_func_poll_be: Bound::new(s(3), ms(1)),
        pwr_state_be: Bound::new(s(2), ms(1)),
        pcie_ser_clear: Bound::new(ms(1), us(1)),
        xtal_si: Bound::new(ms(50), us(50)),
        mdio: Bound::new(us(2000), us(10)),
        bdram_reset: Bound::new(us(100), us(1)),
        dma_idle: Bound::new(us(100), us(10)),
        dma_idle_be: Bound::new(ms(1), us(10)),
        bdram_bound: Bound::new(ms(500), us(50)),
        io_idle: Bound::new(us(1000), us(10)),
        dle_ready: Bound::new(us(2000), us(1)),
        path_ready: Bound::new(ms(400), us(1)),
        path_ready_be: Bound::new(s(1), us(1)),
        fw_ready: Bound::new(ms(400), us(1)),
        fwdl_settle: ms(5),
        fwcmd_room: Bound::new(ms(100), us(10)),
        h2c_done: Bound::new(ms(100), us(50)),
        h2c_reg: Bound::new(ms(5), ms(1)),
        c2h_reg: Bound::new(s(1), us(1)),
        halt_h2c: Bound::new(ms(100), ms(1)),
        halt_c2h: Bound::new(ms(100), ms(1)),
        ser_step: ms(1000),
        ser_l2: ms(1000),
    };
}

/// Linux's repeat counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `rtw89_fw_download()`: whole-download attempts.
    pub fwdl: u8,
    /// `rtw89_mac_pwr_on()`: power-on attempts (the second after a power-off).
    pub power_on: u8,
    /// `rtw89_pci_sync_skb_for_device_and_validate_rx_info()`: looks at a
    /// tag that does not match before it is a fault.
    pub rx_tag: u16,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        fwdl: 5,
        power_on: 2,
        rx_tag: 1000,
    };
}

/// Who performs SER's register actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Recovery {
    /// [`Controller::ser_handle`] performs the register actions itself
    /// (stop/start DMA, the M0/M2/M4 messages) and hands the caller the
    /// rest, in Linux's order.
    Linux,
    /// Every action goes to the caller, which performs the register ones
    /// with [`Controller::ser_execute`].
    Manual,
}

/// Everything decided before attach.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The function's identity.
    pub key: PciKey,
    /// The chip row.
    pub chip: &'static ChipInfo,
    /// Subsystem- (and caller-) keyed quirks.
    pub quirks: Quirks,
    /// What the caller's e-fuse parser found.
    pub efuse: Efuse,
    /// The WCPU boot reason (`RTW89_FW_BOOT_REASON_*`, 0 at probe).
    pub boot_reason: u8,
    /// SER policy.
    pub recovery: Recovery,
    /// Bounds and delays.
    pub timeouts: Timeouts,
    /// Repeat counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults for a function the rtw89 id tables bind; `None`
    /// for one they do not.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let chip = quirks::board_for(key)?;
        Some(Self {
            key,
            chip,
            quirks: quirks::quirks_for(key),
            efuse: Efuse::UNREAD,
            boot_reason: 0,
            recovery: Recovery::Linux,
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
    /// Powered on (`rtw89_mac_pwr_on()`).
    PoweredOn,
    /// DMA prepared for the download (`rtw89_mac_partial_init()` up to the download).
    Prepared,
    /// Firmware running (`WCPU_FW_INIT_RDY`).
    FwReady,
    /// Started: post-init done, interrupts on.
    Running,
    /// SER level 1 in progress.
    Recovering,
    /// Stopped and powered off.
    Stopped,
    /// A sequence failed part-way: power off and start over.
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        PoweredOn => Reset,
        Prepared => Reset,
        FwReady => Configured,
        Running => Running,
        Recovering => Handoff,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// An H2C the firmware may acknowledge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct H2cTicket {
    /// Category.
    pub cat: u8,
    /// Class.
    pub class: u8,
    /// Function.
    pub func: u8,
    /// Sequence number.
    pub seq: u8,
}

impl H2cTicket {
    /// Does `ack` complete this H2C? `Some(Ok)` for a successful done-ack,
    /// `Some(Err)` for a failed one, `None` for any other C2H. Linux
    /// matches done-acks on category, class and function.
    #[must_use]
    pub fn matches(&self, ack: &Ack) -> Option<Result<(), Fault>> {
        match *ack {
            Ack::Done {
                cat,
                class,
                func,
                ret,
                ..
            } if cat == self.cat && class == self.class && func == self.func => Some(if ret == 0 {
                Ok(())
            } else {
                Err(Fault::H2cReturn {
                    class,
                    func,
                    code: ret,
                })
            }),
            _ => None,
        }
    }
}

/// The driver half of one rtw89 PCIe function.
pub struct Controller<M> {
    regs: M,
    cfg: Config,
    facts: Facts,
    state: State,
    h2c_seq: u8,
    h2c_counter: u8,
    c2h_counter: u8,
    fw: Option<FwVersion>,
    ser: Ser,
    rings: [Option<RingPlan>; 15],
}

impl<M: Mmio> Controller<M> {
    /// Attach: read the cut version (`R_AX_SYS_CFG1`); write nothing.
    pub fn new(regs: M, cfg: Config) -> Result<Self, Error> {
        let cfg1 = regs.read(regs::SYS_CFG1);
        if cfg1 == u32::MAX {
            return Err(Error::Gone);
        }
        let cv = ((cfg1 & B_AX_CHIP_VER_MASK) >> B_AX_CHIP_VER_SHIFT) as u8;
        Ok(Self {
            regs,
            facts: Facts {
                cv,
                efuse: cfg.efuse,
            },
            ser: Ser::new(cfg.timeouts.ser_step, cfg.timeouts.ser_l2),
            cfg,
            state: State::New,
            h2c_seq: 0,
            h2c_counter: 0,
            c2h_counter: 0,
            fw: None,
            rings: [None; 15],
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
    /// The cut version read at attach.
    #[must_use]
    pub const fn cv(&self) -> u8 {
        self.facts.cv
    }
    /// The lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The running firmware's version, once downloaded.
    #[must_use]
    pub const fn firmware(&self) -> Option<FwVersion> {
        self.fw
    }
    /// The SER machine.
    #[must_use]
    pub const fn ser(&self) -> &Ser {
        &self.ser
    }
    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The interrupt context's handle (normal masks).
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle::new(
            self.regs.clone(),
            self.cfg.chip.pci.intr,
            self.cfg.chip.pci.masks,
        )
    }

    fn env<'a, H: ?Sized>(&'a self, hal: &'a H) -> Env<'a, H, M> {
        Env {
            hal,
            regs: &self.regs,
            t: &self.cfg.timeouts,
            facts: self.facts,
            chip: self.cfg.chip,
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
    // Power
    // ------------------------------------------------------------------

    /// `rtw89_mac_pwr_on()`: `mac->reset_pwr_state()` and the chip's
    /// power-on sequence. On AX a MAC already on (`R_AX_IC_PWR_STATE`,
    /// `rtw89_mac_reset_pwr_state_ax()`) is an error; on BE the reset
    /// table brings it down itself (`rtw89_mac_reset_pwr_state_be()`). A
    /// failed attempt is followed by a power-off and another attempt, as
    /// in Linux.
    pub async fn power_on<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let chip = self.cfg.chip;
        let (Some(on), Some(off)) = (chip.power_on, chip.power_off) else {
            return Err(Unsupported::Sequence {
                chip: chip.name,
                what: "a power-on sequence",
            }
            .into());
        };
        let mut last = Err(Error::Gone);
        for attempt in 0..self.cfg.retries.power_on.max(1) {
            let env = self.env(hal);
            last = if let Some(reset) = chip.reset_pwr {
                match env.run(reset).await {
                    Ok(()) => env.run(on).await,
                    Err(e) => Err(e),
                }
            } else {
                let st = self.regs.read(regs::IC_PWR_STATE);
                if st == u32::MAX {
                    return self.fail(hal, Err(Error::Gone));
                }
                if (st & B_AX_WLMAC_PWR_STE_MASK) >> 8 == MAC_AX_MAC_ON {
                    log!(hal, Warn, "MAC has already powered on");
                    Err(Invalid::State.into())
                } else {
                    env.run(on).await
                }
            };
            match last {
                Ok(()) | Err(Error::Gone) => break,
                Err(_) if attempt + 1 < self.cfg.retries.power_on => {
                    // linux: rtw89_mac_pwr_on() ignores the power-off between attempts
                    hw::ignore(hal, Wait::PowerOff, env.run(off).await);
                }
                Err(_) => {}
            }
        }
        if last.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::PoweredOn);
        }
        self.fail(hal, last)
    }

    /// `rtw89_mac_pwr_off()`: the chip's power-off sequence.
    pub async fn power_off<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        let chip = self.cfg.chip;
        let off = chip.power_off.ok_or(Unsupported::Sequence {
            chip: chip.name,
            what: "a power-off sequence",
        })?;
        let r = self.env(hal).run(off).await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Stopped);
        }
        self.fail(hal, r)
    }

    // ------------------------------------------------------------------
    // Bring-up
    // ------------------------------------------------------------------

    /// `rtw89_mac_partial_init(rtwdev, false, false)` up to the firmware
    /// download: HCI DMA on, `rtw89_mac_dmac_pre_init()` (download-mode
    /// DLE, HFC H2C path), the PCIe pre-init (`rtw89_pci_ops_mac_pre_init_ax()`
    /// or `_be()`) with the rings in `rings` programmed and only the FWCMD
    /// channel open, and `rtw89_mac_fwdl_preconfig()`.
    pub async fn prepare<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        rings: &[RingPlan],
    ) -> Result<(), Error> {
        self.require(&[State::PoweredOn])?;
        self.remember(rings);
        // The rings' descriptors (zeroed, or RX buffers described) are
        // published by the ring registers below: Linux's writel() orders them.
        hal.fence(Fence::DmaWrite);
        let env = self.env(hal);
        env.hci_dma_trx(true);
        let r = async {
            env.dmac_pre_init().await?;
            env.pcie_pre_init(rings).await?;
            env.run(env.chip.fwdl_preconfig).await
        }
        .await;
        if r.is_ok() {
            lifecycle::enter(hal, &mut self.state, State::Prepared);
        }
        self.fail(hal, r)
    }

    fn remember(&mut self, rings: &[RingPlan]) {
        for p in rings {
            let i = match p.ch {
                Channel::Tx(c) => c.index(),
                Channel::Rx(c) => 13 + c as usize,
            };
            self.rings[i] = Some(*p);
        }
    }

    /// `rtw89_fw_download(rtwdev, RTW89_FW_NORMAL, false)`: pick the normal
    /// firmware for this cut out of `file` (`rtw89_mfw_recognize()`), parse
    /// it, and download it through `fwcmd` (header as an H2C, sections as
    /// download parts), up to [`Retries::fwdl`] times. Returns its version.
    pub async fn download_firmware<H, D, FM>(
        &mut self,
        hal: &H,
        fwcmd: &mut FwCmdRing<D, FM>,
        file: &[u8],
    ) -> Result<FwVersion, Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        FM: Mmio,
    {
        self.require(&[State::Prepared])?;
        let suit = fw::select(file, FwType::Normal, self.facts.cv)?;
        let bin = FwBin::parse(suit, self.cfg.chip.fw_part)?;
        let mut last = Err(Error::Gone);
        for _ in 0..self.cfg.retries.fwdl.max(1) {
            last = self.download_once(hal, fwcmd, suit, &bin).await;
            match last {
                Ok(()) | Err(Error::Gone) => break,
                Err(ref e) => log!(hal, Warn, "download firmware fail: {e}"),
            }
        }
        if let Err(e) = last {
            let d = self.env(hal).fw_dump();
            log!(hal, Error, "fwdl failed: {d}");
            return self.fail(hal, Err(e));
        }
        self.fw = Some(bin.version);
        log!(hal, Info, "Firmware version {}", bin.version);
        lifecycle::enter(hal, &mut self.state, State::FwReady);
        Ok(bin.version)
    }

    /// One `__rtw89_fw_download()`.
    async fn download_once<H, D, FM>(
        &mut self,
        hal: &H,
        fwcmd: &mut FwCmdRing<D, FM>,
        suit: &[u8],
        bin: &FwBin,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        FM: Mmio,
    {
        let t = self.cfg.timeouts;
        let env = self.env(hal);
        env.disable_cpu().await?;
        env.enable_cpu_for_download(self.cfg.boot_reason)?;
        // linux: rtw89_fw_download_suit(): RTL8922A's secure-boot allocation
        if env.chip.secure_boot_malloc != 0 {
            self.regs.write(
                regs::BE_SECURE_BOOT_MALLOC_INFO,
                env.chip.secure_boot_malloc,
            );
        }
        env.path_ready(true).await?;
        // linux: __rtw89_fw_download_hdr(): the tweaked header as an H2C
        // (rtw89_h2c_pkt_set_hdr_fwdl(): no sequence increment, no acks).
        let mut hdr = [0u8; HDR_MAX];
        let n = bin.download_header(suit, &mut hdr);
        let h = H2cHdr {
            cat: H2C_CAT_MAC,
            class: H2C_CL_MAC_FWDL,
            func: H2C_FUNC_MAC_FWHDR_DL,
            seq: self.h2c_seq,
            ..H2cHdr::default()
        };
        room(hal, fwcmd, t.fwcmd_room).await?;
        fwcmd.submit_h2c(h, &hdr[..n])?;
        fwcmd.kick(hal);
        env.path_ready(false).await?;
        self.regs.write(regs::HALT_H2C_CTRL, 0);
        self.regs.write(regs::HALT_C2H_CTRL, 0);
        // linux: rtw89_fw_download_main(): every section in part_size packets.
        let part = bin.part_size.max(1) as usize;
        for s in bin.sections().iter().filter(|s| !s.ignore) {
            let bytes = &suit[s.offset as usize..(s.offset + s.len) as usize];
            for chunk in bytes.chunks(part) {
                room(hal, fwcmd, t.fwcmd_room).await?;
                fwcmd.submit_fwdl(chunk)?;
                fwcmd.kick(hal);
            }
        }
        // linux: rtw89_fw_download_main() on BE: the WCPU took every section
        if env.chip.generation == Generation::Be {
            env.fwdl_done().await?;
        }
        hal.sleep(t.fwdl_settle).await;
        let r = env.fw_ready().await;
        // linux: fw_info->h2c_seq = 0, h2c_counter = 0, c2h_counter = 0
        self.h2c_seq = 0;
        self.h2c_counter = 0;
        self.c2h_counter = 0;
        r
    }

    /// The rest of `rtw89_mac_init()` the transport owns and
    /// `rtw89_pci_ops_start()`: baseband/RF enable (the chip's
    /// `enable_bb_rf`: `rtw89_mac_enable_bb_rf()`,
    /// `rtw8852c_mac_enable_bb_rf()` with its XTAL SI writes,
    /// `rtw8922a_mac_enable_bb_rf()`), the PCIe post-init (LTR, every TX
    /// channel's DMA on, IO released; BE also the RX interrupt
    /// mitigation), interrupts on. The MAC's own `sys_init`/`trx_init` are
    /// the caller's (the 802.11 MAC above).
    pub async fn start<H: Sleep + Diag + ?Sized, C: PciConfig + ?Sized>(
        &mut self,
        hal: &H,
        pci: &C,
    ) -> Result<(), Error> {
        self.require(&[State::FwReady])?;
        let env = self.env(hal);
        let r = async {
            env.run(env.chip.bb_rf).await?;
            env.pcie_post_init(pci)
        }
        .await;
        if r.is_ok() {
            self.irq_handle_ref().enable();
            lifecycle::enter(hal, &mut self.state, State::Running);
        }
        self.fail(hal, r)
    }

    fn irq_handle_ref(&self) -> IrqHandle<&M> {
        IrqHandle::new(&self.regs, self.cfg.chip.pci.intr, self.cfg.chip.pci.masks)
    }

    /// Power on, prepare, download, start: Linux's `rtw89_core_start()` as
    /// far as the transport goes.
    pub async fn bring_up<H, D, FM, C>(
        &mut self,
        hal: &H,
        pci: &C,
        rings: &[RingPlan],
        fwcmd: &mut FwCmdRing<D, FM>,
        file: &[u8],
    ) -> Result<FwVersion, Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        FM: Mmio,
        C: PciConfig + ?Sized,
    {
        self.power_on(hal).await?;
        self.prepare(hal, rings).await?;
        let v = self.download_firmware(hal, fwcmd, file).await?;
        self.start(hal, pci).await?;
        Ok(v)
    }

    /// `rtw89_core_stop()`'s transport half: interrupts off
    /// (`rtw89_pci_ops_stop()`), `rtw89_pci_ops_deinit()`, power off. The
    /// caller resets its rings afterwards (`rtw89_hci_reset()`).
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<(), Error> {
        self.irq_handle_ref().disable();
        let mut rx = [None; 2];
        for (i, p) in self.rings[13..].iter().enumerate() {
            rx[i] = p.map(|p| p.len);
        }
        self.env(hal).pcie_deinit(rx);
        self.power_off(hal).await
    }

    /// The register half of `rtw89_pci_reset_trx_rings()` for `rings`
    /// (and remembered for SER's ring reset).
    pub fn program_rings<B: Barrier + ?Sized>(&mut self, b: &B, rings: &[RingPlan]) {
        self.remember(rings);
        b.fence(Fence::DmaWrite);
        let env = Env {
            hal: &NOP,
            regs: &self.regs,
            t: &self.cfg.timeouts,
            facts: self.facts,
            chip: self.cfg.chip,
        };
        env.program_rings(rings);
    }

    // ------------------------------------------------------------------
    // H2C / C2H
    // ------------------------------------------------------------------

    /// `rtw89_h2c_pkt_set_hdr()` + `rtw89_h2c_tx()` without the wait: queue
    /// one H2C on `fwcmd` (reclaiming first if the ring is full) and ring
    /// the doorbell. On AX every fourth H2C asks for a receive-ack.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_h2c<B, D, FM>(
        &mut self,
        b: &B,
        fwcmd: &mut FwCmdRing<D, FM>,
        cat: u8,
        class: u8,
        func: u8,
        payload: &[u8],
        rack: bool,
        dack: bool,
    ) -> Result<H2cTicket, Error>
    where
        B: Barrier + ?Sized,
        D: DmaBuffer,
        FM: Mmio,
    {
        self.require(&[State::FwReady, State::Running, State::Recovering])?;
        if fwcmd.avail() == 0 {
            fwcmd.reclaim()?;
        }
        let seq = self.h2c_seq;
        let rec_ack =
            rack || (self.cfg.chip.generation == Generation::Ax && ax_forces_rec_ack(seq));
        let hdr = H2cHdr {
            cat,
            class,
            func,
            seq,
            rec_ack,
            done_ack: dack,
            ..H2cHdr::default()
        };
        fwcmd.submit_h2c(hdr, payload)?;
        fwcmd.kick(b);
        self.h2c_seq = seq.wrapping_add(1);
        Ok(H2cTicket {
            cat,
            class,
            func,
            seq,
        })
    }

    /// One H2C and its done-ack: [`submit_h2c`](Self::submit_h2c), then poll
    /// `rxq` under [`Timeouts::h2c_done`] until a C2H done-ack for it
    /// arrives. Every other RX packet seen meanwhile goes to `deliver`
    /// (which reads it before it is released).
    #[allow(clippy::too_many_arguments)]
    pub async fn h2c_command<H, D, FM, RD, RM, F>(
        &mut self,
        hal: &H,
        fwcmd: &mut FwCmdRing<D, FM>,
        rxq: &mut RxRing<RD, RM>,
        cat: u8,
        class: u8,
        func: u8,
        payload: &[u8],
        mut deliver: F,
    ) -> Result<(), Error>
    where
        H: Hal + ?Sized,
        D: DmaBuffer,
        FM: Mmio,
        RD: DmaBuffer,
        RM: Mmio,
        F: FnMut(&RxRing<RD, RM>, &crate::rx::RxBuf),
    {
        let ticket = self.submit_h2c(hal, fwcmd, cat, class, func, payload, false, true)?;
        wait::until(
            hal,
            Wait::H2cDone { class, func },
            self.cfg.timeouts.h2c_done,
            || match poll_ack(hal, rxq, ticket, &mut deliver) {
                Ok(Some(done)) => Some(done.map_err(Error::from)),
                Ok(None) => None,
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }

    /// `rtw89_fw_msg_reg()`: an H2C through the register mailbox and, if
    /// `want_c2h`, the C2H mailbox answer.
    pub async fn msg_reg<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        h2c: &RegMsg,
        want_c2h: bool,
    ) -> Result<Option<RegMsg>, Error> {
        if self.cfg.chip.generation == Generation::Be {
            return Err(Unsupported::Sequence {
                chip: self.cfg.chip.name,
                what: "the BE register mailbox",
            }
            .into());
        }
        self.h2c_counter = self.h2c_counter.wrapping_add(1);
        let counter = self.h2c_counter;
        self.env(hal).h2c_reg(h2c, counter).await?;
        if !want_c2h {
            return Ok(None);
        }
        self.c2h_counter = self.c2h_counter.wrapping_add(1);
        let counter = self.c2h_counter;
        self.env(hal).c2h_reg(counter).await.map(Some)
    }

    // ------------------------------------------------------------------
    // SER
    // ------------------------------------------------------------------

    /// `rtw89_mac_get_err_status()` after an [`Irq::fw_error`](crate::irq::Irq::fw_error):
    /// the firmware's error code (scenario codes folded).
    pub async fn fw_error<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<u32, Error> {
        self.env(hal).get_err_status().await
    }

    /// The firmware state Linux dumps on an error.
    pub fn fw_dump(&self) -> FwDump {
        self.env(&NOP).fw_dump()
    }

    /// `rtw89_ser_notify()` and the state handlers it triggers: feed `err`
    /// (from [`fw_error`](Self::fw_error), or
    /// [`ser::ERR_L2_WDT_TIMEOUT`] for [`Irq::wdt`](crate::irq::Irq::wdt))
    /// to the SER machine. With [`Recovery::Linux`] the register actions
    /// are performed here and the others handed to `caller` in order
    /// ([`SerAction::ResetRings`] after this controller stopped DMA, before
    /// it sends M2); with [`Recovery::Manual`] every action goes to
    /// `caller`. Returns the plan (`None` for an unrecognized code) and how
    /// far it escalated.
    pub async fn ser_handle<H, F>(
        &mut self,
        hal: &H,
        err: u32,
        caller: F,
    ) -> Result<Option<Plan>, Error>
    where
        H: Hal + ?Sized,
        F: FnMut(SerAction),
    {
        log!(hal, Info, "SER catches error: {err:#x}");
        let now = hal.now();
        let Some(plan) = self.ser.on_error(err, now) else {
            log!(hal, Warn, "SER cannot recognize error: {err:#x}");
            return Ok(None);
        };
        self.ser_run(hal, plan, caller).await.map(Some)
    }

    /// The SER deadline, if a handshake step is pending (timer-shaped work:
    /// call [`ser_tick`](Self::ser_tick) then).
    #[must_use]
    pub fn ser_deadline(&self) -> Option<Instant> {
        self.ser.deadline()
    }

    /// The SER alarm: if the pending step's deadline passed, escalate as
    /// Linux's alarm work does.
    pub async fn ser_tick<H, F>(&mut self, hal: &H, caller: F) -> Result<Option<Plan>, Error>
    where
        H: Hal + ?Sized,
        F: FnMut(SerAction),
    {
        let Some(plan) = self.ser.on_deadline(hal.now()) else {
            return Ok(None);
        };
        self.ser_run(hal, plan, caller).await.map(Some)
    }

    /// The caller finished a level-2 restart (`SER_EV_L2_RECFG_DONE`).
    pub fn ser_restarted(&mut self, now: Instant) -> Plan {
        self.ser.on_event(ser::SerEvent::L2RecfgDone, now)
    }

    async fn ser_run<H, F>(&mut self, hal: &H, plan: Plan, mut caller: F) -> Result<Plan, Error>
    where
        H: Hal + ?Sized,
        F: FnMut(SerAction),
    {
        match plan.escalation {
            Escalation::None if self.state == State::Recovering => {
                lifecycle::enter(hal, &mut self.state, State::Running);
            }
            Escalation::L1 if self.state == State::Running => {
                lifecycle::enter(hal, &mut self.state, State::Recovering);
            }
            Escalation::L2 => lifecycle::enter(hal, &mut self.state, State::Failed),
            _ => {}
        }
        if self.cfg.recovery == Recovery::Manual {
            plan.actions().for_each(&mut caller);
            return Ok(plan);
        }
        for a in plan.actions() {
            match a {
                SerAction::StopDma => {
                    if let Err(e) = self.ser_execute(hal, a).await {
                        if matches!(e, Error::Gone) {
                            return Err(e);
                        }
                        log!(hal, Warn, "lv1 rcvy fail to stop dma: {e}");
                        let p2 = self.ser.stop_dma_failed(hal.now());
                        lifecycle::enter(hal, &mut self.state, State::Failed);
                        p2.actions().for_each(&mut caller);
                        return Ok(p2);
                    }
                }
                SerAction::SendPostM0
                | SerAction::SendM2
                | SerAction::SendM4
                | SerAction::EnableDma => {
                    self.ser_execute(hal, a).await?;
                }
                SerAction::ResetRings => {
                    caller(a);
                    let plans = self.rings;
                    hal.fence(Fence::DmaWrite);
                    let env = self.env(hal);
                    for p in plans.iter().flatten() {
                        let mut p = *p;
                        if let Channel::Rx(_) = p.ch {
                            p.wp = if self.cfg.chip.pci.rings.rx_ring_eq_is_full {
                                p.len - 1
                            } else {
                                0
                            };
                        } else {
                            p.wp = 0;
                        }
                        env.program_rings(core::slice::from_ref(&p));
                    }
                }
                _ => caller(a),
            }
        }
        Ok(plan)
    }

    /// Perform one register action of a SER plan (the ones
    /// [`Recovery::Linux`] performs itself): the post-M0/M2/M4 messages
    /// (`rtw89_mac_set_err_status()`; M2 and M4 without the trigger after a
    /// pre-M0), and the level-1 DMA stop/start. Caller-side actions are
    /// no-ops here.
    pub async fn ser_execute<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        a: SerAction,
    ) -> Result<(), Error> {
        let env = self.env(hal);
        let pre = self.ser.prehandle_l1();
        match a {
            SerAction::SendPostM0 => {
                env.set_err_status(ser::SET_L1_RESET_START_DMAC, false)
                    .await
            }
            SerAction::SendM2 => env.set_err_status(ser::SET_L1_DISABLE_EN, pre).await,
            SerAction::SendM4 => env.set_err_status(ser::SET_L1_RCVY_EN, pre).await,
            SerAction::StopDma => env.lv1_stop_dma().await,
            SerAction::EnableDma => env.lv1_start_dma().await,
            _ => Ok(()),
        }
    }

    /// The IRQ handle to use for `a` ([`SerAction::RecoveryStart`] switches
    /// to the recovery masks, [`SerAction::RecoveryComplete`] back), with
    /// the masks programmed (`rtw89_pci_ops_recovery_start()`/`_complete()`).
    pub fn irq_mode_for(&self, a: SerAction) -> Option<IntrMode> {
        let mode = match a {
            SerAction::RecoveryStart => IntrMode::Recovery,
            SerAction::RecoveryComplete => IntrMode::Normal,
            _ => return None,
        };
        let h = self.irq_handle_ref().with_mode(mode);
        h.disable();
        h.enable();
        Some(mode)
    }
}

/// Wait for room on the FWCMD ring.
async fn room<H, D, FM>(hal: &H, fwcmd: &mut FwCmdRing<D, FM>, bound: Bound) -> Result<(), Error>
where
    H: Sleep + Diag + ?Sized,
    D: DmaBuffer,
    FM: Mmio,
{
    if fwcmd.avail() > 0 {
        return Ok(());
    }
    wait::until(hal, Wait::FwcmdRoom, bound, || match fwcmd.reclaim() {
        Err(e) => Some(Err(e)),
        Ok(_) => (fwcmd.avail() > 0).then_some(Ok(())),
    })
    .await?
}

/// One look at RXQ for the done-ack of `ticket`; everything else to `deliver`.
fn poll_ack<B, RD, RM, F>(
    b: &B,
    rxq: &mut RxRing<RD, RM>,
    ticket: H2cTicket,
    deliver: &mut F,
) -> Result<Option<Result<(), Fault>>, Error>
where
    B: Barrier + ?Sized,
    RD: DmaBuffer,
    RM: Mmio,
    F: FnMut(&RxRing<RD, RM>, &crate::rx::RxBuf),
{
    let n = rxq.poll(b)?;
    let mut found = None;
    while rxq.pending() > 0 && found.is_none() {
        let buf = match rxq.next_buf()? {
            RxNext::Buf(buf) => buf,
            RxNext::Empty | RxNext::NotYet => break,
        };
        let c2h = buf.desc.is_some_and(|d| d.kind() == RxType::C2h);
        if c2h {
            let mut bytes = [0u8; 12];
            let got = rxq.read(&buf, 0, &mut bytes);
            match Ack::decode(&bytes[..got]) {
                // linux: rtw89_mac_c2h_rec_ack() only counts receive-acks.
                Some(Ack::Received { .. }) => {}
                Some(ack) => {
                    found = ticket.matches(&ack);
                    if found.is_none() {
                        deliver(rxq, &buf);
                    }
                }
                None => deliver(rxq, &buf),
            }
        } else {
            deliver(rxq, &buf);
        }
        rxq.release(&buf);
    }
    if n > 0 {
        rxq.publish(b);
    }
    Ok(found)
}

/// A `hal` for the register-only helpers that never wait.
const NOP: hw::NopHal = hw::NopHal::new();
