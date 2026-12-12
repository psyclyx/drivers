//! The MT7915 family's (MT7915, MT7916) halves of the lifecycle, as
//! methods of the same [`Controller`]: `mt7915/pci.c`'s probe and the
//! second PCIe function, `mt7915/init.c`'s `mt7915_wfsys_reset()`,
//! `mt7915/dma.c`'s two-engine `mt7915_dma_disable()`/`_enable()`/
//! `_start()`/`_prefetch()`/`_reset()`, `mt7915/mcu.c`'s
//! `mt7915_mcu_init_firmware()`/`mt7915_load_firmware()`/`_exit()`, and
//! `mt7915/mac.c`'s recovery (`mt7915_mac_restart()` for a watchdog or a
//! lost answer, `mt7915_mac_reset_work()`'s L1 SER handshake).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::pair_hif2`] | `mt7915_pci_init_hif2()` + `mt7915_pci_get_hif2()`: `MT_PCIE_RECOG_ID` |
//! | `power_on` | `mt7915_mmio_init()` (`MT_HW_REV`), `mt7915_wfsys_reset()`, `MT_PCIE_MAC_INT_ENABLE`, `mt7915_band_config()`, `mt7915_init_hardware()`'s interrupt reset |
//! | `dma_init` | `mt7915_dma_init()`: both engines off (logic reset), every ring, `mt7915_dma_enable()` |
//! | `mcu_init` | `mt7915_mcu_init_firmware()` up to `MT76_STATE_MCU_RUNNING` |
//! | `reset` / `recover` | `mt7915_mac_restart()` / `mt7915_mac_full_reset()` with the watchdogs off |
//! | [`Controller::ser`] | `mt7915_mac_reset_work()`'s partial reset: `MT_MCU_INT_EVENT` ↔ `MT_MCU_CMD` |
//! | `stop` | `mt7915_stop_hardware()`: `mt7915_mcu_exit()`, `mt7915_dma_cleanup()` |

use hw::wait::{self, Waited};
use hw::{Diag, DmaBuffer, Hal, Mmio, Reg, Sleep, lifecycle, log};

use super::{Controller, Firmware, State};
use crate::chip::{Ap, Chip};
use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::queue::{Band1, RxRing, TxRing};
use crate::regs::{
    self, GloCfg, McuCmd, McuIntEvent, TopLpcr, TopPwr, WfdmaRst, ap, ap_chip, chip as chipaddr,
    fw_state,
};
use crate::wire::mcu::{self, Cmd};

/// `MT_WFDMA0_GLO_CFG` bits `mt7915_dma_disable()` clears on each engine.
const GLO_DISABLE: u32 = (1 << 0) | (1 << 2) | (1 << 28) | (1 << 27) | (1 << 21);
/// `MT_WFDMA0_BUSY_ENA_TX_FIFO0 | TX_FIFO1 | RX_FIFO`.
const BUSY_ENA: u32 = 0b111;
/// `MT_WFDMA_RST_DMASHDL_ALL_RST | LOGIC_RST`.
const RST_BOTH: u32 = (1 << 5) | (1 << 4);

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    fn ap_rows(&self) -> Result<&'static Ap> {
        self.detected
            .chip
            .ap
            .ok_or(Error::Unsupported(Unsupported::Family {
                op: "MT7915-family operation",
            }))
    }

    /// The register blocks an engine-wide write goes to: each engine, and
    /// its PCIe1 copy when a second function is paired (`hif1_ofs`).
    fn engine_blocks(&self, ap: &Ap) -> impl Iterator<Item = usize> {
        let hif = if self.detected.hif2.is_some() {
            [Some(0), Some(ap::HIF1_OFS)]
        } else {
            [Some(0), None]
        };
        hif.into_iter()
            .flatten()
            .flat_map(move |o| ap.engines().into_iter().flatten().map(move |e| e + o))
    }

    /// `mt7915_pci_init_hif2()`: write `index | MT_PCIE_RECOG_ID_SEM` into
    /// this function's `MT_PCIE_RECOG_ID` and check the second function
    /// (`hif2`, its BAR0) reads the same index back
    /// (`mt7915_pci_get_hif2()`). On a match the pairing holds from then
    /// on: every engine-wide step also programs the PCIe1 copies, band 1
    /// is driver-owned, and the interrupt handle takes
    /// `MT_INT1_SOURCE_CSR`. Before [`power_on`](Self::power_on) only.
    pub fn pair_hif2<M2: Mmio>(&mut self, hif2: &M2, index: u32) -> Result<bool> {
        self.ap_rows()?;
        if !matches!(self.state, State::New | State::Stopped | State::Failed) {
            return Err(Invalid::State.into());
        }
        let index = index & ap::MT_PCIE_RECOG_ID_MASK;
        self.regs
            .write(ap::MT_PCIE_RECOG_ID, index | ap::MT_PCIE_RECOG_ID_SEM);
        let v = hif2.read(ap::MT_PCIE_RECOG_ID);
        if v == u32::MAX {
            return Err(Error::Gone);
        }
        let ok = v & ap::MT_PCIE_RECOG_ID_MASK == index;
        self.detected.hif2 = ok.then_some(index);
        Ok(ok)
    }

    /// `mt7915_pci_probe()`'s hardware half for the MT7915 family.
    pub(super) async fn ap_power_on<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<&'static Chip> {
        let chip = self.cfg.chip;
        let ap = self.ap_rows()?;
        // mt7915_mmio_init(): `rev = (device_id << 16) | MT_HW_REV & 0xff`.
        let rev = self.chip_read(chipaddr::MT_HW_REV)?;
        self.detected.chip = chip;
        self.detected.rev = (u32::from(chip.chip_id) << 16) | (rev & 0xff);
        log!(hal, Info, "ASIC revision: {:04x}", self.detected.rev);
        self.wfsys_reset(hal).await?;
        // "master switch of PCIe interrupt enable"
        self.chip_write(chip.pcie_mac_int, 0xff);
        if self.detected.hif2.is_some() {
            self.regs.write(Reg::<u32>::new(ap.int1_mask), 0);
            self.chip_write(ap.pcie1_mac_int, 0xff);
        }
        // mt7915_band_config()
        self.detected.dbdc = if ap.dbdc_from_bound {
            self.chip_read(chipaddr::MT_HW_BOUND)? & ap_chip::MT_HW_BOUND_DBDC != 0
        } else {
            true
        };
        // mt7915_init_hardware(): interrupts masked and acknowledged.
        self.regs.write(Reg::<u32>::new(chip.irq.enable), 0);
        self.regs.write(Reg::<u32>::new(chip.irq.status), !0);
        Ok(chip)
    }

    /// `mt7915_wfsys_reset()` on MT7915: take `MT_TOP_PWR_CTRL` under
    /// software control, pulse the reset, hand it back to hardware, wait
    /// for the ROM to rewrite `MT_MCU_WFDMA0_DUMMY_CR`, clear the stale
    /// firmware state ("wfsys reset won't clear host registers"), settle.
    pub(super) async fn wfsys_reset_top_pwr<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        self.regs
            .write(ap::MT_MCU_WFDMA0_DUMMY_CR, ap_chip::MT_MCU_DUMMY_RANDOM);
        let mut v = TopPwr(0)
            .with(TopPwr::KEY, regs::MT_TOP_PWR_KEY)
            .with(TopPwr::SW_PWR_ON, 0b11)
            .with(TopPwr::PWR_ON, 1);
        // "change to software control", "reset wfsys", "release wfsys then
        // mcu re-executes romcode", "switch to hw control".
        for (rst, hw_ctrl) in [(1, 0), (0, 0), (1, 0), (0, 1)] {
            v = v.with(TopPwr::SW_RST, rst).with(TopPwr::HW_CTRL, hw_ctrl);
            self.chip_write(ap_chip::MT_TOP_PWR_CTRL, v.0);
        }
        let r = wait::field(
            hal,
            Wait::RomReset,
            &self.regs,
            ap::MT_MCU_WFDMA0_DUMMY_CR,
            hw::bits::Field::new(16, 16),
            0xffff,
            t.rom_reset,
        )
        .await;
        match r {
            Ok(_) => {}
            Err(Waited::Gone { .. }) => return Err(Error::Gone),
            Err(e) => {
                // linux: mt7915_wfsys_reset() logs "wifi subsystem reset
                // failure" and returns.
                log!(hal, Error, "wifi subsystem reset failure");
                hw::ignore(hal, Wait::RomReset, Err::<(), Error>(e.into()));
                return Ok(());
            }
        }
        self.chip_rmw(chipaddr::MT_TOP_MISC, 0b111, 0)?;
        hal.sleep(t.wfsys_settle).await;
        Ok(())
    }

    /// `mt7915_wfsys_reset()` on MT7916: `MT_WF_SUBSYS_RST` set, 20 ms,
    /// cleared, 20 ms.
    pub(super) async fn wfsys_reset_subsys<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        self.chip_rmw(ap_chip::MT_WF_SUBSYS_RST, 0, 1)?;
        hal.sleep(t.subsys_rst_hold).await;
        self.chip_rmw(ap_chip::MT_WF_SUBSYS_RST, 1, 0)?;
        hal.sleep(t.subsys_rst_hold).await;
        Ok(())
    }

    /// `mt7915_dma_disable()`: with `rst`, pulse each engine's logic and
    /// scheduler reset; then clear each engine's enables and info omits.
    /// No idle wait (Linux has none here).
    fn ap_dma_disable(&self, rst: bool) -> Result<()> {
        let ap = self.ap_rows()?;
        if self.regs.read(regs::MT_WFDMA0_GLO_CFG).is_all_ones() {
            return Err(Error::Gone);
        }
        if rst {
            for base in self.engine_blocks(ap) {
                let r = Reg::<WfdmaRst>::new(base + 0x100);
                self.regs.modify(r, |v| WfdmaRst(v.0 & !RST_BOTH));
                self.regs.modify(r, |v| WfdmaRst(v.0 | RST_BOTH));
            }
        }
        for base in self.engine_blocks(ap) {
            let g = Reg::<GloCfg>::new(base + 0x208);
            self.regs.modify(g, |v| GloCfg(v.0 & !GLO_DISABLE));
        }
        Ok(())
    }

    /// `mt7915_dma_enable()`: zero the transmit DMA indices and the
    /// delayed interrupts, prefetch (`mt7915_dma_prefetch()`), enable the
    /// busy reporting, wait for the host interface to go idle (Linux
    /// ignores the result), then [`ap_dma_start`](Self::ap_dma_start).
    async fn ap_dma_enable<H: Sleep + Diag + ?Sized>(&self, hal: &H, reset: bool) -> Result<()> {
        let ap = self.ap_rows()?;
        let chip = self.detected.chip;
        let hif = if self.detected.hif2.is_some() {
            &[0, ap::HIF1_OFS][..]
        } else {
            &[0][..]
        };
        for base in self.engine_blocks(ap) {
            self.regs.write(Reg::<u32>::new(base + 0x20c), !0);
        }
        for &o in hif {
            for &r in ap.dly_int {
                self.regs.write(Reg::<u32>::new(r + o), 0);
            }
        }
        for &o in hif {
            for &(r, v) in chip.prefetch {
                self.regs.write(Reg::<u32>::new(r + o), v);
            }
        }
        for base in self.engine_blocks(ap) {
            self.regs
                .modify(Reg::<u32>::new(base + 0x13c), |v| v | BUSY_ENA);
        }
        let r = self
            .chip_wait(
                hal,
                Wait::HifIdle,
                ap_chip::MT_WFDMA_EXT_CSR_HIF_MISC,
                ap_chip::MT_WFDMA_EXT_CSR_HIF_MISC_BUSY,
                0,
                self.cfg.timeouts.hif_idle,
            )
            .await;
        if matches!(r, Err(Error::Gone)) {
            return Err(Error::Gone);
        }
        // linux: mt7915_dma_enable() ignores mt76_poll(HIF_MISC_BUSY).
        hw::ignore(hal, Wait::HifIdle, r);
        self.ap_dma_start(reset)
    }

    /// `mt7915_dma_start()`: unless `reset` (the SER path, where the
    /// firmware restarts the engines), enable both engines (and their
    /// PCIe1 copies, with `MT_WFDMA_HOST_CONFIG_PDMA_BAND`); then unmask
    /// the rings' interrupts (only `MT_INT_MCU_CMD` under `reset`).
    fn ap_dma_start(&self, reset: bool) -> Result<()> {
        let ap = self.ap_rows()?;
        let chip = self.detected.chip;
        if !reset {
            let w0 = (1 << 0) | (1 << 2) | (1 << 28) | (1 << 21);
            let w1 = (1 << 0) | (1 << 2) | (1 << 28) | (1 << 27);
            for base in self.engine_blocks(ap) {
                // WFDMA1 and its PCIe1 copy are the 0x1000 blocks (0xd5000, 0xd9000).
                let set = if base & 0x1000 == 0 { w0 } else { w1 };
                let g = Reg::<GloCfg>::new(base + 0x208);
                self.regs.modify(g, |v| GloCfg(v.0 | set));
            }
            if self.detected.hif2.is_some() {
                self.chip_rmw(
                    ap_chip::MT_WFDMA_HOST_CONFIG,
                    0,
                    ap_chip::MT_WFDMA_HOST_CONFIG_PDMA_BAND,
                )?;
            }
        }
        if self.cfg.interrupts {
            let mask = if reset {
                regs::int::MCU_CMD
            } else {
                self.irq_mask()
            };
            self.regs.write(Reg::<u32>::new(chip.irq.enable), mask);
            if self.detected.hif2.is_some() {
                self.regs.write(Reg::<u32>::new(ap.int1_mask), mask);
            }
        }
        Ok(())
    }

    /// `mt7915_dma_init()`: both engines off with their logic reset, WED
    /// routing off, every ring programmed and the event buffers offered,
    /// then `mt7915_dma_enable()`.
    pub(super) async fn ap_dma_init<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        band1: Option<&mut Band1<M2, D2>>,
    ) -> Result<()> {
        self.ap_dma_disable(true)?;
        self.chip_rmw(
            ap_chip::MT_WFDMA_HOST_CONFIG,
            ap_chip::MT_WFDMA_HOST_CONFIG_WED,
            0,
        )?;
        self.program_rings(hal, tx, rx, band1)?;
        self.ap_dma_enable(hal, false).await?;
        self.ch.pending = None;
        Ok(())
    }

    /// `mt7915_driver_own()`: ask for band `band`, wait for
    /// `MT_TOP_LPCR_HOST_FW_OWN_STAT` to clear, acknowledge the band's
    /// interrupt status.
    async fn ap_driver_own<H: Sleep + Diag + ?Sized>(&self, hal: &H, band: u8) -> Result<()> {
        self.chip_write(
            ap_chip::top_lpcr_host_band(band),
            TopLpcr(0).with(TopLpcr::DRV_OWN, 1).0,
        );
        self.chip_wait(
            hal,
            Wait::DriverOwn,
            ap_chip::top_lpcr_host_band(band),
            1 << 2,
            0,
            self.cfg.timeouts.driver_own,
        )
        .await
        .inspect_err(|_| log!(hal, Error, "Timeout for driver own"))?;
        self.chip_write(
            ap_chip::top_lpcr_host_band_irq_stat(band),
            ap_chip::MT_TOP_LPCR_HOST_BAND_STAT,
        );
        Ok(())
    }

    /// `mt7915_firmware_state()`: `MT_TOP_MISC.FW_STATE` reads `state`.
    async fn ap_fw_state<H: Sleep + Diag + ?Sized>(&self, hal: &H, state: u32) -> Result<()> {
        self.chip_wait(
            hal,
            Wait::FwState,
            chipaddr::MT_TOP_MISC,
            0b111,
            state,
            self.cfg.timeouts.fw_state,
        )
        .await
        .map(drop)
    }

    /// `mt7915_mcu_init_firmware()` up to `MT76_STATE_MCU_RUNNING`: normal
    /// firmware mode, band 0 (and band 1 with a second function) driver
    /// owned, then `mt7915_load_firmware()`. What Linux sends next
    /// (`FW_LOG_2_HOST` to WM and WA, `WTBL_UPDATE`, the WA capability,
    /// MWDS, MURU, airtime, RED) is the MAC layer's, through
    /// [`mcu`](Self::mcu), and goes to the WA ring.
    pub(super) async fn ap_mcu_init<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        let ap = self.ap_rows()?;
        // "force firmware operation mode into normal state, which should
        // be set before firmware download stage."
        self.chip_write(ap.swdef_mode, ap_chip::MT_SWDEF_NORMAL_MODE);
        self.ap_driver_own(hal, 0).await?;
        if self.detected.hif2.is_some() {
            self.ap_driver_own(hal, 1).await?;
        }
        self.ap_load_firmware(hal, fw).await?;
        self.set_mcu_running(true);
        Ok(())
    }

    /// `mt7915_load_firmware()`: release a semaphore a failed attempt may
    /// hold (Linux continues whatever the answer), restart the MCU, wait
    /// for `FW_STATE_FW_DOWNLOAD`, the ROM patch, the WM image, the WA
    /// image, `FW_STATE_RDY`, and reclaim the download ring.
    async fn ap_load_firmware<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        match self.patch_sem(hal, false).await {
            Ok(mcu::sem::REL_SEM_SUCCESS) => {}
            Err(Error::Gone) => return Err(Error::Gone),
            r => {
                log!(hal, Error, "Could not release semaphore");
                // linux: mt7915_load_firmware() continues anyway.
                hw::ignore(
                    hal,
                    Wait::Response(Cmd::PATCH_SEM_CONTROL),
                    r.and_then(|v| Err::<(), Error>(crate::Fault::PatchRelease(v).into())),
                );
            }
        }
        // mt76_connac_mcu_restart(): "Always restart MCU firmware".
        self.mcu_send(hal, Cmd::NIC_POWER_CTRL, &[1, 0, 0, 0])
            .await?;
        self.ap_fw_state(hal, fw_state::FW_DOWNLOAD)
            .await
            .inspect_err(|_| log!(hal, Error, "Firmware did not enter download state"))?;
        self.detected.patch = self.load_patch(hal, fw.patch).await?;
        self.detected.ram = Some(self.load_ram(hal, fw.ram).await?);
        self.detected.wa = Some(self.load_ram_wa(hal, fw.wa).await?);
        self.ap_fw_state(hal, fw_state::RDY)
            .await
            .inspect_err(|_| log!(hal, Error, "Timeout for initializing firmware"))?;
        self.reclaim_fwdl()?;
        Ok(())
    }

    /// `mt7915_mac_restart()`: interrupts off, everything queued dropped,
    /// `mt7915_dma_reset(dev, true)` (subsystem reset, engines reset and
    /// re-programmed, restarted), interrupts on, the pairing re-announced,
    /// and the firmware loaded again.
    pub(super) async fn ap_restart<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        mut band1: Option<&mut Band1<M2, D2>>,
        fw: &Firmware<'_>,
    ) -> Result<()> {
        let ap = self.ap_rows()?;
        let chip = self.detected.chip;
        let int1_mask = Reg::<u32>::new(ap.int1_mask);
        let int1_status = Reg::<u32>::new(ap.int1_status);
        if self.detected.hif2.is_some() {
            self.regs.write(int1_mask, 0);
            self.regs.write(int1_status, !0);
        }
        self.chip_write(chip.pcie_mac_int, 0);
        if self.detected.hif2.is_some() {
            self.chip_write(ap.pcie1_mac_int, 0);
        }
        self.ch.pending = None;
        // mt7915_dma_reset(dev, true)
        tx.flush(hal)?;
        if let Some(b1) = band1.as_deref_mut() {
            b1.tx.flush(hal)?;
        }
        self.flush_mcu(hal)?;
        self.wfsys_reset(hal).await?;
        self.ap_dma_disable(true)?;
        self.program_rings(hal, tx, rx, band1)?;
        self.ap_dma_enable(hal, false).await?;
        self.set_mcu_running(false);
        if self.cfg.interrupts {
            self.regs
                .write(Reg::<u32>::new(chip.irq.enable), self.irq_mask());
        }
        self.regs.write(Reg::<u32>::new(chip.irq.status), !0);
        if let Some(index) = self.detected.hif2 {
            if self.cfg.interrupts {
                self.regs.write(int1_mask, self.irq_mask());
            }
            self.regs.write(int1_status, !0);
            self.chip_write(chip.pcie_mac_int, 0xff);
            self.regs
                .write(ap::MT_PCIE_RECOG_ID, index | ap::MT_PCIE_RECOG_ID_SEM);
            self.chip_write(ap.pcie1_mac_int, 0xff);
        } else {
            self.chip_write(chip.pcie_mac_int, 0xff);
        }
        self.ap_mcu_init(hal, fw).await?;
        self.detected.fw_assert = false;
        Ok(())
    }

    /// `mt7915_mac_reset_work()`'s watchdog gate: `MT_MCU_CMD_WDT_MASK` in
    /// `MT_WFDMA0_MCU_HOST_INT_ENA`, off around a full restart.
    pub(super) fn ap_watchdog(&self, on: bool) {
        let wdt = regs::MT_MCU_CMD_WDT_MASK;
        self.regs.modify(ap::MT_WFDMA0_MCU_HOST_INT_ENA, |v| {
            if on { v | wdt } else { v & !wdt }
        });
    }

    /// `mt7915_mac_reset_work()`'s partial reset (L1 system error
    /// recovery), for the [`Escalation::Ser`](super::Escalation::Ser) an
    /// interrupt reported with `mcu_cmd`: nothing unless it asks
    /// `MT_MCU_CMD_STOP_DMA`. Then, with the host interrupts masked and
    /// `MT_MCU_CMD` polled (Linux sleeps until the interrupt handler
    /// stores it):
    ///
    /// 1. `MT_MCU_INT_EVENT = DMA_STOPPED`, wait for `RESET_DONE`;
    /// 2. if it came: `mt7915_dma_reset(dev, false)` (rings dropped and
    ///    re-programmed, engines left for the firmware to start, only
    ///    `MT_INT_MCU_CMD` unmasked), `MT_MCU_INT_EVENT = DMA_INIT`, wait
    ///    for `RECOVERY_DONE`;
    /// 3. `MT_MCU_INT_EVENT = RESET_DONE`, wait for `NORMAL_STATE`;
    /// 4. `mt7915_dma_start()`: engines and interrupts on.
    ///
    /// Linux only warns when a step times out and carries on; so does
    /// this (each through `hw::ignore`). The firmware keeps running: no
    /// download. Every buffer the caller had posted on `rx` is its own
    /// again, every frame queued on `tx` was dropped.
    pub async fn ser<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        band1: Option<&mut Band1<M2, D2>>,
        mcu_cmd: u32,
    ) -> Result<()> {
        let ap = self.ap_rows()?;
        if mcu_cmd & McuCmd(0).with(McuCmd::STOP_DMA, 1).0 == 0 {
            return Ok(());
        }
        if !matches!(self.state, State::Running | State::DmaReady) {
            return Err(Invalid::State.into());
        }
        self.check_rings(tx, rx, band1.as_deref())?;
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        let r = self.ser_inner(hal, ap, tx, rx, band1, mcu_cmd).await;
        let to = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn ser_inner<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        ap: &Ap,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        mut band1: Option<&mut Band1<M2, D2>>,
        mcu_cmd: u32,
    ) -> Result<()> {
        let chip = self.detected.chip;
        let event = Reg::<McuIntEvent>::new(ap.mcu_int_event);
        self.regs.write(Reg::<u32>::new(chip.irq.enable), 0);
        self.ch.pending = None;
        let mut state = mcu_cmd;
        self.regs
            .write(event, McuIntEvent(0).with(McuIntEvent::DMA_STOPPED, 1));
        if self.ser_wait(hal, &mut state, McuCmd::RESET_DONE).await? {
            // mt7915_dma_reset(dev, false)
            tx.flush(hal)?;
            if let Some(b1) = band1.as_deref_mut() {
                b1.tx.flush(hal)?;
            }
            self.flush_mcu(hal)?;
            self.ap_dma_disable(false)?;
            self.program_rings(hal, tx, rx, band1)?;
            self.ap_dma_enable(hal, true).await?;
            self.regs
                .write(event, McuIntEvent(0).with(McuIntEvent::DMA_INIT, 1));
            self.ser_wait(hal, &mut state, McuCmd::RECOVERY_DONE)
                .await?;
        }
        self.regs
            .write(event, McuIntEvent(0).with(McuIntEvent::RESET_DONE, 1));
        self.ser_wait(hal, &mut state, McuCmd::NORMAL_STATE).await?;
        self.ap_dma_start(false)
    }

    /// `mt7915_wait_reset_state()`: poll `MT_MCU_CMD` (acknowledging what
    /// it reads, as the interrupt handler would) until the recovery state
    /// has `want`. `Ok(false)` when the step timed out (Linux warns and
    /// goes on).
    async fn ser_wait<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        state: &mut u32,
        want: hw::bits::Field<u32>,
    ) -> Result<bool> {
        let reg = Reg::<u32>::new(self.detected.chip.irq.mcu_cmd);
        let want = McuCmd(0).with(want, 1).0;
        let mmio = &self.regs;
        let r = wait::until(hal, Wait::SerStep, self.cfg.timeouts.ser_step, || {
            if *state & want != 0 {
                return Some(Ok(()));
            }
            let v = mmio.read(reg);
            if v == u32::MAX {
                return Some(Err(Error::Gone));
            }
            if v != 0 {
                mmio.write(reg, v);
                *state = v;
            }
            (*state & want != 0).then_some(Ok(()))
        })
        .await;
        match r {
            Ok(r) => r.map(|()| true),
            Err(e) => {
                log!(hal, Warn, "Timeout waiting for MCU reset state {want:x}");
                hw::ignore(hal, Wait::SerStep, Err::<(), Error>(e.into()));
                Ok(false)
            }
        }
    }

    /// `mt7915_stop_hardware()`: `mt7915_mcu_exit()` (restart into the
    /// ROM, wait for `FW_STATE_FW_DOWNLOAD`, hand the bands back to the
    /// firmware) and `mt7915_dma_cleanup()` (engines off with their logic
    /// reset, every ring dropped). No subsystem reset.
    pub(super) async fn ap_stop<H: Hal + ?Sized, M2: Mmio, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        tx: &mut TxRing<M2, D2>,
        rx: &mut RxRing<M2, D2>,
        band1: Option<&mut Band1<M2, D2>>,
    ) -> Result<()> {
        let gone = |r: &Result<()>| matches!(r, Err(Error::Gone));
        // MT76_STATE_MCU_RUNNING still holds: the restart goes to WA.
        let r = self.mcu_send(hal, Cmd::NIC_POWER_CTRL, &[1, 0, 0, 0]).await;
        if gone(&r) {
            return r;
        }
        // linux: mt7915_mcu_exit() ignores mt76_connac_mcu_restart().
        hw::ignore(hal, Wait::McuRing, r);
        self.set_mcu_running(false);
        let r = self.ap_fw_state(hal, fw_state::FW_DOWNLOAD).await;
        match r {
            Ok(()) => {
                let own = TopLpcr(0).with(TopLpcr::FW_OWN, 1).0;
                self.chip_write(ap_chip::top_lpcr_host_band(0), own);
                if self.detected.hif2.is_some() {
                    self.chip_write(ap_chip::top_lpcr_host_band(1), own);
                }
            }
            Err(Error::Gone) => return Err(Error::Gone),
            Err(e) => {
                log!(hal, Error, "Failed to exit mcu");
                hw::ignore(hal, Wait::FwState, Err::<(), Error>(e));
            }
        }
        self.ap_dma_disable(true)?;
        tx.flush(hal)?;
        self.flush_mcu(hal)?;
        let _ = rx.reset(hal)?;
        if let Some(b1) = band1 {
            b1.tx.flush(hal)?;
            let _ = b1.rx.reset(hal)?;
        }
        self.detected.band1 = false;
        Ok(())
    }
}
