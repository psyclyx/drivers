//! The transport before 22000 (7000, 8000, 9000): the host loads the
//! firmware section by section through the FH service channel, and
//! configures the RX DMA, the TX DMA channels and the scheduler itself.
//!
//! | Here | Linux |
//! |------|-------|
//! | `start_fw_gen1` | `iwl_trans_pcie_start_fw()`, then the op mode's alive wait, `iwl_trans_pcie_fw_alive()` and `iwl_init_paging()` |
//! | `nic_init` | `iwl_pcie_nic_init()` (`iwl_pcie_apm_init()`, `iwl_pcie_set_pwr()`, `iwl_pcie_rx_init()`, `iwl_pcie_tx_init()`) |
//! | `rx_init` | `iwl_pcie_rx_init()`: `iwl_pcie_rx_hw_init()` (single queue) or `iwl_pcie_rx_mq_hw_init()` (9000), then the restock |
//! | `tx_init` | `iwl_pcie_tx_init()`: FIFOs off, keep-warm buffer, the command queue's TFD ring, `SCD_GP_CTRL` |
//! | `load_given_ucode` | `iwl_pcie_load_given_ucode()` (7000), `iwl_pcie_load_given_ucode_8000()` |
//! | `load_section` / `load_chunk` | `iwl_pcie_load_section()`, `iwl_pcie_load_firmware_chunk()`, `iwl_pcie_load_firmware_chunk_fh()` |
//! | `tx_start` | `iwl_pcie_tx_start()`, `iwl_trans_ac_txq_enable()` for the command queue |
//! | `init_paging` | `iwl_init_paging()`: `iwl_save_fw_paging()`, `iwl_send_paging_cmd()` |
//! | `nic_config` | the op mode's `iwl_mvm_nic_config()` |
//! | [`Controller::disable_txq`] | `iwl_mvm_disable_txq()`'s `SCD_QUEUE_CFG`, `iwl_trans_pcie_txq_disable()` |
//! | [`Controller::enable_txq`] | `iwl_trans_pcie_txq_enable()` (`cfg == NULL`, DQA) + `iwl_mvm_enable_txq()`'s `SCD_QUEUE_CFG` |
//! | `tx_stop` | `iwl_pcie_tx_stop()`, `iwl_pcie_tx_stop_fh()` |
//!
//! Deviations, each deliberate:
//!
//! * Linux points every hardware queue's `FH_MEM_CBBC_QUEUE` at its TFD
//!   ring in `iwl_pcie_tx_init()`; the data queues here are the caller's
//!   values, so [`Controller::enable_txq`] writes the queue's register when
//!   it enables it (the command queue's is written at init, as in Linux).
//! * Sections pass through one bounce buffer in the caller's `dram`
//!   (Linux allocates one per section of `min(FH_MEM_TB_MAX_LENGTH, len)`).
//! * The `WFPM_GP2` read before its preset is a debug print in Linux; it
//!   is not made.

use hw::{BusAddr, DmaBuffer, Fence, Hal, Mmio, Reg, Sleep, wait};

use super::{Controller, Inbound, State};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::family::{Boot, CfgFlags, Family, RxFormat};
use crate::irq::{IntMode, Irq};
use crate::queue::txq::{TxQueue, scd_bc_offset, scd_bc_tables_bytes};
use crate::regs::{
    self, CSR_FH_INT_STATUS, CSR_FH_INT_TX_MASK, CSR_HW_IF_CONFIG_REG, CSR_HW_REV, CSR_INT,
    CSR_INT_COALESCING, CSR_INT_MASK, CSR_MAC_SHADOW_REG_CTRL, CSR_MSIX_FH_INT_CAUSES_AD,
    CSR_MSIX_FH_INT_MASK_AD, CSR_MSIX_HW_INT_CAUSES_AD, CSR_MSIX_HW_INT_MASK_AD, CSR_RESET,
    CSR_UCODE_DRV_GP1_CLR, CsrInt, CsrReset, FH_KW_MEM_ADDR_REG, FH_MEM_RCSR_CHNL0_CONFIG_REG,
    FH_MEM_RCSR_CHNL0_FLUSH_RB_REQ, FH_MEM_RCSR_CHNL0_RBDCB_WPTR, FH_MEM_RSSR_RX_STATUS_REG,
    FH_MEM_TB_MAX_LENGTH, FH_RSCSR_CHNL0_RBDCB_BASE_REG, FH_RSCSR_CHNL0_RDPTR,
    FH_RSCSR_CHNL0_STTS_WPTR_REG, FH_RSCSR_CHNL0_WPTR, FH_SRVC_CHNL, FH_SRVC_CHNL_SRAM_ADDR_REG,
    FH_TCSR_CHNL_NUM, FH_TCSR_CHNL_TX_BUF_STS_REG, FH_TCSR_CHNL_TX_CONFIG_REG, FH_TFDIB_CTRL0_REG,
    FH_TFDIB_CTRL1_REG, FH_TSSR_TX_STATUS_REG, FH_TX_CHICKEN_BITS_REG, FH_UCODE_LOAD_STATUS,
    HBUS_TARG_MEM_WADDR, HBUS_TARG_MEM_WDAT, HBUS_TARG_WRPTR, HwIfConfig, MsixFh, MsixHw,
    fh_mem_cbbc_queue, prph,
};
use crate::wire::alive::Alive;
use crate::wire::paging::{PAGING_BLOCK_SIZE, PagingLayout};
use crate::wire::rx::{legacy_rx_config, rfh_dma_config, rfh_gen_config};
use crate::wire::tfd::{TfdFormat, fits_36_bits};
use crate::wire::tlv::{FW_PAGING_SIZE, FwFile, Part, Section, UcodeType, align_up};
use crate::wire::txq::{
    IWL_FRAME_LIMIT, SCD_CFG_DISABLE_QUEUE, SCD_CFG_ENABLE_QUEUE, ScdTxqCfg, scd_bug_ssn,
};

/// `IWL_KW_SIZE`: the keep-warm buffer (the first 4 KiB of the boot
/// buffer before 22000).
pub const IWL_KW_SIZE: usize = 0x1000;
/// `IWL_UCODE_SECTION_MAX`: sections per CPU of an image (`struct fw_img`).
pub const IWL_UCODE_SECTION_MAX: usize = 16;
/// `IWL_MASK(0, 7)`: every TX FIFO active (`iwl_scd_activate_fifos()`).
const SCD_TXFACT_ALL: u32 = 0xff;

/// Where things go in the caller's firmware DMA memory before 22000.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct DramLayout {
    /// The paging blocks, at offset 0, if the file has a paging image.
    pub paging: Option<PagingLayout>,
    /// The bounce buffer's offset.
    pub bounce: usize,
    /// Bytes in all.
    pub total: usize,
}

/// The layout for image `ty` of `fw`; `None` on a paging size Linux's
/// parser would have refused, or overflow.
pub(super) fn dram_layout(fw: &FwFile<'_>, ty: UcodeType) -> Option<DramLayout> {
    // iwl_store_ucode_sec(): only the runtime images page.
    let size = match ty {
        UcodeType::Regular | UcodeType::RegularUsniffer => fw.info.paging_mem_size,
        UcodeType::Init | UcodeType::Wowlan => 0,
    };
    let paging = if size == 0 {
        None
    } else {
        Some(PagingLayout::new(size)?)
    };
    let bounce = paging.map_or(0, |l| l.host_bytes());
    let chunk = fw
        .image(ty)
        .chunks()
        .filter(|(p, _, _)| *p != Part::Paging)
        .map(|(_, _, s)| s.data.len().min(FH_MEM_TB_MAX_LENGTH))
        .max()
        .unwrap_or(0);
    let total = bounce.checked_add(align_up(chunk, IWL_KW_SIZE)?)?;
    Some(DramLayout {
        paging,
        bounce,
        total,
    })
}

/// `ucode_write_complete`: the service channel's end-of-TFD cause
/// (`CSR_INT_BIT_FH_TX`, or `MSIX_FH_INT_CAUSES_D2S_CH0_NUM`), read and
/// acknowledged as the interrupt handler would; a firmware or DMA error
/// ends the wait at once.
fn chunk_done<M: Mmio>(regs: &M, mode: IntMode) -> Option<Result<()>> {
    match mode {
        IntMode::Msi => {
            let inta: CsrInt = regs.read(CSR_INT);
            if inta.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            let irq = Irq {
                inta: inta.0,
                ..Irq::default()
            };
            if let Some(e) = irq.fw_error() {
                return Some(Err(Fault::FwError(e).into()));
            }
            if !inta.is_set(CsrInt::FH_TX) {
                return None;
            }
            regs.write(CSR_INT, CsrInt(1 << CsrInt::FH_TX.shift));
            regs.write(CSR_FH_INT_STATUS, CSR_FH_INT_TX_MASK);
            Some(Ok(()))
        }
        IntMode::MsiX => {
            let fh: MsixFh = regs.read(CSR_MSIX_FH_INT_CAUSES_AD);
            let hw: MsixHw = regs.read(CSR_MSIX_HW_INT_CAUSES_AD);
            if fh.is_all_ones() || hw.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            let irq = Irq {
                fh: fh.0,
                hw: hw.0,
                ..Irq::default()
            };
            if let Some(e) = irq.fw_error() {
                return Some(Err(Fault::FwError(e).into()));
            }
            if !fh.is_set(MsixFh::D2S_CH0) {
                return None;
            }
            regs.write(
                CSR_MSIX_FH_INT_CAUSES_AD,
                MsixFh(1 << MsixFh::D2S_CH0.shift),
            );
            Some(Ok(()))
        }
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Before 22000: where the scheduler's byte-count tables live (one
    /// coherent allocation of [`scd_bc_tables_bytes`], 1 KiB aligned, below
    /// 2^36; queue *q*'s 640 bytes at [`scd_bc_offset`]`(q)` are its
    /// [`TxQueue`]'s byte-count buffer). Needed before
    /// [`start_fw`](Self::start_fw); `Invalid::State` on 22000 and later,
    /// whose queues carry their own tables.
    pub fn set_byte_count_tables(&mut self, base: BusAddr) -> Result<()> {
        if !self.info.boot.host_loads() {
            return Err(Invalid::State.into());
        }
        if !base.is_aligned(1024) {
            return Err(Invalid::BufferMisaligned { align: 1024 }.into());
        }
        if !fits_36_bits(base.0, scd_bc_tables_bytes(self.cfg.mac) as u64) {
            return Err(Invalid::AddressBits {
                addr: base.0,
                bits: 36,
            }
            .into());
        }
        self.scd_bc = Some(base.0);
        Ok(())
    }

    // ------------------------------------------------------------------
    // Access helpers (`iwl_trans_write_direct32()` and friends)
    // ------------------------------------------------------------------

    /// `iwl_trans_write_direct32()`: a register write under NIC access.
    async fn write_direct<H: Sleep + hw::Diag + ?Sized>(
        &self,
        hal: &H,
        reg: Reg<u32>,
        v: u32,
    ) -> Result<()> {
        self.grab_nic_access(hal).await?;
        self.regs.write(reg, v);
        self.release_nic_access();
        Ok(())
    }

    /// `iwl_pcie_read_direct32()`: a register read under NIC access; all
    /// ones is a vanished device.
    async fn read_direct<H: Sleep + hw::Diag + ?Sized>(
        &self,
        hal: &H,
        reg: Reg<u32>,
    ) -> Result<u32> {
        self.grab_nic_access(hal).await?;
        let v: u32 = self.regs.read(reg);
        self.release_nic_access();
        if v == !0 {
            return Err(Error::Gone);
        }
        Ok(v)
    }

    /// `iwl_trans_read_prph()`.
    async fn read_prph<H: Sleep + hw::Diag + ?Sized>(&self, hal: &H, addr: u32) -> Result<u32> {
        self.grab_nic_access(hal).await?;
        let v = self.prph_read(addr);
        self.release_nic_access();
        if v == !0 {
            return Err(Error::Gone);
        }
        Ok(v)
    }

    /// `iwl_pcie_write_prph64_no_grab()`.
    fn prph_write64(&self, addr: u32, v: u64) {
        self.prph_write(addr, v as u32);
        self.prph_write(addr + 4, (v >> 32) as u32);
    }

    /// `iwl_trans_pcie_write_mem()`: `n` dwords of device memory from
    /// `addr`, the *i*th being `word(i)`.
    async fn write_mem<H: Sleep + hw::Diag + ?Sized>(
        &self,
        hal: &H,
        addr: u32,
        n: u32,
        word: impl Fn(u32) -> u32,
    ) -> Result<()> {
        self.grab_nic_access(hal).await?;
        self.regs.write(HBUS_TARG_MEM_WADDR, addr);
        for i in 0..n {
            self.regs.write(HBUS_TARG_MEM_WDAT, word(i));
        }
        self.release_nic_access();
        Ok(())
    }

    // ------------------------------------------------------------------
    // Start
    // ------------------------------------------------------------------

    /// `iwl_trans_pcie_start_fw()`, the alive wait, `iwl_trans_pcie_fw_alive()`
    /// and the paging hand-off.
    pub(super) async fn start_fw_gen1<H, D2, F>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        dram: &mut D2,
        deliver: &mut F,
    ) -> Result<Alive>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Inbound<'_, D>),
    {
        let bc = self.scd_bc.ok_or(Invalid::NoByteCountTables)?;
        let layout = dram_layout(fw, ty).ok_or(Invalid::Paging {
            size: fw.info.paging_mem_size,
        })?;
        let img = fw.image(ty);
        let (l, u, p) = img.counts();
        if img.is_empty() || l > IWL_UCODE_SECTION_MAX || u > IWL_UCODE_SECTION_MAX {
            return Err(Invalid::Image {
                lmac: l as u16,
                umac: u as u16,
                paging: p as u16,
            }
            .into());
        }
        if dram.len() < layout.total {
            return Err(Invalid::BufferTooSmall {
                need: layout.total,
                have: dram.len(),
            }
            .into());
        }
        if !dram.bus_addr().is_aligned(FW_PAGING_SIZE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: u64::from(FW_PAGING_SIZE),
            }
            .into());
        }
        if !fits_36_bits(dram.bus_addr().0, layout.total as u64) {
            return Err(Invalid::AddressBits {
                addr: dram.bus_addr().0,
                bits: 36,
            }
            .into());
        }

        // linux: "This may fail if AMT took ownership of the device"
        self.prepare_card_hw(hal).await?;
        self.enable_rfkill_int();
        self.regs.write(CSR_INT, CsrInt(!0));
        self.disable_interrupts();
        if self.check_rfkill()? && !self.cfg.run_in_rfkill {
            return Err(Fault::RfKill.into());
        }
        // make sure rfkill handshake bits are cleared
        self.regs
            .write(CSR_UCODE_DRV_GP1_CLR, regs::CSR_UCODE_SW_BIT_RFKILL);
        self.regs.write(
            CSR_UCODE_DRV_GP1_CLR,
            regs::CSR_UCODE_DRV_GP1_BIT_CMD_BLOCKED,
        );
        // clear (again), then enable host interrupts
        self.regs.write(CSR_INT, CsrInt(!0));
        self.detected.alive = None;
        self.detected.fw_error = None;
        self.detected.scd_base = None;
        // The reset handshake is the gen2 stop's.
        self.detected.reset_handshake = false;
        self.nic_init(hal, fw.info.phy_config).await?;

        // "we load the firmware and don't want to be interrupted, even by
        // the RF-Kill interrupt (hence mask all the interrupt besides the
        // FH_TX interrupt which is needed to load the firmware)"
        self.enable_fw_load_int_gen1();
        // really make sure rfkill handshake bits are cleared
        self.regs
            .write(CSR_UCODE_DRV_GP1_CLR, regs::CSR_UCODE_SW_BIT_RFKILL);
        self.regs
            .write(CSR_UCODE_DRV_GP1_CLR, regs::CSR_UCODE_SW_BIT_RFKILL);
        hw::lifecycle::enter(hal, &mut self.state, State::Booting);
        if self.info.boot == Boot::SecureSectionLoad {
            self.load_given_ucode_8000(hal, fw, ty, dram, layout.bounce)
                .await?;
        } else {
            self.load_given_ucode(hal, fw, ty, dram, layout.bounce)
                .await?;
        }
        // re-check RF-Kill state since we may have missed the interrupt
        if self.check_rfkill()? && !self.cfg.run_in_rfkill {
            return Err(Fault::RfKill.into());
        }

        let alive = self.wait_alive(hal, fw, deliver).await?;
        self.take_alive(fw, alive)?;
        // iwl_trans_pcie_fw_alive(): the ICT table is the caller's to reset
        // and enable now (Controller::enable_ict), then the scheduler.
        self.tx_start(hal, bc).await?;
        hw::lifecycle::enter(hal, &mut self.state, State::Running);
        if let Some(p) = layout.paging {
            self.init_paging(hal, fw, ty, dram, p, deliver).await?;
        }
        self.check_rfkill()?;
        Ok(alive)
    }

    /// `iwl_enable_fw_load_int()`: only the service channel's cause.
    fn enable_fw_load_int_gen1(&self) {
        match self.cfg.int_mode {
            IntMode::Msi => self
                .regs
                .write(CSR_INT_MASK, CsrInt(1 << CsrInt::FH_TX.shift)),
            IntMode::MsiX => {
                self.regs
                    .write(CSR_MSIX_HW_INT_MASK_AD, MsixHw(self.hw_init_mask));
                // iwl_enable_fh_int_msk_msix(MSIX_FH_INT_CAUSES_D2S_CH0_NUM)
                self.regs.write(
                    CSR_MSIX_FH_INT_MASK_AD,
                    MsixFh(!(1 << MsixFh::D2S_CH0.shift)),
                );
            }
        }
    }

    /// `iwl_pcie_nic_init()`.
    async fn nic_init<H: Hal + ?Sized>(&mut self, hal: &H, phy_config: Option<u32>) -> Result<()> {
        self.apm_init(hal).await?;
        // iwl_pcie_set_pwr(trans, false): power from VMAIN.
        if !self.cfg.mac.has(CfgFlags::APMG_NOT_SUPPORTED) {
            self.modify_prph(hal, prph::APMG_PS_CTRL_REG, |v| {
                (v & !prph::APMG_PS_CTRL_MSK_PWR_SRC) | prph::APMG_PS_CTRL_VAL_PWR_SRC_VMAIN
            })
            .await?;
        }
        self.nic_config(hal, phy_config).await?;
        self.rx_init(hal).await?;
        self.tx_init(hal).await?;
        if self.cfg.mac.has(CfgFlags::SHADOW_REG) {
            // enable shadow regs in HW
            self.set_bits(CSR_MAC_SHADOW_REG_CTRL, regs::CSR_MAC_SHADOW_REG_CTRL_ALL);
        }
        Ok(())
    }

    /// `iwl_op_mode_nic_config()` (`iwl_mvm_nic_config()`): the MAC step and
    /// the radio the firmware file was made for (`phy_config`), where the
    /// firmware reads them, and on a 7000 the workaround for an early power
    /// off. Linux's op mode does it from here too; a firmware file without
    /// a `PHY_SKU` leaves the register alone.
    async fn nic_config<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        phy_config: Option<u32>,
    ) -> Result<()> {
        let Some(phy) = phy_config else {
            return Ok(());
        };
        let hw_rev: u32 = self.regs.read32(CSR_HW_REV.offset);
        let old: HwIfConfig = self.regs.read(CSR_HW_IF_CONFIG_REG);
        if old.is_all_ones() {
            return Err(Error::Gone);
        }
        // "Bits 7-8 of CSR in 8000 HW family and higher set the ADC
        // sampling, and shouldn't be set to any non-zero value."
        let si = u32::from(self.cfg.mac.family < Family::F8000);
        let new = old
            .with(HwIfConfig::MAC_STEP_DASH, hw_rev & 0xf)
            .with(HwIfConfig::PHY_TYPE, phy & 0x3)
            .with(HwIfConfig::PHY_STEP, (phy >> 2) & 0x3)
            .with(HwIfConfig::PHY_DASH, (phy >> 4) & 0x3)
            .with(HwIfConfig::RADIO_SI, si)
            .with(HwIfConfig::MAC_SI, 0);
        self.regs.write(CSR_HW_IF_CONFIG_REG, new);
        // "W/A : NIC is stuck in a reset state after Early PCIe power off"
        if !self.cfg.mac.has(CfgFlags::APMG_NOT_SUPPORTED) {
            self.modify_prph(hal, prph::APMG_PS_CTRL_REG, |v| {
                v | prph::APMG_PS_CTRL_EARLY_PWR_OFF_RESET_DIS
            })
            .await?;
        }
        Ok(())
    }

    /// `iwl_pcie_rx_init()`: empty the queue, point the RX DMA at it, post
    /// every RB and tell the device.
    async fn rx_init<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.rxq.reset();
        hal.fence(Fence::DmaWrite);
        let free = self.rxq.free_addr();
        let status = self.rxq.status_addr();
        if self.info.rx == RxFormat::Legacy {
            // iwl_pcie_rx_hw_init()
            let config = legacy_rx_config(self.cfg.rb_size).ok_or(Invalid::State)?;
            self.grab_nic_access(hal).await?;
            // Stop Rx DMA
            self.regs.write(FH_MEM_RCSR_CHNL0_CONFIG_REG, 0);
            // reset and flush pointers
            self.regs.write(FH_MEM_RCSR_CHNL0_RBDCB_WPTR, 0);
            self.regs.write(FH_MEM_RCSR_CHNL0_FLUSH_RB_REQ, 0);
            self.regs.write(FH_RSCSR_CHNL0_RDPTR, 0);
            // Reset driver's Rx queue write index
            self.regs.write(FH_RSCSR_CHNL0_WPTR, 0);
            // Tell device where to find RBD circular buffer in DRAM
            self.regs
                .write(FH_RSCSR_CHNL0_RBDCB_BASE_REG, (free >> 8) as u32);
            // Tell device where in DRAM to update its Rx status
            self.regs
                .write(FH_RSCSR_CHNL0_STTS_WPTR_REG, (status >> 4) as u32);
            self.regs.write(FH_MEM_RCSR_CHNL0_CONFIG_REG, config);
            self.release_nic_access();
        } else {
            // iwl_pcie_rx_mq_hw_init()
            let used = self.rxq.used_addr();
            self.grab_nic_access(hal).await?;
            // Stop Rx DMA
            self.prph_write(prph::RFH_RXF_DMA_CFG, 0);
            // disable free amd used rx queue operation
            self.prph_write(prph::RFH_RXF_RXQ_ACTIVE, 0);
            self.prph_write64(prph::RFH_Q0_FRBDCB_BA_LSB, free);
            self.prph_write64(prph::RFH_Q0_URBDCB_BA_LSB, used);
            self.prph_write64(prph::RFH_Q0_URBD_STTS_WPTR_LSB, status);
            // Reset device indice tables
            self.prph_write(prph::RFH_Q0_FRBDCB_WIDX, 0);
            self.prph_write(prph::RFH_Q0_FRBDCB_RIDX, 0);
            self.prph_write(prph::RFH_Q0_URBDCB_WIDX, 0);
            self.prph_write(
                prph::RFH_RXF_DMA_CFG,
                rfh_dma_config(self.cfg.rb_size, self.rxq.size()),
            );
            self.prph_write(
                prph::RFH_GEN_CFG,
                rfh_gen_config(self.cfg.mac.has(CfgFlags::INTEGRATED)),
            );
            // Enable the relevant rx queues: free (bit 0) and used (bit 16).
            self.prph_write(prph::RFH_RXF_RXQ_ACTIVE, 1 | (1 << 16));
            self.release_nic_access();
        }
        // Set interrupt coalescing timer to default (2048 usecs)
        self.regs
            .write(CSR_INT_COALESCING, regs::IWL_HOST_INT_TIMEOUT_DEF);
        let door = self.rx_doorbell();
        self.rxq.restock(hal, &self.regs, door);
        Ok(())
    }

    /// `iwl_pcie_tx_init()`.
    async fn tx_init<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.cmdq.reset();
        self.boot.zero(0, IWL_KW_SIZE);
        self.boot.sync_for_device(0, IWL_KW_SIZE);
        hal.fence(Fence::DmaWrite);
        // Turn off all Tx DMA fifos
        self.write_prph(hal, prph::SCD_TXFACT, 0).await?;
        // Tell NIC where to find the "keep warm" buffer
        self.write_direct(
            hal,
            FH_KW_MEM_ADDR_REG,
            (self.boot.bus_addr().0 >> 4) as u32,
        )
        .await?;
        // the command queue's TFD ring
        let q = u16::from(self.cfg.cmd_queue);
        let cbbc = fh_mem_cbbc_queue(q).ok_or(Invalid::TxQueue(q))?;
        self.write_direct(hal, cbbc, (self.cmdq.bus_addr().0 >> 8) as u32)
            .await?;
        self.modify_prph(hal, prph::SCD_GP_CTRL, |v| {
            v | prph::SCD_GP_CTRL_AUTO_ACTIVE_MODE
        })
        .await?;
        if self.cfg.mac.base.num_of_queues > 20 {
            self.modify_prph(hal, prph::SCD_GP_CTRL, |v| {
                v | prph::SCD_GP_CTRL_ENABLE_31_QUEUES
            })
            .await?;
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // The firmware image
    // ------------------------------------------------------------------

    /// `iwl_pcie_load_given_ucode()` (7000): CPU1's sections, CPU2's (after
    /// naming its header address) on a dual-CPU image, then the CPU is
    /// released from reset.
    async fn load_given_ucode<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        dram: &mut D2,
        bounce: usize,
    ) -> Result<()> {
        self.load_cpu_sections(hal, fw, ty, Part::Lmac, None, dram, bounce)
            .await?;
        if fw.info.dual_cpus {
            // set CPU2 header address
            self.write_prph(
                hal,
                prph::LMPM_SECURE_UCODE_LOAD_CPU2_HDR_ADDR,
                prph::LMPM_SECURE_CPU2_HDR_MEM_SPACE,
            )
            .await?;
            self.load_cpu_sections(hal, fw, ty, Part::Umac, None, dram, bounce)
                .await?;
        }
        self.enable_interrupts();
        // release CPU reset
        self.regs.write(CSR_RESET, CsrReset(0));
        Ok(())
    }

    /// `iwl_pcie_load_given_ucode_8000()`: preset `WFPM_GP2`, release the
    /// CPU into its secure loader, then CPU1's and CPU2's sections with the
    /// load-status handshake.
    async fn load_given_ucode_8000<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        dram: &mut D2,
        bounce: usize,
    ) -> Result<()> {
        // "Set default value. On resume reading the values that were
        // zeored can provide debug data on the resume flow."
        self.write_prph(hal, prph::WFPM_GP2, 0x0101_0101).await?;
        // configure the ucode to be ready to get the secured image
        self.write_prph(hal, prph::RELEASE_CPU_RESET, prph::RELEASE_CPU_RESET_BIT)
            .await?;
        self.load_cpu_sections(hal, fw, ty, Part::Lmac, Some(0), dram, bounce)
            .await?;
        self.load_cpu_sections(hal, fw, ty, Part::Umac, Some(16), dram, bounce)
            .await
    }

    /// `iwl_pcie_load_cpu_sections()` / `_8000()`: every section of one
    /// CPU (`part`). With `secure` (the status shift: 0 for CPU1, 16 for
    /// CPU2) each loaded section adds its bit to `FH_UCODE_LOAD_STATUS`,
    /// and the CPU's sections end with all of its bits set.
    #[allow(clippy::too_many_arguments)]
    async fn load_cpu_sections<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        part: Part,
        secure: Option<u32>,
        dram: &mut D2,
        bounce: usize,
    ) -> Result<()> {
        let mut sec_num: u32 = 1;
        for (i, (p, _, sec)) in fw.image(ty).chunks().enumerate() {
            if p != part {
                continue;
            }
            self.load_section(hal, i as u8, sec, dram, bounce).await?;
            if let Some(shift) = secure {
                // "Notify ucode of loaded section number and status"
                let v = self.read_direct(hal, FH_UCODE_LOAD_STATUS).await?;
                self.write_direct(hal, FH_UCODE_LOAD_STATUS, v | (sec_num << shift))
                    .await?;
                sec_num = (sec_num << 1) | 1;
            }
        }
        if let Some(shift) = secure {
            self.enable_interrupts();
            let done = if shift == 0 { 0xFFFF } else { 0xFFFF_FFFF };
            self.write_direct(hal, FH_UCODE_LOAD_STATUS, done).await?;
        }
        Ok(())
    }

    /// `iwl_pcie_load_section()`: the section in chunks of at most
    /// `FH_MEM_TB_MAX_LENGTH`, each copied to the bounce buffer and pushed
    /// to device memory at the section's offset; chunks in the extended
    /// address space need `LMPM_CHICK_EXTENDED_ADDR_SPACE` meanwhile.
    async fn load_section<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        num: u8,
        sec: Section<'_>,
        dram: &mut D2,
        bounce: usize,
    ) -> Result<()> {
        let len = sec.data.len();
        let chunk = len.min(FH_MEM_TB_MAX_LENGTH);
        let phys = dram.bus_addr().0 + bounce as u64;
        let mut off = 0;
        while off < len {
            let n = chunk.min(len - off);
            let dst = sec.offset.wrapping_add(off as u32);
            let ext =
                (prph::IWL_FW_MEM_EXTENDED_START..=prph::IWL_FW_MEM_EXTENDED_END).contains(&dst);
            if ext {
                self.modify_prph(hal, prph::LMPM_CHICK, |v| {
                    v | prph::LMPM_CHICK_EXTENDED_ADDR_SPACE
                })
                .await?;
            }
            dram.write_bytes(bounce, &sec.data[off..off + n]);
            dram.sync_for_device(bounce, n);
            hal.fence(Fence::DmaWrite);
            let r = self.load_chunk(hal, num, dst, phys, n as u32).await;
            if ext {
                let c = self
                    .modify_prph(hal, prph::LMPM_CHICK, |v| {
                        v & !prph::LMPM_CHICK_EXTENDED_ADDR_SPACE
                    })
                    .await;
                r?;
                c?;
            } else {
                r?;
            }
            off += n;
        }
        Ok(())
    }

    /// `iwl_pcie_load_firmware_chunk()`: program the service channel to
    /// move `len` bytes from `phys` to device address `dst`, then wait for
    /// its end-of-TFD cause.
    async fn load_chunk<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        num: u8,
        dst: u32,
        phys: u64,
        len: u32,
    ) -> Result<()> {
        let ch = FH_SRVC_CHNL;
        self.grab_nic_access(hal).await?;
        // iwl_pcie_load_firmware_chunk_fh()
        self.regs.write(
            FH_TCSR_CHNL_TX_CONFIG_REG.at(ch, 0x20),
            regs::FH_TCSR_TX_CONFIG_REG_VAL_DMA_CHNL_PAUSE,
        );
        self.regs.write(FH_SRVC_CHNL_SRAM_ADDR_REG, dst);
        self.regs.write(FH_TFDIB_CTRL0_REG.at(ch, 8), phys as u32);
        self.regs.write(
            FH_TFDIB_CTRL1_REG.at(ch, 8),
            ((((phys >> 32) & 0xF) as u32) << regs::FH_MEM_TFDIB_REG1_ADDR_BITSHIFT) | len,
        );
        self.regs.write(
            FH_TCSR_CHNL_TX_BUF_STS_REG.at(ch, 0x20),
            (1 << regs::FH_TCSR_CHNL_TX_BUF_STS_REG_POS_TB_NUM)
                | (1 << regs::FH_TCSR_CHNL_TX_BUF_STS_REG_POS_TB_IDX)
                | regs::FH_TCSR_CHNL_TX_BUF_STS_REG_VAL_TFDB_VALID,
        );
        self.regs.write(
            FH_TCSR_CHNL_TX_CONFIG_REG.at(ch, 0x20),
            regs::FH_TCSR_TX_CONFIG_REG_VAL_DMA_CHNL_ENABLE
                | regs::FH_TCSR_TX_CONFIG_REG_VAL_DMA_CREDIT_DISABLE
                | regs::FH_TCSR_TX_CONFIG_REG_VAL_CIRQ_HOST_ENDTFD,
        );
        self.release_nic_access();
        let (regs, mode) = (&self.regs, self.cfg.int_mode);
        wait::until(
            hal,
            Wait::FwChunk { section: num },
            self.cfg.timeouts.fw_chunk,
            || chunk_done(regs, mode),
        )
        .await?
    }

    // ------------------------------------------------------------------
    // Alive
    // ------------------------------------------------------------------

    /// `iwl_pcie_tx_start()`: clear the scheduler's context, point it at
    /// the byte-count tables, start the command queue on its FIFO, turn on
    /// the FIFOs and the TX DMA channels.
    async fn tx_start<H: Hal + ?Sized>(&mut self, hal: &H, bc: u64) -> Result<()> {
        let nq = u32::from(self.cfg.mac.base.num_of_queues);
        let base = self.read_prph(hal, prph::SCD_SRAM_BASE_ADDR).await?;
        self.detected.scd_base = Some(base);
        // reset context data, TX status and translation data
        let clear = (prph::scd_trans_tbl_offset_queue(nq) - prph::SCD_CONTEXT_MEM_LOWER_BOUND) / 4;
        self.write_mem(hal, base + prph::SCD_CONTEXT_MEM_LOWER_BOUND, clear, |_| 0)
            .await?;
        self.write_prph(hal, prph::SCD_DRAM_BASE_ADDR, (bc >> 10) as u32)
            .await?;
        self.cmd_queue_enable(hal, base).await?;
        // Activate all Tx DMA/FIFO channels
        self.write_prph(hal, prph::SCD_TXFACT, SCD_TXFACT_ALL)
            .await?;
        // Enable DMA channel
        for ch in 0..FH_TCSR_CHNL_NUM {
            self.write_direct(
                hal,
                FH_TCSR_CHNL_TX_CONFIG_REG.at(ch, 0x20),
                regs::FH_TCSR_TX_CONFIG_REG_VAL_DMA_CHNL_ENABLE
                    | regs::FH_TCSR_TX_CONFIG_REG_VAL_DMA_CREDIT_ENABLE,
            )
            .await?;
        }
        // Update FH chicken bits
        let v = self.read_direct(hal, FH_TX_CHICKEN_BITS_REG).await?;
        self.write_direct(
            hal,
            FH_TX_CHICKEN_BITS_REG,
            v | regs::FH_TX_CHICKEN_BITS_SCD_AUTO_RETRY_EN,
        )
        .await?;
        if self.info.tx_start_l1_active {
            // Enable L1-Active
            self.modify_prph(hal, prph::APMG_PCIDEV_STT_REG, |v| {
                v & !prph::APMG_PCIDEV_STT_VAL_L1_ACT_DIS
            })
            .await?;
        }
        Ok(())
    }

    /// `iwl_trans_ac_txq_enable()` of the command queue: the scheduler
    /// configuration `iwl_trans_pcie_txq_enable()` does with a `cfg`.
    async fn cmd_queue_enable<H: Hal + ?Sized>(&mut self, hal: &H, scd: u32) -> Result<()> {
        let q = u32::from(self.cfg.cmd_queue);
        let fifo = u32::from(self.cfg.cmd_fifo);
        let limit = u32::from(IWL_FRAME_LIMIT);
        // "Disable the scheduler prior configuring the cmd queue"
        if self.cfg.scd_set_active {
            self.write_prph(hal, prph::SCD_EN_CTRL, 0).await?;
        }
        // "Stop this Tx queue before configuring it"
        self.write_prph(
            hal,
            prph::scd_queue_status_bits(q),
            1 << prph::SCD_QUEUE_STTS_REG_POS_SCD_ACT_EN,
        )
        .await?;
        // not a chain-building queue; aggregation off
        self.modify_prph(hal, prph::SCD_AGGR_SEL, |v| v & !(1 << q))
            .await?;
        // "ssn = txq->read_ptr": the first TFD at the start sequence number.
        let ssn = self.cmdq.pointers().read() & 0xff;
        self.cmdq.restore(ssn, ssn);
        self.write_direct(hal, HBUS_TARG_WRPTR, ssn | (q << 8))
            .await?;
        self.write_prph(hal, prph::scd_queue_rdptr(q), ssn).await?;
        // Set up Tx window size and frame limit for this queue
        let ctx = scd + prph::scd_context_queue_offset(q);
        self.write_mem(hal, ctx, 1, |_| 0).await?;
        self.write_mem(hal, ctx + 4, 1, |_| prph::scd_queue_ctx_reg2(limit, limit))
            .await?;
        // Set up status area in SRAM, map to Tx DMA/FIFO, activate
        self.write_prph(
            hal,
            prph::scd_queue_status_bits(q),
            (1 << prph::SCD_QUEUE_STTS_REG_POS_ACTIVE)
                | (fifo << prph::SCD_QUEUE_STTS_REG_POS_TXF)
                | (1 << prph::SCD_QUEUE_STTS_REG_POS_WSL)
                | prph::SCD_QUEUE_STTS_REG_MSK,
        )
        .await?;
        // enable the scheduler for this queue (only)
        if self.cfg.scd_set_active {
            self.write_prph(hal, prph::SCD_EN_CTRL, 1 << q).await?;
        }
        Ok(())
    }

    /// `iwl_init_paging()`: copy the CSS and the paging image into 4 KiB +
    /// 32 KiB blocks at the start of `dram` and name them in
    /// `FW_PAGING_BLOCK_CMD`.
    async fn init_paging<H, D2, F>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        dram: &mut D2,
        layout: PagingLayout,
        deliver: &mut F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Inbound<'_, D>),
    {
        let size = fw.info.paging_mem_size;
        let bad = Invalid::Paging { size };
        // "CPU2 paging CSS, CPU2 paging image": the two sections after the
        // paging separator.
        let image = fw.image(ty);
        let mut secs = image
            .chunks()
            .filter(|(p, _, _)| *p == Part::Paging)
            .map(|(_, _, s)| s);
        let (Some(css), Some(img)) = (secs.next(), secs.next()) else {
            return Err(bad.into());
        };
        if css.data.len() > FW_PAGING_SIZE as usize || !layout.image_fits(img.data.len()) {
            return Err(bad.into());
        }
        dram.write_bytes(0, css.data);
        let mut from = 0;
        for i in 1..=layout.blocks {
            let n = layout.block_len(i);
            dram.write_bytes(PagingLayout::block_offset(i), &img.data[from..from + n]);
            from += PAGING_BLOCK_SIZE as usize;
        }
        dram.sync_for_device(0, layout.host_bytes());
        let cmd = layout.encode_cmd(dram.bus_addr().0);
        let mut resp = [0u8; 64];
        self.send_cmd(hal, PagingLayout::cmd_id(), &cmd, &mut resp, &mut *deliver)
            .await?;
        Ok(())
    }

    // ------------------------------------------------------------------
    // Data queues
    // ------------------------------------------------------------------

    /// Before 22000: start hardware queue `cfg.scd_queue` over `txq`
    /// (`iwl_trans_pcie_txq_enable()` without a scheduler configuration,
    /// as `iwlmvm`'s DQA does) and tell the firmware's scheduler about it
    /// (`iwl_mvm_enable_txq()`'s `SCD_QUEUE_CFG` with `cfg`'s station, TID,
    /// FIFO, window and aggregation). Returns the sequence number the queue
    /// starts at: `cfg.ssn`, or one more on 7000/8000 when the scheduler
    /// would get stuck (`scd_bug`).
    ///
    /// `txq`'s byte-count buffer must be the queue's 640 bytes of the
    /// tables given to [`set_byte_count_tables`](Self::set_byte_count_tables).
    pub async fn enable_txq<H, M2, D2, F>(
        &mut self,
        hal: &H,
        txq: &mut TxQueue<M2, D2>,
        cfg: ScdTxqCfg,
        deliver: F,
    ) -> Result<u16>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Inbound<'_, D>),
    {
        if self.state != State::Running || !self.info.boot.host_loads() {
            return Err(Invalid::State.into());
        }
        let qid = u16::from(cfg.scd_queue);
        let base = self.scd_bc.ok_or(Invalid::NoByteCountTables)?;
        let (tfdq, bc) = txq.addresses();
        let cbbc = fh_mem_cbbc_queue(qid);
        if qid >= self.cfg.mac.base.num_of_queues
            || qid == u16::from(self.cfg.cmd_queue)
            || txq.format() != TfdFormat::Gen1
            || bc != base + scd_bc_offset(qid) as u64
        {
            return Err(Invalid::TxQueue(qid).into());
        }
        let Some(cbbc) = cbbc else {
            return Err(Invalid::TxQueue(qid).into());
        };
        txq.reset();
        hal.fence(Fence::DmaWrite);
        // iwl_pcie_tx_init()'s "Circular buffer (TFD queue in DRAM) physical
        // base address" for this queue.
        self.write_direct(hal, cbbc, (tfdq >> 8) as u32).await?;
        // iwl_trans_pcie_txq_enable(trans, qid, ssn, NULL, ..)
        let (ssn, _) = scd_bug_ssn(self.cfg.mac.has(CfgFlags::MQ_RX), cfg.ssn, 0);
        txq.activate(qid, ssn);
        // "Place first TFD at index corresponding to start sequence number"
        self.write_direct(
            hal,
            HBUS_TARG_WRPTR,
            u32::from(ssn & 0xff) | (u32::from(qid) << 8),
        )
        .await?;
        let cmd = ScdTxqCfg {
            action: SCD_CFG_ENABLE_QUEUE,
            ssn,
            ..cfg
        }
        .encode();
        let mut resp = [0u8; 16];
        self.send_cmd(hal, ScdTxqCfg::id(), &cmd, &mut resp, deliver)
            .await?;
        Ok(ssn)
    }

    /// Before 22000: take hardware queue `txq` out of service
    /// (`iwl_mvm_disable_txq()`: `iwl_trans_pcie_txq_disable()` without the
    /// scheduler, which is the firmware's, then `SCD_QUEUE_CFG` with
    /// `SCD_CFG_DISABLE_QUEUE`) for the station and TID it was enabled
    /// with. Frames still in flight are forgotten: once this returns the
    /// device reads the queue no more and their buffers are the caller's.
    pub async fn disable_txq<H, M2, D2, F>(
        &mut self,
        hal: &H,
        txq: &mut TxQueue<M2, D2>,
        sta_id: u8,
        tid: u8,
        deliver: F,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Inbound<'_, D>),
    {
        let Some(qid) = txq.qid() else {
            return Ok(());
        };
        if self.state != State::Running || !self.info.boot.host_loads() {
            return Err(Invalid::State.into());
        }
        let cmd = ScdTxqCfg {
            sta_id,
            tid,
            scd_queue: qid as u8,
            action: SCD_CFG_DISABLE_QUEUE,
            aggregate: false,
            tx_fifo: 0,
            window: 0,
            ssn: 0,
        }
        .encode();
        let mut resp = [0u8; 16];
        let r = self
            .send_cmd(hal, ScdTxqCfg::id(), &cmd, &mut resp, deliver)
            .await;
        txq.reset();
        r.map(|_| ())
    }

    // ------------------------------------------------------------------
    // Stop
    // ------------------------------------------------------------------

    /// `iwl_pcie_tx_stop()`: FIFOs off, then `iwl_pcie_tx_stop_fh()`: each
    /// TX DMA channel off and waited idle (under access).
    pub(super) async fn tx_stop<H: Hal + ?Sized>(&self, hal: &H) -> Result<()> {
        self.write_prph(hal, prph::SCD_TXFACT, 0).await?;
        self.grab_nic_access(hal).await?;
        let mut mask = 0;
        for ch in 0..FH_TCSR_CHNL_NUM {
            self.regs.write(FH_TCSR_CHNL_TX_CONFIG_REG.at(ch, 0x20), 0);
            mask |= regs::fh_tssr_tx_status_chnl_idle(ch);
        }
        let regs = &self.regs;
        let r = wait::until(hal, Wait::TxDmaIdle, self.cfg.timeouts.tx_dma_idle, || {
            let v: u32 = regs.read(FH_TSSR_TX_STATUS_REG);
            if v == !0 {
                return Some(Err(Error::Gone));
            }
            (v & mask == mask).then_some(Ok(()))
        })
        .await;
        self.release_nic_access();
        r?
    }

    /// `iwl_pcie_rx_stop()` of the single queue: the channel off, then
    /// `iwl_pcie_poll_direct_bit()` for `CHNL_IDLE`.
    pub(super) async fn rx_stop_legacy<H: Sleep + hw::Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        self.write_direct(hal, FH_MEM_RCSR_CHNL0_CONFIG_REG, 0)
            .await?;
        self.grab_nic_access(hal).await?;
        let regs = &self.regs;
        let r = wait::until(hal, Wait::RxDmaIdle, self.cfg.timeouts.rx_dma_idle, || {
            let v: u32 = regs.read(FH_MEM_RSSR_RX_STATUS_REG);
            if v == !0 {
                return Some(Err(Error::Gone));
            }
            (v & regs::FH_RSSR_CHNL0_RX_STATUS_CHNL_IDLE != 0).then_some(Ok(()))
        })
        .await;
        self.release_nic_access();
        r?
    }
}
