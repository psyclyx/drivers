//! The control path: NIC ownership and power-up, firmware hand-off to the
//! ROM, the alive wait, the host command channel, firmware errors and the
//! stop path.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `iwl_pci_probe()` up to the first write (`CSR_HW_REV`, `CSR_HW_RF_ID`) |
//! | [`Controller::init_pci`] | `iwl_pcie_apm_config()`'s configuration-space reads |
//! | [`Controller::prepare_card_hw`] | `iwl_pcie_prepare_card_hw()`, `iwl_pcie_set_hw_ready()` |
//! | [`Controller::start_hw`] | `_iwl_trans_pcie_start_hw()` (`iwl_trans_pcie_clear_persistence_bit()`, `iwl_trans_pcie_sw_reset()`, `iwl_pcie_gen2_force_power_gating()`, `iwl_pcie_apm_init()`, `iwl_pcie_init_msix()`) |
//! | [`Controller::start_fw`] (before 22000: `ctrl/gen1.rs`) | `iwl_trans_pcie_start_fw()` (`iwl_pcie_nic_init()`, `iwl_pcie_load_given_ucode()` / `_8000()`), `iwl_trans_pcie_fw_alive()` (`iwl_pcie_tx_start()`), `iwl_init_paging()`; from 22000 `iwl_trans_pcie_gen2_start_fw()` (`iwl_pcie_gen2_nic_init()`, `iwl_pcie_ctxt_info_init()` / `_v2_alloc()` + `_kick()`, `iwl_pcie_set_ltr()`, `iwl_pcie_spin_for_iml()`), the op mode's alive wait (`iwl_alive_fn()`), `iwl_trans_pcie_gen2_fw_alive()` |
//! | [`Controller::submit_cmd`] / [`poll`](Controller::poll) / [`send_cmd`](Controller::send_cmd) | `iwl_pcie_gen2_enqueue_hcmd()` / `iwl_pcie_enqueue_hcmd()` (`iwl_pcie_set_cmd_in_flight()`), `iwl_pcie_rx_handle()`, `iwl_pcie_hcmd_complete()`, `iwl_trans_pcie_send_hcmd_sync()` |
//! | [`Controller::alloc_txq`] | `iwl_txq_dyn_alloc()` |
//! | [`Controller::enable_txq`], [`Controller::set_byte_count_tables`] | `iwl_trans_pcie_txq_enable()` + `iwl_mvm_enable_txq()`, `iwl_pcie_tx_alloc()`'s `scd_bc_tbls` |
//! | [`Controller::on_irq`] | the bottom halves of `iwl_pcie_irq_handler()` / `iwl_pcie_irq_msix_handler()` |
//! | [`Controller::read_error_dump`] | `iwl_fwrt_dump_error_logs()` (LMAC, UMAC, IML) |
//! | [`Controller::sync_nmi`] | `iwl_trans_pcie_sync_nmi()`, `iwl_trans_force_nmi()` |
//! | [`Controller::escalation`] | `iwl_trans_determine_restart_mode()` |
//! | [`Controller::stop_device`] | `_iwl_trans_pcie_gen2_stop_device()` (`_iwl_trans_pcie_fw_reset_handshake()`, `iwl_pcie_rx_stop()`, `iwl_pcie_gen2_apm_stop()`); before 22000 `_iwl_trans_pcie_stop_device()` (`iwl_pcie_tx_stop()`, `iwl_pcie_rx_stop()`, `iwl_pcie_apm_stop()`) |
//!
//! ## The command channel
//!
//! [`submit_cmd`](Controller::submit_cmd) copies a command into the
//! command queue and rings its write pointer; [`poll`](Controller::poll)
//! drains the default RX queue, releasing command slots as their responses
//! arrive and lending every packet to the caller as an [`Inbound`]. Neither
//! waits. [`send_cmd`](Controller::send_cmd) is the `async` convenience:
//! submit, poll under [`Timeouts::command`] until the response with the
//! command's sequence number, copy its payload into the caller's buffer.

use core::time::Duration;

use hw::pci::pcie::{ExpCap, Lnkctl, PCI_EXP_DEVCTL2};
use hw::time::{ms, s, us};
use hw::{
    Barrier, Bound, BusAddr, Diag, DmaBuffer, Fence, Hal, Instant, Mmio, PciConfig, PciKey, Reg,
    Segment, Sleep, Timeout, lifecycle, log, wait,
};

use crate::error::{Error, Fault, FwError, Invalid, Result, Unsupported, Wait};
use crate::family::{
    Boot, CfgFlags, CpuStart, Doorbell, Family, FamilyInfo, Ltr, MacCfg, NicAccess, ResetReg,
    RxFormat,
};
use crate::irq::{IntMode, Irq, IrqHandle};
use crate::queue::cmdq::CmdQueue;
use crate::queue::rxq::{Packet, Polled, RxDoorbell, RxQueue};
use crate::queue::txq::TxQueue;
use crate::quirks;
use crate::recovery::{Escalation, RestartHistory, RestartPolicy, Trigger};
use crate::regs::{
    self, CAUSE_SW_ERR, CAUSE_SW_ERR_BZ, CAUSES_COMMON, CSR_CTXT_INFO_ADDR, CSR_CTXT_INFO_BA,
    CSR_DBG_HPET_MEM_REG, CSR_DBG_LINK_PWR_MGMT_REG, CSR_DOORBELL_VECTOR, CSR_DRAM_INT_TBL_REG,
    CSR_FH_INT_STATUS, CSR_FUNC_SCRATCH, CSR_GIO_CHICKEN_BITS, CSR_GIO_REG, CSR_GP_CNTRL,
    CSR_HW_IF_CONFIG_REG, CSR_HW_REV, CSR_HW_RF_ID, CSR_IML_DATA_ADDR, CSR_IML_SIZE_ADDR, CSR_INT,
    CSR_INT_COALESCING, CSR_INT_MASK, CSR_LTR_LAST_MSG, CSR_LTR_LONG_VAL_AD,
    CSR_MAC_SHADOW_REG_CTRL, CSR_MBOX_SET_REG, CSR_MSIX_FH_INT_MASK_AD, CSR_MSIX_HW_INT_CAUSES_AD,
    CSR_MSIX_HW_INT_MASK_AD, CSR_MSIX_IVAR, CSR_MSIX_RX_IVAR, CSR_RESET, CSR_UCODE_DRV_GP1_CLR,
    CsrInt, CsrReset, GpCntrl, HBUS_TARG_MEM_RADDR, HBUS_TARG_MEM_RDAT, HBUS_TARG_PRPH_RADDR,
    HBUS_TARG_PRPH_RDAT, HBUS_TARG_PRPH_WADDR, HBUS_TARG_PRPH_WDAT, HwIfConfig, HwRev, HwRfId,
    MsixFh, MsixHw, prph,
};
use crate::wire::alive::{self, Alive, ErrorTables};
use crate::wire::cmd::{CmdId, PacketHeader, Seq, group, op};
use crate::wire::ctxt::{
    CTXT_INFO_DRAM, CTXT_INFO_SIZE, ContextInfo, ContextInfoV2, IWL_MAX_DRAM_ENTRY, PRPH_INFO_PAGE,
    PRPH_SCRATCH_COMMON_END, PRPH_SCRATCH_DRAM, PrphScratch, dram_slot,
};
use crate::wire::fw_error::{
    ErrorDump, LMAC_TABLE_WORDS, LmacError, UMAC_TABLE_WORDS, UmacError, is_hw_error_value,
};
use crate::wire::rx::RbSize;
use crate::wire::tfd::crosses_4g_boundary;
use crate::wire::tfd::{TfdFormat, fits_36_bits};
use crate::wire::tlv::{FwFile, UcodeType, align_up};
use crate::wire::txq::{QueueAdd, QueueCfgRsp, encode_add};

mod gen1;
pub use gen1::{IWL_KW_SIZE, IWL_UCODE_SECTION_MAX};

/// Every bounded wait and fixed delay of the control path, with Linux's
/// values. A [`Bound`] polls every 10 µs where Linux uses `iwl_poll_bit()`
/// (`IWL_POLL_INTERVAL`); the waits Linux sleeps through on a wait queue
/// poll at a coarser interval, which a caller with interrupts shortens by
/// waking the future early.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `PCI_OWN_SET` to read back (`HW_READY_TIMEOUT`, 50 µs).
    pub hw_ready: Bound,
    /// One `iwl_pcie_prepare_card_hw()` round: `set_hw_ready()` repeated
    /// every 200 µs for 150 ms.
    pub prepare_card: Bound,
    /// After `LINK_PWR_MGMT_DISABLED`: `usleep_range(1000, 2000)`.
    pub link_pwr_mgmt: Duration,
    /// Between rounds: `msleep(25)`.
    pub prepare_retry: Duration,
    /// The MAC clock after activation (25 ms).
    pub mac_clock: Bound,
    /// MAC access (15 ms).
    pub nic_access: Bound,
    /// `udelay(2)` after waking the NIC (8000 and later).
    pub wake_delay: Duration,
    /// The bus master to stop (100 µs).
    pub master_disabled: Bound,
    /// After `BUS_MASTER_DISABLE_REQ` (Bz): `usleep_range(10000, 20000)`.
    pub master_settle: Duration,
    /// After `CSR_RESET.SW_RESET`: `usleep_range(5000, 6000)`.
    pub sw_reset: Duration,
    /// After `CSR_GP_CNTRL.SW_RESET` (Bz): `usleep_range(10000, 20000)`.
    pub sw_reset_bz: Duration,
    /// `bisr_workaround`: `mdelay(2)` before activation ("ensure the TOP
    /// FSM isn't still in previous reset").
    pub bisr_settle: Duration,
    /// `bisr_workaround`: `udelay(200)` after ("ensure BISR shift has
    /// finished").
    pub bisr_shift: Duration,
    /// `udelay(20)` in the APMG and power-gating sequences.
    pub apmg_settle: Duration,
    /// The image loader on integrated AX210 (`IML_WAIT_TIMEOUT`, 100 ms).
    pub iml: Bound,
    /// The alive notification (`MVM_UCODE_ALIVE_TIMEOUT`, 2 s).
    pub alive: Bound,
    /// A host command's response (`HOST_COMPLETE_TIMEOUT`, 2 s).
    pub command: Bound,
    /// How often a command wait peeks at the cause register for a firmware
    /// error (not Linux's: it learns of the error from the interrupt).
    pub fatal_check: Duration,
    /// RX DMA to go idle (1 ms).
    pub rx_dma_idle: Bound,
    /// The firmware reset handshake (`FW_RESET_TIMEOUT`, `HZ / 5`).
    pub reset_handshake: Bound,
    /// A forced NMI to show up (`IWL_TRANS_NMI_TIMEOUT`, `HZ / 4`, polled
    /// every 1 ms).
    pub nmi: Bound,
    /// Before 9000, the NMI write waits with access held
    /// (`iwl_trans_write_prph_delay(.., 1)`: `mdelay(1)`).
    pub nmi_delay: Duration,
    /// One firmware chunk through the FH service channel (`5 * HZ`).
    pub fw_chunk: Bound,
    /// The TX DMA channels to go idle at stop (5 ms).
    pub tx_dma_idle: Bound,
    /// After `APMG_CLK_DIS_REG` at stop: `udelay(5)`.
    pub apmg_clk_dis: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        hw_ready: Bound::new(us(50), us(10)),
        prepare_card: Bound::new(ms(150), us(200)),
        link_pwr_mgmt: ms(1),
        prepare_retry: ms(25),
        mac_clock: Bound::new(ms(25), us(10)),
        nic_access: Bound::new(ms(15), us(10)),
        wake_delay: us(2),
        master_disabled: Bound::new(us(100), us(10)),
        master_settle: ms(10),
        sw_reset: ms(5),
        sw_reset_bz: ms(10),
        bisr_settle: ms(2),
        bisr_shift: us(200),
        apmg_settle: us(20),
        iml: Bound::new(ms(100), us(100)),
        alive: Bound::new(s(2), us(100)),
        command: Bound::new(s(2), us(100)),
        fatal_check: ms(10),
        rx_dma_idle: Bound::new(ms(1), us(10)),
        reset_handshake: Bound::new(ms(200), us(100)),
        nmi: Bound::new(ms(250), ms(1)),
        nmi_delay: ms(1),
        fw_chunk: Bound::new(s(5), us(100)),
        tx_dma_idle: Bound::new(ms(5), us(10)),
        apmg_clk_dis: us(5),
    };
}

/// Retry counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Rounds of `iwl_pcie_prepare_card_hw()` (10).
    pub prepare_card: u8,
    /// Consecutive hardware-error values that end a device-memory read
    /// (`IWL_MAX_HW_ERRS`, 5).
    pub mem_hw_errors: u8,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        prepare_card: 10,
        mem_hw_errors: 5,
    };
}

/// Caller configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The `struct iwl_mac_cfg` row (from [`quirks::board_for`]).
    pub mac: &'static MacCfg,
    /// The PCI identity.
    pub key: PciKey,
    /// The interrupt mechanism.
    pub int_mode: IntMode,
    /// The MSI-X vector serving every non-RX cause (`def_irq`: Linux uses
    /// the last vector, or vector 0 when it shares).
    pub default_vector: u8,
    /// The RB size (`iwl_amsdu_size_to_rxb_size()`: 4K by default).
    pub rb_size: RbSize,
    /// RX queue entries (`iwl_trans_get_num_rbds()`; the single queue of
    /// 7000/8000 always has `RX_QUEUE_SIZE`, 256).
    pub rx_queue_size: u32,
    /// The command queue number (`IWL_MVM_DQA_CMD_QUEUE`, 0).
    pub cmd_queue: u8,
    /// The TX FIFO the command queue feeds before 22000
    /// (`IWL_MVM_TX_FIFO_CMD`).
    pub cmd_fifo: u8,
    /// Gate the scheduler around the command queue's configuration
    /// (`trans->conf.scd_set_active`, set by `iwlmvm`).
    pub scd_set_active: bool,
    /// Start the firmware even with the RF-kill switch on (`run_in_rfkill`).
    pub run_in_rfkill: bool,
    /// The bounds.
    pub timeouts: Timeouts,
    /// The retry counts.
    pub retries: Retries,
    /// The restart ladder's tunables.
    pub restart: RestartPolicy,
}

/// `iwl_trans_get_num_rbds()` for the RF Linux pairs with each family most
/// often (the RF table itself is the op mode's): `IWL_NUM_RBDS_NON_HE`
/// (512) for 9000, `_HE` (2048) for 22000, doubled from AX210 ("the device
/// cannot put multiple frames into the same buffer"), `_EHT` doubled from Bz.
#[must_use]
pub const fn default_num_rbds(family: Family) -> u32 {
    match family {
        Family::F7000 | Family::F8000 => 256,
        Family::F9000 => 512,
        Family::F22000 => 2048,
        Family::Ax210 | Family::Bz | Family::Sc | Family::Dr => 4096,
    }
}

impl Config {
    /// Linux's configuration for a PCI function: its `iwl_hw_card_ids[]`
    /// row, MSI-X (MSI before 9000: `iwl_pcie_set_interrupt_capa()` only
    /// asks for MSI-X with multi-queue RX), 4K RBs, the family's RB count,
    /// [`Timeouts::LINUX`]; `None` when Linux's table does not bind it.
    #[must_use]
    pub fn for_pci(key: PciKey) -> Option<Self> {
        let mac = quirks::board_for(key)?;
        Some(Self {
            mac,
            key,
            int_mode: if mac.has(CfgFlags::MQ_RX) {
                IntMode::MsiX
            } else {
                IntMode::Msi
            },
            default_vector: 0,
            rb_size: RbSize::K4,
            rx_queue_size: default_num_rbds(mac.family),
            cmd_queue: 0,
            cmd_fifo: crate::wire::txq::IWL_MVM_TX_FIFO_CMD,
            scd_set_active: true,
            run_in_rfkill: false,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
            restart: RestartPolicy::LINUX,
        })
    }
}

/// Where the controller is in its life.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed; registers only read.
    New,
    /// `start_hw` done: the host owns the NIC, the APM is up, interrupts
    /// configured, no firmware.
    HwReady,
    /// The ROM is loading the firmware.
    Booting,
    /// The firmware is alive: commands and queues work.
    Running,
    /// `stop_device` done.
    Stopped,
    /// The firmware or the device failed (or vanished).
    Failed,
}

hw::staged! {
    State {
        New => Attached,
        HwReady => Reset,
        Booting => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// What the driver learned at run time (never configuration).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// `CSR_HW_REV`.
    pub hw_rev: HwRev,
    /// `CSR_HW_RF_ID`.
    pub hw_rf_id: HwRfId,
    /// The hardware RF-kill switch was on at the last check.
    pub rfkill: bool,
    /// `pm_support`: ASPM L0s off in `PCI_EXP_LNKCTL` (from [`Controller::init_pci`]).
    pub pm_support: Option<bool>,
    /// `ltr_enabled`: `PCI_EXP_DEVCTL2_LTR_EN`.
    pub ltr_enabled: Option<bool>,
    /// The alive notification.
    pub alive: Option<Alive>,
    /// The error tables (the file's debug-address TLVs win over the alive
    /// notification's, as in Linux).
    pub error_tables: ErrorTables,
    /// The firmware supports the reset handshake
    /// (`IWL_UCODE_TLV_CAPA_FW_RESET_HANDSHAKE`).
    pub reset_handshake: bool,
    /// The last firmware failure seen.
    pub fw_error: Option<FwError>,
    /// The ICT table's bus address while it is in use.
    pub ict: Option<u64>,
    /// `SCD_SRAM_BASE_ADDR`: the scheduler's context in device memory, as
    /// the firmware reported it at alive (before 22000).
    pub scd_base: Option<u32>,
}

/// One packet the command channel hands to the caller.
#[derive(Debug, Clone, Copy)]
pub enum Inbound<'a, D> {
    /// The response to a command this controller sent (its slot released).
    Response {
        /// The command's sequence number.
        seq: Seq,
        /// The packet.
        packet: Packet<'a, D>,
    },
    /// A notification or frame the firmware originated (`SEQ_RX_FRAME`),
    /// or a response to a queue other than the command queue.
    Notification(Packet<'a, D>),
}

/// A command response copied out by [`Controller::send_cmd`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// The packet header.
    pub hdr: PacketHeader,
    /// Payload bytes copied.
    pub len: usize,
}

/// What [`Controller::on_irq`] wants the owner to do next.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqAction {
    /// Drain the default RX queue ([`Controller::poll`]).
    pub poll_rx: bool,
    /// The firmware failed: read the error dump, then follow
    /// [`Controller::escalation`].
    pub fw_error: Option<FwError>,
    /// The RF-kill switch changed; its new state.
    pub rfkill: Option<bool>,
    /// The chip stopped itself (critical temperature).
    pub ct_kill: bool,
}

/// `IWL_UCODE_TLV_CAPA_FW_RESET_HANDSHAKE`.
pub const CAPA_FW_RESET_HANDSHAKE: u32 = 57;
/// Bytes of the boot buffer (context info, or for AX210 and later the
/// periphery info page, context info v2 and periphery scratch).
pub const BOOT_BYTES: usize = 8192;
const BOOT_V2_CTXT: usize = PRPH_INFO_PAGE;
const BOOT_V2_SCRATCH: usize = PRPH_INFO_PAGE + 256;
/// Firmware sections are copied page-aligned (`dma_alloc_coherent()`).
pub const FW_CHUNK_ALIGN: usize = 4096;

/// The 250 µs boot-time LTR value `iwl_pcie_set_ltr()` writes.
#[must_use]
pub const fn boot_ltr_value() -> u32 {
    const SCALE_USEC: u32 = 2;
    (1 << 31) | (SCALE_USEC << 26) | (0xFA << 16) | (1 << 15) | (SCALE_USEC << 10) | 0xFA
}

/// The NIC: registers, the command queue and default RX queue, the boot
/// structures, lifecycle state. See the [crate docs](crate) for ownership.
pub struct Controller<M, D> {
    regs: M,
    cfg: Config,
    info: &'static FamilyInfo,
    state: State,
    cmdq: CmdQueue<D>,
    rxq: RxQueue<D>,
    boot: D,
    detected: Detected,
    fh_init_mask: u32,
    hw_init_mask: u32,
    restart: RestartHistory,
    /// Before 22000: the scheduler's byte-count tables (`scd_bc_tbls`).
    scd_bc: Option<u64>,
    /// `cmd_hold_nic_awake` (`apmg_wake_up_wa`).
    cmd_hold_awake: bool,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Attach: read `CSR_HW_REV` and `CSR_HW_RF_ID` and check the caller's
    /// queues and boot buffer against the family. Writes nothing.
    ///
    /// `cmdq` must have the family's [`cmd_queue_size`](MacCfg::cmd_queue_size)
    /// entries as queue `cfg.cmd_queue`; `rxq` is RX queue 0 in the
    /// family's format; `boot` holds [`BOOT_BYTES`], 4 KiB aligned.
    pub fn new(regs: M, cmdq: CmdQueue<D>, rxq: RxQueue<D>, boot: D, cfg: Config) -> Result<Self> {
        let hw_rev: HwRev = regs.read(CSR_HW_REV);
        // linux: "HW_REV=0xFFFFFFFF, PCI issues?"
        if hw_rev.is_all_ones() {
            return Err(Error::Gone);
        }
        let hw_rf_id: HwRfId = regs.read(CSR_HW_RF_ID);
        if hw_rf_id.is_all_ones() {
            return Err(Error::Gone);
        }
        let info = cfg.mac.info();
        if cmdq.window() != cfg.mac.cmd_queue_size() || cmdq.queue() != cfg.cmd_queue {
            return Err(Invalid::QueueSize {
                size: cmdq.window(),
                min: cfg.mac.cmd_queue_size(),
                max: cfg.mac.cmd_queue_size(),
            }
            .into());
        }
        if rxq.format() != info.rx || rxq.id() != 0 || rxq.rb_size() != cfg.rb_size {
            return Err(Invalid::State.into());
        }
        if cmdq.format() != info.tfd {
            return Err(Invalid::State.into());
        }
        if boot.len() < BOOT_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: BOOT_BYTES,
                have: boot.len(),
            }
            .into());
        }
        if !boot.bus_addr().is_aligned(4096) {
            return Err(Invalid::BufferMisaligned { align: 4096 }.into());
        }
        // linux: the gen1 DMA mask is 36 bits (`addr_size`).
        if info.tfd == TfdFormat::Gen1 {
            for (a, n) in [
                (boot.bus_addr().0, boot.len()),
                (
                    rxq.free_addr(),
                    RxQueue::<D>::rings_bytes(rxq.format(), rxq.size()),
                ),
                (
                    rxq.pool_addr(),
                    RxQueue::<D>::pool_bytes(rxq.rbs(), rxq.rb_size()),
                ),
            ] {
                if !fits_36_bits(a, n as u64) {
                    return Err(Invalid::AddressBits { addr: a, bits: 36 }.into());
                }
            }
        }
        Ok(Self {
            regs,
            cfg,
            info,
            state: State::New,
            cmdq,
            rxq,
            boot,
            detected: Detected {
                hw_rev,
                hw_rf_id,
                rfkill: false,
                pm_support: None,
                ltr_enabled: None,
                alive: None,
                error_tables: ErrorTables::default(),
                reset_handshake: false,
                fw_error: None,
                ict: None,
                scd_base: None,
            },
            fh_init_mask: 0,
            hw_init_mask: 0,
            restart: RestartHistory::default(),
            scd_bc: None,
            cmd_hold_awake: false,
        })
    }

    /// Give back the command queue, the default RX queue and the boot
    /// buffer. Stop the device first: a running NIC still owns them.
    pub fn into_parts(self) -> (CmdQueue<D>, RxQueue<D>, D) {
        (self.cmdq, self.rxq, self.boot)
    }

    /// Give back every buffer: the command queue's (TFD ring, command
    /// buffers), RX queue 0's (rings, RB pool) and the boot buffer.
    pub fn into_buffers(self) -> ((D, D), (D, D), D) {
        let (c, r, b) = self.into_parts();
        (c.into_buffers(), r.into_buffers(), b)
    }

    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The family row.
    pub const fn info(&self) -> &'static FamilyInfo {
        self.info
    }
    /// The lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What the driver learned.
    pub const fn detected(&self) -> &Detected {
        &self.detected
    }
    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// A clone of the register handle (for a [`TxQueue`]).
    pub fn mmio_handle(&self) -> M
    where
        M: Clone,
    {
        self.regs.clone()
    }
    /// The command queue.
    pub const fn cmd_queue(&self) -> &CmdQueue<D> {
        &self.cmdq
    }
    /// The default RX queue.
    pub const fn rx_queue(&self) -> &RxQueue<D> {
        &self.rxq
    }
    /// The restart history the ladder reads.
    pub const fn restart_history(&self) -> &RestartHistory {
        &self.restart
    }

    /// The interrupt-context handle.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            mode: self.cfg.int_mode,
            sw_err_bz: self.info.sw_err_bz,
            fh_ack: if self.cfg.default_vector == 0 {
                !crate::irq::MSIX_FH_INT_CAUSES_DATA_QUEUE | 1
            } else {
                !crate::irq::MSIX_FH_INT_CAUSES_DATA_QUEUE
            },
        }
    }

    /// Parse a firmware file the way this family's driver does (the
    /// debug-address TLVs only count from 22000 on).
    pub fn parse_firmware<'a>(&self, file: &'a [u8]) -> Result<FwFile<'a>> {
        Ok(FwFile::parse(file, self.info.tlv_debug_addrs)?)
    }

    // ------------------------------------------------------------------
    // Register helpers
    // ------------------------------------------------------------------

    fn set_bits<T>(&self, reg: Reg<T>, bits: u32) {
        let v = self.regs.read32(reg.offset);
        self.regs.write32(reg.offset, v | bits);
    }

    fn clear_bits<T>(&self, reg: Reg<T>, bits: u32) {
        let v = self.regs.read32(reg.offset);
        self.regs.write32(reg.offset, v & !bits);
    }

    fn prph_read(&self, addr: u32) -> u32 {
        self.regs.write(
            HBUS_TARG_PRPH_RADDR,
            (addr & self.info.prph_mask) | regs::HBUS_TARG_PRPH_SIZE_4,
        );
        self.regs.read(HBUS_TARG_PRPH_RDAT)
    }

    fn prph_write(&self, addr: u32, v: u32) {
        self.regs.write(
            HBUS_TARG_PRPH_WADDR,
            (addr & self.info.prph_mask) | regs::HBUS_TARG_PRPH_SIZE_4,
        );
        self.regs.write(HBUS_TARG_PRPH_WDAT, v);
    }

    const fn umac(&self, addr: u32) -> u32 {
        addr + self.cfg.mac.umac_prph_offset
    }

    /// `_iwl_trans_pcie_grab_nic_access()`: request MAC access and wait for
    /// the NIC to say it is awake. On a timeout Linux forces an NMI.
    async fn grab_nic_access<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        // linux: "if (trans_pcie->cmd_hold_nic_awake) goto out;"
        if self.cmd_hold_awake {
            return Ok(());
        }
        let t = self.cfg.timeouts;
        let (req, mask, want) = match self.info.nic_access {
            NicAccess::Classic => (
                1 << GpCntrl::MAC_ACCESS_REQ.shift,
                (1 << GpCntrl::MAC_CLOCK_READY.shift) | (1 << GpCntrl::GOING_TO_SLEEP.shift),
                1 << GpCntrl::MAC_CLOCK_READY.shift,
            ),
            NicAccess::Bz => (
                1 << GpCntrl::BZ_MAC_ACCESS_REQ.shift,
                1 << GpCntrl::MAC_STATUS.shift,
                1 << GpCntrl::MAC_STATUS.shift,
            ),
        };
        self.set_bits(CSR_GP_CNTRL, req);
        if self.info.wake_delay {
            hal.sleep(t.wake_delay).await;
        }
        let regs = &self.regs;
        let r = wait::until(hal, Wait::NicAccess, t.nic_access, || {
            let v = regs.read32(CSR_GP_CNTRL.offset);
            if v == !0 {
                Some(Err(Error::Gone))
            } else {
                (v & mask == want).then_some(Ok(()))
            }
        })
        .await;
        match r {
            Ok(r) => r,
            Err(e) => {
                // linux: write CSR_RESET FORCE_NMI on a failed grab.
                regs.write(CSR_RESET, CsrReset(1 << CsrReset::FORCE_NMI.shift));
                Err(e.into())
            }
        }
    }

    fn release_nic_access(&self) {
        if self.cmd_hold_awake {
            return;
        }
        let bit = match self.info.nic_access {
            NicAccess::Classic => 1 << GpCntrl::MAC_ACCESS_REQ.shift,
            NicAccess::Bz => 1 << GpCntrl::BZ_MAC_ACCESS_REQ.shift,
        };
        self.clear_bits(CSR_GP_CNTRL, bit);
    }

    /// `iwl_trans_write_prph()`: grab access, write, release.
    async fn write_prph<H: Sleep + Diag + ?Sized>(&self, hal: &H, addr: u32, v: u32) -> Result<()> {
        self.grab_nic_access(hal).await?;
        self.prph_write(addr, v);
        self.release_nic_access();
        Ok(())
    }

    /// `iwl_trans_set_bits_mask_prph()`-style read-modify-write under access.
    async fn modify_prph<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        addr: u32,
        f: impl FnOnce(u32) -> u32,
    ) -> Result<()> {
        self.grab_nic_access(hal).await?;
        let v = self.prph_read(addr);
        self.prph_write(addr, f(v));
        self.release_nic_access();
        Ok(())
    }

    /// `iwl_trans_read_prph()`: one periphery register, with NIC access held
    /// for the read (the op mode reads the MAC address fuses this way). A
    /// device that left the bus is [`Error::Gone`].
    pub async fn read_periphery<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        addr: u32,
    ) -> Result<u32> {
        self.grab_nic_access(hal).await?;
        let v = self.prph_read(addr);
        self.release_nic_access();
        if v == !0 && self.regs.read::<HwRev>(CSR_HW_REV).is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(v)
    }

    /// Is the hardware RF-kill switch on (`iwl_is_rfkill_set()`)?
    pub fn rfkill(&self) -> bool {
        let v: GpCntrl = self.regs.read(CSR_GP_CNTRL);
        !v.is_set(GpCntrl::HW_RF_KILL_SW)
    }

    /// Read the switch into [`Detected::rfkill`]; a register of all ones is
    /// a vanished device.
    fn check_rfkill(&mut self) -> Result<bool> {
        let v: GpCntrl = self.regs.read(CSR_GP_CNTRL);
        if v.is_all_ones() {
            return Err(Error::Gone);
        }
        let r = !v.is_set(GpCntrl::HW_RF_KILL_SW);
        self.detected.rfkill = r;
        Ok(r)
    }

    // ------------------------------------------------------------------
    // Configuration space
    // ------------------------------------------------------------------

    /// `iwl_pcie_apm_config()`'s configuration-space half: record whether
    /// ASPM L0s is off (`pm_support`) and LTR is on.
    pub fn init_pci<C: PciConfig + ?Sized>(&mut self, pci: &C) {
        if let Some(cap) = ExpCap::find(pci) {
            let lnk: Lnkctl = cap.lnkctl(pci);
            self.detected.pm_support = Some(lnk.get(Lnkctl::ASPMC) & 1 == 0);
            let devctl2 = cap.read16(pci, PCI_EXP_DEVCTL2);
            // PCI_EXP_DEVCTL2_LTR_EN
            self.detected.ltr_enabled = Some(devctl2 & (1 << 10) != 0);
        }
    }

    // ------------------------------------------------------------------
    // Ownership, power, reset
    // ------------------------------------------------------------------

    /// `iwl_pcie_set_hw_ready()`: claim the NIC; `Ok(false)` when the
    /// claim does not stick within [`Timeouts::hw_ready`].
    async fn set_hw_ready<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<bool> {
        self.set_bits(CSR_HW_IF_CONFIG_REG, 1 << HwIfConfig::PCI_OWN_SET.shift);
        let t = self.cfg.timeouts;
        match wait::bit(
            hal,
            Wait::HwReady,
            &self.regs,
            CSR_HW_IF_CONFIG_REG,
            HwIfConfig::PCI_OWN_SET,
            true,
            t.hw_ready,
        )
        .await
        {
            Ok(_) => {
                self.set_bits(CSR_MBOX_SET_REG, regs::CSR_MBOX_SET_REG_OS_ALIVE);
                Ok(true)
            }
            Err(hw::Waited::Gone { .. }) => Err(Error::Gone),
            Err(_) => Ok(false),
        }
    }

    /// `iwl_pcie_prepare_card_hw()`: take the NIC from the ME. If the first
    /// claim fails, disable link power management and retry
    /// [`Retries::prepare_card`] rounds, each asking the ME to wake
    /// (`WAKE_ME`) and re-claiming for [`Timeouts::prepare_card`].
    pub async fn prepare_card_hw<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        if self.set_hw_ready(hal).await? {
            return Ok(());
        }
        let t = self.cfg.timeouts;
        self.set_bits(
            CSR_DBG_LINK_PWR_MGMT_REG,
            regs::CSR_RESET_LINK_PWR_MGMT_DISABLED,
        );
        hal.sleep(t.link_pwr_mgmt).await;
        let mut last = Timeout::new(t.prepare_card.limit);
        for _ in 0..self.cfg.retries.prepare_card {
            self.set_bits(CSR_HW_IF_CONFIG_REG, 1 << HwIfConfig::WAKE_ME.shift);
            let mut w = wait::Paced::start(hal, Wait::PrepareCard, t.prepare_card);
            loop {
                if self.set_hw_ready(hal).await? {
                    w.ready(());
                    return Ok(());
                }
                let v = self.regs.read32(CSR_HW_IF_CONFIG_REG.offset);
                match w.not_yet(v).await {
                    Ok(()) => {}
                    Err(hw::Waited::TimedOut { timeout, .. }) => {
                        last = timeout;
                        break;
                    }
                    Err(hw::Waited::Gone { .. }) => return Err(Error::Gone),
                }
            }
            hal.sleep(t.prepare_retry).await;
        }
        log!(hal, Error, "couldn't prepare the card");
        Err(Error::Timeout {
            waiting_for: Wait::PrepareCard,
            timeout: last,
        })
    }

    /// `iwl_pcie_activate_nic()`: move the NIC to D0A and wait for its
    /// clock.
    async fn activate_nic<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        let bisr = self.cfg.mac.has(CfgFlags::BISR_WORKAROUND);
        if bisr {
            hal.sleep(t.bisr_settle).await;
        }
        let poll = match self.info.nic_access {
            NicAccess::Bz => {
                self.set_bits(
                    CSR_GP_CNTRL,
                    (1 << GpCntrl::BZ_MAC_ACCESS_REQ.shift) | (1 << GpCntrl::MAC_INIT.shift),
                );
                GpCntrl::MAC_STATUS
            }
            NicAccess::Classic => {
                self.set_bits(CSR_GP_CNTRL, 1 << GpCntrl::INIT_DONE.shift);
                GpCntrl::MAC_CLOCK_READY
            }
        };
        if self.info.activate_delay {
            hal.sleep(t.wake_delay).await;
        }
        wait::bit(
            hal,
            Wait::MacClock,
            &self.regs,
            CSR_GP_CNTRL,
            poll,
            true,
            t.mac_clock,
        )
        .await?;
        if bisr {
            hal.sleep(t.bisr_shift).await;
        }
        Ok(())
    }

    /// `iwl_trans_pcie_sw_reset()`: reset the whole device (`SHRD_HW_RST`);
    /// with `retake`, claim it again.
    async fn sw_reset<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, retake: bool) -> Result<()> {
        let t = self.cfg.timeouts;
        match self.info.reset {
            ResetReg::GpCntrl => {
                self.set_bits(CSR_GP_CNTRL, 1 << GpCntrl::SW_RESET.shift);
                hal.sleep(t.sw_reset_bz).await;
            }
            ResetReg::CsrReset => {
                self.set_bits(CSR_RESET, 1 << CsrReset::SW_RESET.shift);
                hal.sleep(t.sw_reset).await;
            }
        }
        if retake {
            self.prepare_card_hw(hal).await?;
        }
        Ok(())
    }

    /// `iwl_trans_pcie_clear_persistence_bit()` (9000, 22000).
    fn clear_persistence_bit(&self) -> Result<()> {
        let Some(wprot) = self.info.persistence_wprot else {
            return Ok(());
        };
        let hpm = self.prph_read(self.umac(prph::HPM_DEBUG));
        if hpm == !0 {
            return Err(Error::Gone);
        }
        if !is_hw_error_value(hpm) && hpm & prph::PERSISTENCE_BIT != 0 {
            let w = self.prph_read(self.umac(wprot));
            if w & prph::PREG_WFPM_ACCESS != 0 {
                return Err(Fault::Persistence.into());
            }
            self.prph_write(self.umac(prph::HPM_DEBUG), hpm & !prph::PERSISTENCE_BIT);
        }
        Ok(())
    }

    /// `iwl_pcie_gen2_force_power_gating()` (integrated 22000).
    async fn force_power_gating<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        self.activate_nic(hal).await?;
        self.modify_prph(hal, prph::HPM_HIPM_GEN_CFG, |v| {
            v | prph::HPM_HIPM_GEN_CFG_CR_FORCE_ACTIVE
        })
        .await?;
        hal.sleep(t.apmg_settle).await;
        self.modify_prph(hal, prph::HPM_HIPM_GEN_CFG, |v| {
            v | prph::HPM_HIPM_GEN_CFG_CR_PG_EN | prph::HPM_HIPM_GEN_CFG_CR_SLP_EN
        })
        .await?;
        hal.sleep(t.apmg_settle).await;
        self.modify_prph(hal, prph::HPM_HIPM_GEN_CFG, |v| {
            v & !prph::HPM_HIPM_GEN_CFG_CR_FORCE_ACTIVE
        })
        .await?;
        self.sw_reset(hal, true).await
    }

    /// `iwl_pcie_apm_init()` / `iwl_pcie_gen2_apm_init()` (the row's flags
    /// make them one sequence): L0s off, FH threshold, HAP wake,
    /// activation, and the APMG clocks on families that have one.
    async fn apm_init<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        if self.info.dis_l0s_exit_timer {
            self.set_bits(
                CSR_GIO_CHICKEN_BITS,
                regs::CSR_GIO_CHICKEN_BITS_REG_BIT_DIS_L0S_EXIT_TIMER,
            );
        }
        self.set_bits(
            CSR_GIO_CHICKEN_BITS,
            regs::CSR_GIO_CHICKEN_BITS_REG_BIT_L1A_NO_L0S_RX,
        );
        self.set_bits(CSR_DBG_HPET_MEM_REG, regs::CSR_DBG_HPET_MEM_REG_VAL);
        self.set_bits(CSR_HW_IF_CONFIG_REG, 1 << HwIfConfig::HAP_WAKE.shift);
        // linux: iwl_pcie_apm_config(): "we must always set the L0S_DISABLED bit"
        self.set_bits(CSR_GIO_REG, regs::CSR_GIO_REG_VAL_L0S_DISABLED);
        self.activate_nic(hal).await?;
        if !self.cfg.mac.has(CfgFlags::APMG_NOT_SUPPORTED) {
            self.write_prph(hal, prph::APMG_CLK_EN_REG, prph::APMG_CLK_VAL_DMA_CLK_RQT)
                .await?;
            hal.sleep(t.apmg_settle).await;
            self.modify_prph(hal, prph::APMG_PCIDEV_STT_REG, |v| {
                v | prph::APMG_PCIDEV_STT_VAL_L1_ACT_DIS
            })
            .await?;
            self.write_prph(
                hal,
                prph::APMG_RTC_INT_STT_REG,
                prph::APMG_RTC_INT_STT_RFKILL,
            )
            .await?;
        }
        Ok(())
    }

    /// `iwl_pcie_conf_msix_hw()`: select MSI or MSI-X in the UMAC and, for
    /// MSI-X, program the IVAR table: RX queue 0 to vector 0, every other
    /// cause to [`Config::default_vector`], unmasking each.
    async fn conf_msix_hw<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        device_enabled: bool,
    ) -> Result<()> {
        match self.cfg.int_mode {
            IntMode::Msi => {
                if device_enabled && self.cfg.mac.has(CfgFlags::MQ_RX) {
                    self.write_prph(
                        hal,
                        self.umac(prph::UREG_CHICK),
                        prph::UREG_CHICK_MSI_ENABLE,
                    )
                    .await?;
                }
            }
            IntMode::MsiX => {
                if device_enabled {
                    self.write_prph(
                        hal,
                        self.umac(prph::UREG_CHICK),
                        prph::UREG_CHICK_MSIX_ENABLE,
                    )
                    .await?;
                }
                let def = self.cfg.default_vector & 0x7f;
                // iwl_pcie_map_rx_causes(): queue 0 on vector 0, shared with
                // the non-RX causes when the default vector is 0.
                self.regs.write(CSR_MSIX_FH_INT_MASK_AD, MsixFh(!1));
                let rx = if def == 0 {
                    regs::MSIX_NON_AUTO_CLEAR_CAUSE
                } else {
                    0
                };
                self.regs.write(CSR_MSIX_RX_IVAR.at(0, 1), rx);
                // iwl_pcie_map_non_rx_causes()
                let sw = if self.info.sw_err_bz {
                    CAUSE_SW_ERR_BZ
                } else {
                    CAUSE_SW_ERR
                };
                for c in CAUSES_COMMON.iter().chain(core::iter::once(&sw)) {
                    self.regs.write(
                        CSR_MSIX_IVAR.at(usize::from(c.ivar()), 1),
                        def | regs::MSIX_NON_AUTO_CLEAR_CAUSE,
                    );
                    let reg = if c.hw {
                        CSR_MSIX_HW_INT_MASK_AD.offset
                    } else {
                        CSR_MSIX_FH_INT_MASK_AD.offset
                    };
                    let v = self.regs.read32(reg);
                    self.regs.write32(reg, v & !(1 << c.bit));
                }
            }
        }
        Ok(())
    }

    /// `iwl_pcie_init_msix()`: program the IVAR and keep the unmasked causes
    /// as the "init" masks.
    async fn init_msix<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.conf_msix_hw(hal, true).await?;
        if self.cfg.int_mode == IntMode::MsiX {
            let fh = self.regs.read(CSR_MSIX_FH_INT_MASK_AD).0;
            let hw = self.regs.read(CSR_MSIX_HW_INT_MASK_AD).0;
            if fh == !0 && hw == !0 {
                return Err(Error::Gone);
            }
            self.fh_init_mask = !fh;
            self.hw_init_mask = !hw;
        }
        Ok(())
    }

    /// `_iwl_disable_interrupts()`.
    pub fn disable_interrupts(&self) {
        match self.cfg.int_mode {
            IntMode::Msi => {
                self.regs.write(CSR_INT_MASK, CsrInt(0));
                self.regs.write(CSR_INT, CsrInt(!0));
                self.regs.write(CSR_FH_INT_STATUS, !0);
            }
            IntMode::MsiX => {
                self.regs
                    .write(CSR_MSIX_FH_INT_MASK_AD, MsixFh(self.fh_init_mask));
                self.regs
                    .write(CSR_MSIX_HW_INT_MASK_AD, MsixHw(self.hw_init_mask));
            }
        }
    }

    /// `_iwl_enable_interrupts()`: every cause the driver handles (and,
    /// after an MSI interrupt, what [`IrqHandle::mask`] took away).
    pub fn enable_interrupts(&self) {
        match self.cfg.int_mode {
            IntMode::Msi => self.regs.write(CSR_INT_MASK, CsrInt(CsrInt::INI_SET_MASK)),
            IntMode::MsiX => {
                self.regs
                    .write(CSR_MSIX_FH_INT_MASK_AD, MsixFh(!self.fh_init_mask));
                self.regs
                    .write(CSR_MSIX_HW_INT_MASK_AD, MsixHw(!self.hw_init_mask));
            }
        }
    }

    /// `iwl_enable_rfkill_int()`: only the RF-kill cause.
    fn enable_rfkill_int(&self) {
        match self.cfg.int_mode {
            IntMode::Msi => self
                .regs
                .write(CSR_INT_MASK, CsrInt(1 << CsrInt::RF_KILL.shift)),
            IntMode::MsiX => {
                self.regs
                    .write(CSR_MSIX_FH_INT_MASK_AD, MsixFh(self.fh_init_mask));
                self.regs.write(
                    CSR_MSIX_HW_INT_MASK_AD,
                    MsixHw(!(1 << MsixHw::RF_KILL.shift)),
                );
            }
        }
        if self.info.rfkill_wake_l1a {
            self.set_bits(CSR_GP_CNTRL, 1 << GpCntrl::RFKILL_WAKE_L1A_EN.shift);
        }
    }

    /// `iwl_enable_fw_load_int_ctx_info()`: ALIVE (and the FH causes, for
    /// the alive notification itself).
    fn enable_fw_load_int(&self) {
        match self.cfg.int_mode {
            IntMode::Msi => self.regs.write(
                CSR_INT_MASK,
                CsrInt((1 << CsrInt::ALIVE.shift) | (1 << CsrInt::FH_RX.shift)),
            ),
            IntMode::MsiX => {
                self.regs
                    .write(CSR_MSIX_HW_INT_MASK_AD, MsixHw(!(1 << MsixHw::ALIVE.shift)));
                self.regs
                    .write(CSR_MSIX_FH_INT_MASK_AD, MsixFh(!self.fh_init_mask));
            }
        }
    }

    /// `_iwl_trans_pcie_start_hw()`: own the NIC, reset it, power it up and
    /// configure interrupts (only RF-kill enabled). No firmware.
    pub async fn start_hw<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.start_hw_inner(hal).await;
        let to = if r.is_ok() {
            State::HwReady
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn start_hw_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        self.prepare_card_hw(hal).await?;
        self.clear_persistence_bit()?;
        self.sw_reset(hal, true).await?;
        if self.info.family == Family::F22000 && self.cfg.mac.has(CfgFlags::INTEGRATED) {
            self.force_power_gating(hal).await?;
        }
        self.apm_init(hal).await?;
        self.init_msix(hal).await?;
        self.enable_rfkill_int();
        if self.check_rfkill()? {
            log!(hal, Warn, "RF-kill switch is on");
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Firmware
    // ------------------------------------------------------------------

    /// Bytes of DMA memory [`start_fw`](Self::start_fw) needs for `image`
    /// of `fw` (each section page-aligned, plus the image loader on AX210
    /// and later).
    ///
    /// Before 22000 it is the paging blocks (when the file has a paging
    /// image, kept until the device stops) followed by one bounce buffer
    /// the sections pass through on their way to the FH service channel.
    #[must_use]
    pub fn fw_dram_bytes(&self, fw: &FwFile<'_>, ty: UcodeType) -> Option<usize> {
        if self.info.boot.host_loads() {
            return gen1::dram_layout(fw, ty).map(|l| l.total);
        }
        let mut n = fw.image(ty).dram_bytes(FW_CHUNK_ALIGN)?;
        if self.info.boot == Boot::ContextInfoV2 {
            n = n.checked_add(align_up(fw.iml().map_or(0, <[u8]>::len), FW_CHUNK_ALIGN)?)?;
        }
        Some(n)
    }

    /// `iwl_pcie_init_fw_sec()`: copy the image's sections into `dram`
    /// page by page and fill the DRAM map at `map` in the boot buffer.
    /// Returns the bytes used.
    fn load_sections<D2: DmaBuffer>(
        &mut self,
        fw: &FwFile<'_>,
        ty: UcodeType,
        dram: &mut D2,
        map: usize,
    ) -> Result<usize> {
        let img = fw.image(ty);
        let (l, u, p) = img.counts();
        if img.is_empty()
            || l > IWL_MAX_DRAM_ENTRY
            || u > IWL_MAX_DRAM_ENTRY
            || p > IWL_MAX_DRAM_ENTRY
        {
            return Err(Invalid::Image {
                lmac: l as u16,
                umac: u as u16,
                paging: p as u16,
            }
            .into());
        }
        let need = img.dram_bytes(FW_CHUNK_ALIGN).unwrap_or(usize::MAX);
        if dram.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: dram.len(),
            }
            .into());
        }
        if !dram.bus_addr().is_aligned(FW_CHUNK_ALIGN as u64) {
            return Err(Invalid::BufferMisaligned {
                align: FW_CHUNK_ALIGN as u64,
            }
            .into());
        }
        let mut off = 0usize;
        for (part, idx, sec) in img.chunks() {
            let addr = dram.bus_addr().0 + off as u64;
            if crosses_4g_boundary(addr, sec.data.len() as u32) {
                return Err(Invalid::Crosses4G {
                    addr,
                    len: sec.data.len() as u32,
                }
                .into());
            }
            dram.write_bytes(off, sec.data);
            dram.sync_for_device(off, sec.data.len());
            let slot = dram_slot(map, part, idx);
            self.boot.write_u64_le(slot, addr);
            off += align_up(sec.data.len(), FW_CHUNK_ALIGN).unwrap_or(usize::MAX);
        }
        Ok(off)
    }

    /// Start the firmware and wait for it to report alive.
    ///
    /// From 22000 on (`iwl_trans_pcie_gen2_start_fw()`): claim the NIC,
    /// initialise the queues, copy image `ty` of `fw` into `dram` (at least
    /// [`fw_dram_bytes`](Self::fw_dram_bytes), page aligned), hand the
    /// context info to the ROM, release the CPUs, restock RX at the ALIVE
    /// cause and wait for the alive notification, then enable interrupts
    /// (`iwl_trans_pcie_gen2_fw_alive()`).
    ///
    /// Before (`iwl_trans_pcie_start_fw()`): claim the NIC, configure and
    /// stock the RX DMA, set up the command queue and the scheduler, push
    /// each section of CPU1 and CPU2 through the FH service channel via a
    /// bounce buffer in `dram` (with the secure-boot handshake on 8000 and
    /// 9000), wait for the alive notification, start the scheduler
    /// (`iwl_pcie_tx_start()`), and hand a paging image to the firmware
    /// (`iwl_init_paging()`). Needs
    /// [`set_byte_count_tables`](Self::set_byte_count_tables) first.
    ///
    /// Packets other than the alive notification go to `deliver`. The wait
    /// reads the cause registers itself, so the caller's interrupt handler
    /// must not take this device's causes until it returns. The paging
    /// sections stay in `dram`: keep it until [`stop_device`](Self::stop_device).
    pub async fn start_fw<H, D2, F>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        dram: &mut D2,
        mut deliver: F,
    ) -> Result<Alive>
    where
        H: Hal + ?Sized,
        D2: DmaBuffer,
        F: FnMut(Inbound<'_, D>),
    {
        if !matches!(self.state, State::HwReady | State::Stopped | State::Failed) {
            return Err(Invalid::State.into());
        }
        let r = if self.info.boot.host_loads() {
            self.start_fw_gen1(hal, fw, ty, dram, &mut deliver).await
        } else {
            self.start_fw_inner(hal, fw, ty, dram, &mut deliver).await
        };
        let to = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        if self.state != to {
            lifecycle::enter(hal, &mut self.state, to);
        }
        r
    }

    async fn start_fw_inner<H, D2, F>(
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
        self.regs.write(CSR_INT, CsrInt(!0));

        // iwl_pcie_gen2_nic_init()
        self.apm_init(hal).await?;
        self.regs
            .write(CSR_INT_COALESCING, regs::IWL_HOST_INT_TIMEOUT_DEF);
        self.rxq.reset();
        self.cmdq.reset();
        self.set_bits(CSR_MAC_SHADOW_REG_CTRL, regs::CSR_MAC_SHADOW_REG_CTRL_ALL);

        self.detected.alive = None;
        self.detected.fw_error = None;
        self.detected.reset_handshake = fw.info.has_capa(CAPA_FW_RESET_HANDSHAKE);
        let mac_id = self.detected.hw_rev.raw() as u16;
        match self.info.boot {
            Boot::ContextInfo => {
                self.boot.zero(0, CTXT_INFO_SIZE);
                self.load_sections(fw, ty, dram, CTXT_INFO_DRAM)?;
                let head = ContextInfo {
                    mac_id,
                    rb_size: self.cfg.rb_size,
                    rx_queue_size: self.rxq.size(),
                    free_rbd: self.rxq.free_addr(),
                    used_rbd: self.rxq.used_addr(),
                    status: self.rxq.status_addr(),
                    cmd_queue: self.cmdq.bus_addr().0,
                    // linux passes IWL_CMD_QUEUE_SIZE here.
                    cmd_queue_size: crate::wire::tfd::IWL_CMD_QUEUE_SIZE,
                }
                .encode_head();
                self.boot.write_bytes(0, &head);
                self.boot.sync_for_device(0, CTXT_INFO_SIZE);
                self.enable_fw_load_int();
                hal.fence(Fence::DmaWrite);
                self.regs.write(CSR_CTXT_INFO_BA, self.boot.bus_addr().0);
            }
            Boot::ContextInfoV2 => {
                let iml = fw.iml().ok_or(Invalid::NoIml)?;
                self.boot.zero(0, BOOT_BYTES);
                let used = self.load_sections(fw, ty, dram, BOOT_V2_SCRATCH + PRPH_SCRATCH_DRAM)?;
                let need = used + iml.len();
                if dram.len() < need {
                    return Err(Invalid::BufferTooSmall {
                        need,
                        have: dram.len(),
                    }
                    .into());
                }
                dram.write_bytes(used, iml);
                dram.sync_for_device(used, iml.len());
                let iml_addr = dram.bus_addr().0 + used as u64;
                let base = self.boot.bus_addr().0;
                let scratch = PrphScratch {
                    mac_id,
                    rb_size: self.cfg.rb_size,
                    imr: self.cfg.mac.has(CfgFlags::IMR_ENABLED),
                    top_reset: false,
                    control_flags_ext: 0,
                    free_rbd: self.rxq.free_addr(),
                    step: (0, 0),
                }
                .encode_head();
                self.boot.write_bytes(BOOT_V2_SCRATCH, &scratch);
                let v2 = ContextInfoV2 {
                    prph_info: base,
                    prph_scratch: base + BOOT_V2_SCRATCH as u64,
                    prph_scratch_size: PRPH_SCRATCH_COMMON_END as u32,
                    rx_status: self.rxq.status_addr(),
                    cmd_queue: self.cmdq.bus_addr().0,
                    used_rbd: self.rxq.used_addr(),
                    cmd_queue_size: self.cmdq.window(),
                    rx_queue_size: self.rxq.size(),
                }
                .encode();
                self.boot.write_bytes(BOOT_V2_CTXT, &v2);
                self.boot.sync_for_device(0, BOOT_BYTES);
                self.enable_fw_load_int();
                hal.fence(Fence::DmaWrite);
                self.regs
                    .write(CSR_CTXT_INFO_ADDR, base + BOOT_V2_CTXT as u64);
                self.regs.write(CSR_IML_DATA_ADDR, iml_addr);
                self.regs.write(CSR_IML_SIZE_ADDR, iml.len() as u32);
                self.set_bits(CSR_HW_IF_CONFIG_REG, regs::CSR_AUTO_FUNC_BOOT_ENA);
            }
            Boot::SectionLoad | Boot::SecureSectionLoad => {
                return Err(Unsupported::Family(self.info.family).into());
            }
        }
        lifecycle::enter(hal, &mut self.state, State::Booting);

        // iwl_pcie_set_ltr()
        let ltr = self.cfg.mac.ltr();
        match ltr {
            Ltr::Csr => self.regs.write(CSR_LTR_LONG_VAL_AD, boot_ltr_value()),
            Ltr::Prph => {
                self.write_prph(hal, prph::HPM_MAC_LTR_CSR, prph::HPM_MAC_LRT_ENABLE_ALL)
                    .await?;
                self.write_prph(hal, prph::HPM_UMAC_LTR, boot_ltr_value())
                    .await?;
            }
            Ltr::SpinForIml => self
                .regs
                .write(CSR_MSIX_HW_INT_CAUSES_AD, MsixHw(1 << MsixHw::WAKEUP.shift)),
            Ltr::None => {}
        }

        match self.info.cpu_start {
            CpuStart::RomStart => {
                self.regs
                    .write(CSR_FUNC_SCRATCH, regs::CSR_FUNC_SCRATCH_INIT_VALUE);
                self.set_bits(CSR_GP_CNTRL, 1 << GpCntrl::ROM_START.shift);
            }
            CpuStart::UmacPrph => {
                self.write_prph(hal, self.umac(prph::UREG_CPU_INIT_RUN), 1)
                    .await?;
            }
            CpuStart::Prph => self.write_prph(hal, prph::UREG_CPU_INIT_RUN, 1).await?,
        }

        if ltr == Ltr::SpinForIml {
            // iwl_pcie_spin_for_iml(): "We don't fail here even if we timed out"
            let regs = &self.regs;
            let r = wait::until(hal, Wait::Iml, self.cfg.timeouts.iml, || {
                let v = regs.read(CSR_MSIX_HW_INT_CAUSES_AD);
                if v.is_all_ones() {
                    return Some(Err(Error::Gone));
                }
                // linux: "Keep the CPU and device busy."
                let _ = regs.read32(CSR_LTR_LAST_MSG.offset);
                v.is_set(MsixHw::WAKEUP).then_some(Ok(()))
            })
            .await;
            match r {
                Ok(Err(e)) => return Err(e),
                Ok(Ok(())) => {}
                // linux: iwl_pcie_spin_for_iml(): "We don't fail here even if we timed out".
                Err(w) => hw::ignore(hal, Wait::Iml, Err::<(), Error>(w.into())),
            }
        }
        if self.check_rfkill()? && !self.cfg.run_in_rfkill {
            return Err(Fault::RfKill.into());
        }

        let alive = self.wait_alive(hal, fw, deliver).await?;
        self.take_alive(fw, alive)?;

        // iwl_trans_pcie_gen2_fw_alive(): the ICT table is the caller's to
        // reset and enable now (Controller::enable_ict), as
        // iwl_pcie_reset_ict() does.
        self.enable_interrupts();
        self.check_rfkill()?;
        Ok(alive)
    }

    /// The op mode's checks of the alive notification (`iwl_alive_fn()`):
    /// a bad status fails the start; the error tables are recorded (the
    /// file's debug-address TLVs win, `iwl_fw_lmac1_set_alive_err_table()`).
    fn take_alive(&mut self, fw: &FwFile<'_>, alive: Alive) -> Result<()> {
        if !alive.is_ok() {
            return Err(Fault::AliveStatus {
                status: alive.status,
            }
            .into());
        }
        let mut tables = alive.error_tables();
        if let Some(l) = fw.info.lmac_error_table {
            tables.lmac[0] = Some(l);
        }
        if let Some(u) = fw.info.umac_error_table {
            tables.umac = Some(u);
        }
        self.detected.error_tables = tables;
        self.detected.alive = Some(alive);
        Ok(())
    }

    /// Read (and acknowledge) the ALIVE and error causes during boot: the
    /// probe of the alive wait.
    fn boot_causes(&self) -> Result<(bool, Option<FwError>)> {
        match self.cfg.int_mode {
            IntMode::MsiX => {
                let hw: MsixHw = self.regs.read(CSR_MSIX_HW_INT_CAUSES_AD);
                if hw.is_all_ones() {
                    return Err(Error::Gone);
                }
                let irq = Irq {
                    hw: hw.0,
                    sw_err_bz: self.info.sw_err_bz,
                    ..Irq::default()
                };
                if hw.0 != 0 {
                    self.regs.write(CSR_MSIX_HW_INT_CAUSES_AD, hw);
                }
                Ok((irq.alive(), irq.fw_error()))
            }
            IntMode::Msi => {
                let inta: CsrInt = self.regs.read(CSR_INT);
                if inta.is_all_ones() {
                    return Err(Error::Gone);
                }
                let irq = Irq {
                    inta: inta.0,
                    ..Irq::default()
                };
                let mine = inta.0 & ((1 << 0) | (1 << 25) | (1 << 29));
                if mine != 0 {
                    self.regs.write(CSR_INT, CsrInt(mine));
                }
                Ok((irq.alive(), irq.fw_error()))
            }
        }
    }

    fn rx_doorbell(&self) -> RxDoorbell {
        match self.info.rx {
            RxFormat::TdBz => RxDoorbell::Hbus,
            RxFormat::Legacy => RxDoorbell::Fh,
            RxFormat::Mq | RxFormat::Td => RxDoorbell::Rfh,
        }
    }

    async fn wait_alive<H, F>(&mut self, hal: &H, fw: &FwFile<'_>, deliver: &mut F) -> Result<Alive>
    where
        H: Hal + ?Sized,
        F: FnMut(Inbound<'_, D>),
    {
        let version = fw.notif_ver(group::LEGACY, op::UCODE_ALIVE_NTFY, 0);
        let door = self.rx_doorbell();
        let cmd_queue = self.cfg.cmd_queue;
        // Before 22000 the host posted the RBs when it configured the RX
        // DMA (`iwl_pcie_rx_init()`).
        let mut restocked = self.info.boot.host_loads();
        let t = self.cfg.timeouts;
        let r = wait::until(hal, Wait::Alive, t.alive, || {
            let (alive_cause, err) = match self.boot_causes() {
                Ok(c) => c,
                Err(e) => return Some(Err(e)),
            };
            if let Some(e) = err {
                self.detected.fw_error = Some(e);
                return Some(Err(Fault::FwError(e).into()));
            }
            if alive_cause && !restocked {
                // linux: "We can restock, since firmware configured the RFH"
                self.rxq.restock(hal, &self.regs, door);
                restocked = true;
            }
            if !restocked {
                return None;
            }
            let mut found: Option<core::result::Result<Alive, Error>> = None;
            let Self {
                rxq, regs, cmdq, ..
            } = &mut *self;
            let polled = rxq.poll(hal, &*regs, door, |p| {
                if found.is_none()
                    && p.hdr.group == group::LEGACY
                    && p.hdr.opcode == op::UCODE_ALIVE_NTFY
                    && p.hdr.seq.is_rx_frame()
                {
                    let mut b = [0u8; alive::ALIVE_V8_SIZE];
                    let n = p.copy_payload(&mut b);
                    found = Some(alive::decode(&b[..n], version).map_err(Error::from));
                } else {
                    route(cmdq, cmd_queue, p, deliver);
                }
            });
            if let Err(e) = polled {
                return Some(Err(e));
            }
            found
        })
        .await;
        r?
    }

    // ------------------------------------------------------------------
    // The command channel
    // ------------------------------------------------------------------

    /// `iwl_pcie_gen2_enqueue_hcmd()`: queue a command and ring the command
    /// queue's write pointer. Never waits. Commands are legal once the
    /// firmware is alive.
    pub fn submit_cmd<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        id: CmdId,
        payload: &[u8],
        extra: &[Segment],
    ) -> Result<Seq> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        // iwl_pcie_set_cmd_in_flight(): on 7260/3160/7265 keep the NIC
        // awake while commands are in flight (the request is raised, not
        // waited on: the firmware runs, so the MAC clock is up).
        let wake = self.cfg.mac.has(CfgFlags::APMG_WAKE_UP_WA) && !self.cmd_hold_awake;
        if wake {
            let v: GpCntrl = self.regs.read(CSR_GP_CNTRL);
            if v.is_all_ones() {
                return Err(Error::Gone);
            }
            self.regs.write(
                CSR_GP_CNTRL,
                GpCntrl(v.0 | (1 << GpCntrl::MAC_ACCESS_REQ.shift)),
            );
            self.cmd_hold_awake = true;
        }
        let r = self.cmdq.submit(b, &self.regs, id, payload, extra);
        if r.is_err() && wake {
            self.cmd_drained()?;
        }
        r
    }

    /// `iwl_pcie_clear_cmd_in_flight()` once no command is in flight.
    /// A register of all ones is a vanished device.
    fn cmd_drained(&mut self) -> Result<()> {
        if self.cmd_hold_awake && self.cmdq.in_flight() == 0 {
            self.cmd_hold_awake = false;
            let v: GpCntrl = self.regs.read(CSR_GP_CNTRL);
            if v.is_all_ones() {
                return Err(Error::Gone);
            }
            self.regs.write(
                CSR_GP_CNTRL,
                GpCntrl(v.0 & !(1 << GpCntrl::MAC_ACCESS_REQ.shift)),
            );
        }
        Ok(())
    }

    /// `iwl_pcie_rx_handle()` on the default queue: lend every packet the
    /// device has delivered to `deliver`, releasing the command slot of
    /// each response first. Never waits, never logs: the interrupt bottom
    /// half (or the owner's poll loop) calls it.
    pub fn poll<B, F>(&mut self, b: &B, mut deliver: F) -> Result<Polled>
    where
        B: Barrier + ?Sized,
        F: FnMut(Inbound<'_, D>),
    {
        let door = self.rx_doorbell();
        let cmd_queue = self.cfg.cmd_queue;
        let Self {
            rxq, regs, cmdq, ..
        } = &mut *self;
        let r = rxq.poll(b, &*regs, door, |p| route(cmdq, cmd_queue, p, &mut deliver))?;
        self.cmd_drained()?;
        Ok(r)
    }

    /// Send one command and wait for its response
    /// (`iwl_trans_pcie_send_hcmd_sync()`): [`submit_cmd`](Self::submit_cmd),
    /// then [`poll`](Self::poll) under [`Timeouts::command`] until the
    /// response with its sequence number arrives; its payload is copied
    /// into `resp`. Everything else polled meanwhile goes to `deliver`.
    ///
    /// A firmware error seen in the cause register, or a timeout, marks the
    /// controller [`State::Failed`] (Linux dumps and restarts).
    pub async fn send_cmd<H, F>(
        &mut self,
        hal: &H,
        id: CmdId,
        payload: &[u8],
        resp: &mut [u8],
        deliver: F,
    ) -> Result<Response>
    where
        H: Hal + ?Sized,
        F: FnMut(Inbound<'_, D>),
    {
        self.send_cmd_with(hal, id, payload, &[], resp, deliver)
            .await
    }

    /// [`send_cmd`](Self::send_cmd) of a command whose tail the device
    /// reads from the caller's memory (`IWL_HCMD_DFL_NOCOPY`): `extra`
    /// follows `payload`, which with the header must fill the first
    /// transfer buffer
    /// ([`IWL_FIRST_TB_SIZE`](crate::wire::cmd::IWL_FIRST_TB_SIZE)). The
    /// memory is the device's until the call returns.
    pub async fn send_cmd_with<H, F>(
        &mut self,
        hal: &H,
        id: CmdId,
        payload: &[u8],
        extra: &[Segment],
        resp: &mut [u8],
        mut deliver: F,
    ) -> Result<Response>
    where
        H: Hal + ?Sized,
        F: FnMut(Inbound<'_, D>),
    {
        let seq = self.submit_cmd(hal, id, payload, extra)?;
        let t = self.cfg.timeouts;
        let mut last_check = hal.now();
        let r = wait::until(
            hal,
            Wait::Command {
                opcode: id.opcode,
                group: id.group,
            },
            t.command,
            || {
                let mut got: Option<core::result::Result<Response, Error>> = None;
                let polled = self.poll(hal, |ib| match ib {
                    Inbound::Response { seq: s, packet } if s == seq && got.is_none() => {
                        let len = packet.payload_len();
                        got = Some(if len > resp.len() {
                            Err(Fault::ResponseTooLong {
                                len: len as u32,
                                have: resp.len(),
                            }
                            .into())
                        } else {
                            packet.copy_payload(resp);
                            Ok(Response {
                                hdr: packet.hdr,
                                len,
                            })
                        });
                    }
                    other => deliver(other),
                });
                if let Err(e) = polled {
                    return Some(Err(e));
                }
                if got.is_some() {
                    return got;
                }
                let now = hal.now();
                if now - last_check >= t.fatal_check {
                    last_check = now;
                    match self.peek_fw_error() {
                        Ok(None) => {}
                        Ok(Some(e)) => return Some(Err(Fault::FwError(e).into())),
                        Err(e) => return Some(Err(e)),
                    }
                }
                None
            },
        )
        .await;
        let r = match r {
            Ok(r) => r,
            Err(w) => {
                self.detected.fw_error = Some(FwError::CommandTimeout);
                Err(w.into())
            }
        };
        if let Err(e) = &r
            && matches!(
                e,
                Error::Timeout { .. } | Error::Gone | Error::Device(Fault::FwError(_))
            )
        {
            if let Error::Device(Fault::FwError(f)) = e {
                self.detected.fw_error = Some(*f);
            }
            lifecycle::enter(hal, &mut self.state, State::Failed);
        }
        r
    }

    /// Read the error causes without acknowledging them.
    fn peek_fw_error(&self) -> Result<Option<FwError>> {
        let irq = match self.cfg.int_mode {
            IntMode::MsiX => {
                let hw = self.regs.read(CSR_MSIX_HW_INT_CAUSES_AD);
                if hw.is_all_ones() {
                    return Err(Error::Gone);
                }
                Irq {
                    hw: hw.0,
                    sw_err_bz: self.info.sw_err_bz,
                    ..Irq::default()
                }
            }
            IntMode::Msi => {
                let inta = self.regs.read(CSR_INT);
                if inta.is_all_ones() {
                    return Err(Error::Gone);
                }
                Irq {
                    inta: inta.0,
                    ..Irq::default()
                }
            }
        };
        Ok(irq.fw_error())
    }

    /// `iwl_txq_dyn_alloc()`: reset `txq`, ask the firmware for a queue for
    /// `sta_mask`/`tid` with the allocation command of version `cmd_ver`
    /// (0, 3 or 4: `iwl_fw_lookup_cmd_ver(DATA_PATH_GROUP,
    /// SCD_QUEUE_CONFIG_CMD, 0)`), and activate it at the write pointer the
    /// response names. Returns the queue number.
    pub async fn alloc_txq<H, M2, D2, F>(
        &mut self,
        hal: &H,
        txq: &mut TxQueue<M2, D2>,
        sta_mask: u32,
        tid: u8,
        cmd_ver: u8,
        deliver: F,
    ) -> Result<u16>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
        F: FnMut(Inbound<'_, D>),
    {
        txq.reset();
        let (tfdq, bc) = txq.addresses();
        let add = QueueAdd {
            sta_mask,
            tid,
            flags: 0,
            size: txq.size(),
            byte_cnt_addr: bc,
            tfdq_addr: tfdq,
        };
        let Some((id, payload, n)) = encode_add(&add, cmd_ver) else {
            return Err(Unsupported::QueueAllocVersion(cmd_ver).into());
        };
        let mut rsp = [0u8; 8];
        let r = self
            .send_cmd(hal, id, &payload[..n], &mut rsp, deliver)
            .await?;
        let rsp = QueueCfgRsp::decode(&rsp[..r.len]).ok_or(Invalid::QueueState)?;
        if u32::from(rsp.queue) >= u32::from(self.cfg.mac.base.num_of_queues) {
            return Err(Invalid::QueueState.into());
        }
        txq.activate(rsp.queue, rsp.write_pointer);
        Ok(rsp.queue)
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    /// Apply an [`Irq`] the interrupt context took: restock RX at ALIVE
    /// during boot, record a firmware failure (the controller becomes
    /// [`State::Failed`]), note RF-kill changes; tell the owner what to do
    /// next. Never waits, never logs.
    pub fn on_irq<B: Barrier + ?Sized>(&mut self, b: &B, irq: Irq) -> IrqAction {
        let mut a = IrqAction::default();
        if irq.gone {
            self.state = State::Failed;
            return a;
        }
        if irq.alive() && self.state == State::Booting && !self.info.boot.host_loads() {
            let door = self.rx_doorbell();
            self.rxq.restock(b, &self.regs, door);
        }
        if let Some(e) = irq.fw_error() {
            if e == FwError::HwError {
                // linux: "Tell the device to stop sending interrupts"
                self.disable_interrupts();
            }
            self.detected.fw_error = Some(e);
            self.state = State::Failed;
            a.fw_error = Some(e);
        }
        if irq.rf_kill() {
            let was = self.detected.rfkill;
            if self.check_rfkill().is_ok_and(|r| r != was) {
                a.rfkill = Some(self.detected.rfkill);
            }
        }
        a.ct_kill = irq.ct_kill();
        a.poll_rx = irq.rx(0);
        a
    }

    /// `iwl_pcie_reset_ict()`'s register half: point the device at an ICT
    /// table the interrupt context owns (zeroed by
    /// [`Ict::reset`](crate::irq::Ict::reset) first). MSI mode only.
    pub fn enable_ict<B: Barrier + ?Sized>(&mut self, b: &B, table: BusAddr) {
        self.detected.ict = Some(table.0);
        b.fence(Fence::DmaWrite);
        self.program_ict(table.0);
    }

    fn program_ict(&self, addr: u64) {
        if self.cfg.int_mode != IntMode::Msi {
            return;
        }
        let v = (addr >> 12) as u32
            | regs::CSR_DRAM_INT_TBL_ENABLE
            | regs::CSR_DRAM_INIT_TBL_WRAP_CHECK
            | regs::CSR_DRAM_INIT_TBL_WRITE_POINTER;
        self.regs.write(CSR_DRAM_INT_TBL_REG, v);
    }

    /// `iwl_pcie_disable_ict()`.
    pub fn disable_ict(&mut self) {
        self.detected.ict = None;
    }

    // ------------------------------------------------------------------
    // Errors and recovery
    // ------------------------------------------------------------------

    /// `iwl_trans_pcie_read_mem()`: `out.len()` words of device memory from
    /// `addr`, under NIC access. Stops early (returning the words read) on
    /// [`Retries::mem_hw_errors`] consecutive hardware-error values.
    async fn read_mem<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        addr: u32,
        out: &mut [u32],
    ) -> Result<usize> {
        self.grab_nic_access(hal).await?;
        self.regs.write(HBUS_TARG_MEM_RADDR, addr);
        let mut errs = 0u8;
        let mut n = 0;
        for w in out.iter_mut() {
            let v: u32 = self.regs.read(HBUS_TARG_MEM_RDAT);
            if v == !0 {
                self.release_nic_access();
                return Err(Error::Gone);
            }
            *w = v;
            n += 1;
            if is_hw_error_value(v) {
                errs += 1;
                if errs >= self.cfg.retries.mem_hw_errors {
                    break;
                }
            } else {
                errs = 0;
            }
        }
        self.release_nic_access();
        Ok(n)
    }

    /// `iwl_fwrt_dump_error_logs()`: read and decode the LMAC and UMAC error
    /// tables (where the alive notification or the file put them) and the
    /// ROM/IML status registers.
    pub async fn read_error_dump<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<ErrorDump> {
        let tables = self.detected.error_tables;
        let mut d = ErrorDump::default();
        for (i, base) in tables.lmac.iter().enumerate() {
            if let Some(base) = *base {
                let mut w = [0u32; LMAC_TABLE_WORDS];
                if self.read_mem(hal, base, &mut w).await? == LMAC_TABLE_WORDS {
                    d.lmac[i] = Some(LmacError::decode(&w));
                }
            }
        }
        if let Some(base) = tables.umac {
            let mut w = [0u32; UMAC_TABLE_WORDS];
            if self.read_mem(hal, base, &mut w).await? == UMAC_TABLE_WORDS {
                d.umac = Some(UmacError::decode(&w));
            }
        }
        if let Some((err, data1)) = self.info.iml_status {
            self.grab_nic_access(hal).await?;
            d.iml = Some((
                self.prph_read(self.umac(err)),
                self.prph_read(self.umac(data1)),
            ));
            self.release_nic_access();
        }
        if d.error_id().is_some() {
            log!(hal, Error, "{d} (kind {:?})", d.kind());
        }
        Ok(d)
    }

    /// `iwl_trans_force_nmi()`: ask the firmware to assert, through the
    /// family's doorbell.
    pub async fn force_nmi<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        match self.info.doorbell {
            Doorbell::DeviceNmi => {
                // iwl_trans_write_prph_delay(.., 1): access held, mdelay(1), write.
                self.grab_nic_access(hal).await?;
                hal.sleep(self.cfg.timeouts.nmi_delay).await;
                self.prph_write(prph::DEVICE_SET_NMI_REG, prph::DEVICE_SET_NMI_VAL_DRV);
                self.release_nic_access();
                Ok(())
            }
            Doorbell::UregNmiDriver => {
                self.write_prph(
                    hal,
                    self.umac(prph::UREG_NIC_SET_NMI_DRIVER),
                    prph::UREG_NIC_SET_NMI_DRIVER_NMI_FROM_DRIVER,
                )
                .await
            }
            Doorbell::Isr6 => {
                self.write_prph(
                    hal,
                    self.umac(prph::UREG_DOORBELL_TO_ISR6),
                    prph::UREG_DOORBELL_TO_ISR6_NMI_BIT,
                )
                .await
            }
            Doorbell::Csr => {
                self.regs
                    .write(CSR_DOORBELL_VECTOR, prph::UREG_DOORBELL_TO_ISR6_NMI_BIT);
                Ok(())
            }
        }
    }

    /// `iwl_trans_pcie_sync_nmi()`: mask interrupts, force an NMI, wait for
    /// the firmware's `SW_ERR` (acknowledging it), restore the mask. The
    /// controller is [`State::Failed`] afterwards (Linux reports
    /// `IWL_ERR_TYPE_NMI_FORCED`).
    pub async fn sync_nmi<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let enabled = self.state == State::Running;
        if enabled {
            self.disable_interrupts();
        }
        self.force_nmi(hal).await?;
        let (reg, bit) = match self.cfg.int_mode {
            IntMode::MsiX => (
                CSR_MSIX_HW_INT_CAUSES_AD.offset,
                if self.info.sw_err_bz {
                    1 << MsixHw::SW_ERR_BZ.shift
                } else {
                    1 << MsixHw::SW_ERR.shift
                },
            ),
            IntMode::Msi => (CSR_INT.offset, 1 << CsrInt::SW_ERR.shift),
        };
        let regs = &self.regs;
        let r = wait::until(hal, Wait::Nmi, self.cfg.timeouts.nmi, || {
            let v = regs.read32(reg);
            if v == !0 {
                return Some(Err(Error::Gone));
            }
            if v & bit != 0 {
                regs.write32(reg, v & bit);
                return Some(Ok(()));
            }
            None
        })
        .await;
        if enabled {
            self.enable_interrupts();
        }
        self.detected.fw_error = Some(FwError::SwError);
        lifecycle::enter(hal, &mut self.state, State::Failed);
        // linux: the loop's end is not an error; the dump follows either way.
        match r {
            Ok(r) => r,
            Err(w) => {
                hw::ignore(hal, Wait::Nmi, Err::<(), Error>(w.into()));
                Ok(())
            }
        }
    }

    /// `iwl_trans_determine_restart_mode()` for the failure this controller
    /// last saw, at `now` (`during_reset`: the error came while recovering).
    pub fn escalation(&mut self, now: Instant, during_reset: bool) -> Escalation {
        let trigger = match self.detected.fw_error {
            Some(FwError::TopFatal) => Trigger::TopFatal,
            _ => Trigger::Error,
        };
        let top = self.cfg.mac.top_reset_supported(
            self.detected.hw_rev.get(HwRev::TYPE),
            self.detected.hw_rf_id.get(HwRfId::TYPE),
        );
        let policy = self.cfg.restart;
        self.restart
            .escalate(now, trigger, top, during_reset, &policy)
    }

    // ------------------------------------------------------------------
    // Stop
    // ------------------------------------------------------------------

    /// `_iwl_trans_pcie_fw_reset_handshake()`: ask the firmware to quiesce
    /// and wait for `RESET_DONE` (Linux logs a timeout and goes on).
    async fn reset_handshake<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        match self.info.doorbell {
            Doorbell::UregNmiDriver | Doorbell::DeviceNmi => {
                self.write_prph(
                    hal,
                    self.umac(prph::UREG_NIC_SET_NMI_DRIVER),
                    prph::UREG_NIC_SET_NMI_DRIVER_RESET_HANDSHAKE,
                )
                .await?;
            }
            Doorbell::Isr6 => {
                self.write_prph(
                    hal,
                    self.umac(prph::UREG_DOORBELL_TO_ISR6),
                    prph::UREG_DOORBELL_TO_ISR6_RESET_HANDSHAKE,
                )
                .await?;
            }
            Doorbell::Csr => self.regs.write(
                CSR_DOORBELL_VECTOR,
                prph::UREG_DOORBELL_TO_ISR6_RESET_HANDSHAKE,
            ),
        }
        let (reg, bit) = match self.cfg.int_mode {
            IntMode::MsiX => (
                CSR_MSIX_HW_INT_CAUSES_AD.offset,
                1 << MsixHw::RESET_DONE.shift,
            ),
            IntMode::Msi => (CSR_INT.offset, 1 << CsrInt::RESET_DONE.shift),
        };
        let regs = &self.regs;
        wait::until(
            hal,
            Wait::ResetHandshake,
            self.cfg.timeouts.reset_handshake,
            || {
                let v = regs.read32(reg);
                if v == !0 {
                    return Some(Err(Error::Gone));
                }
                if v & bit != 0 {
                    regs.write32(reg, bit);
                    return Some(Ok(()));
                }
                None
            },
        )
        .await?
    }

    /// `iwl_pcie_rx_stop()`.
    async fn rx_stop<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        if self.info.rx == RxFormat::Legacy {
            return self.rx_stop_legacy(hal).await;
        }
        let (cfg, status) = match self.info.rx {
            RxFormat::Td | RxFormat::TdBz => (
                self.umac(prph::RFH_RXF_DMA_CFG_AX210),
                self.umac(prph::RFH_GEN_STATUS_AX210),
            ),
            _ => (prph::RFH_RXF_DMA_CFG, prph::RFH_GEN_STATUS),
        };
        self.write_prph(hal, cfg, 0).await?;
        self.grab_nic_access(hal).await?;
        let r = wait::until(hal, Wait::RxDmaIdle, self.cfg.timeouts.rx_dma_idle, || {
            let v = self.prph_read(status);
            if v == !0 {
                return Some(Err(Error::Gone));
            }
            (v & prph::RXF_DMA_IDLE != 0).then_some(Ok(()))
        })
        .await;
        self.release_nic_access();
        r?
    }

    /// `iwl_pcie_apm_stop_master()`.
    async fn apm_stop_master<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        match self.info.reset {
            ResetReg::GpCntrl => {
                self.set_bits(CSR_GP_CNTRL, 1 << GpCntrl::BUS_MASTER_DISABLE_REQ.shift);
                let r = wait::bit(
                    hal,
                    Wait::MasterDisabled,
                    &self.regs,
                    CSR_GP_CNTRL,
                    GpCntrl::BUS_MASTER_DISABLE_STATUS,
                    true,
                    t.master_disabled,
                )
                .await;
                hal.sleep(t.master_settle).await;
                r.map(|_| ()).map_err(Into::into)
            }
            ResetReg::CsrReset => {
                self.set_bits(CSR_RESET, 1 << CsrReset::STOP_MASTER.shift);
                wait::bit(
                    hal,
                    Wait::MasterDisabled,
                    &self.regs,
                    CSR_RESET,
                    CsrReset::MASTER_DISABLED,
                    true,
                    t.master_disabled,
                )
                .await
                .map(|_| ())
                .map_err(Into::into)
            }
        }
    }

    /// `_iwl_trans_pcie_gen2_stop_device()`: the reset handshake if the
    /// firmware runs and supports it, interrupts off, RX DMA stopped, the
    /// bus master stopped, a software reset, ownership retaken, the IVAR
    /// table reprogrammed and only RF-kill left enabled. The steps whose
    /// failure Linux only logs go through [`hw::ignore`]; a vanished
    /// device ends it with `Gone`.
    pub async fn stop_device<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let r = self.stop_inner(hal).await;
        let to = if matches!(r, Err(Error::Gone)) {
            State::Failed
        } else {
            State::Stopped
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn stop_inner<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let was = self.state;
        let gen1 = self.info.boot.host_loads();
        // The reset handshake is the gen2 stop's (`_iwl_trans_pcie_gen2_stop_device()`).
        if !gen1 && was == State::Running && self.detected.reset_handshake {
            let r = self.reset_handshake(hal).await;
            if matches!(r, Err(Error::Gone)) {
                return r;
            }
            // linux: "timeout waiting for FW reset ACK" is logged, not fatal.
            hw::ignore(hal, Wait::ResetHandshake, r);
        }
        self.disable_interrupts();
        self.detected.ict = None;
        if matches!(was, State::Running | State::Booting | State::Failed) {
            if gen1 {
                // iwl_pcie_tx_stop()
                let r = self.tx_stop(hal).await;
                if matches!(r, Err(Error::Gone)) {
                    return r;
                }
                // linux: "Failing on timeout while stopping DMA channel" is logged.
                hw::ignore(hal, Wait::TxDmaIdle, r);
            }
            let r = self.rx_stop(hal).await;
            if matches!(r, Err(Error::Gone)) {
                return r;
            }
            // linux: _iwl_trans_pcie_gen2_stop_device() / _iwl_trans_pcie_stop_device()
            // ignore iwl_pcie_rx_stop()'s result.
            hw::ignore(hal, Wait::RxDmaIdle, r);
            if gen1 && !self.cfg.mac.has(CfgFlags::APMG_NOT_SUPPORTED) {
                // "Power-down device's busmaster DMA clocks"
                let r = self
                    .write_prph(hal, prph::APMG_CLK_DIS_REG, prph::APMG_CLK_VAL_DMA_CLK_RQT)
                    .await;
                if matches!(r, Err(Error::Gone)) {
                    return r;
                }
                // linux: iwl_trans_write_prph() reports nothing.
                hw::ignore(hal, Wait::NicAccess, r);
                hal.sleep(self.cfg.timeouts.apmg_clk_dis).await;
            }
        }
        if gen1 {
            // "Make sure (redundant) we've released our request to stay awake"
            self.cmd_hold_awake = false;
            self.clear_bits(CSR_GP_CNTRL, 1 << GpCntrl::MAC_ACCESS_REQ.shift);
        }
        // iwl_pcie_gen2_apm_stop(trans, false) / iwl_pcie_apm_stop(trans, false)
        let r = self.apm_stop_master(hal).await;
        if matches!(r, Err(Error::Gone)) {
            return r;
        }
        // linux: "Master Disable Timed Out" is a warning.
        hw::ignore(hal, Wait::MasterDisabled, r);
        self.sw_reset(hal, false).await?;
        let init = match self.info.nic_access {
            NicAccess::Bz => 1 << GpCntrl::MAC_INIT.shift,
            NicAccess::Classic => 1 << GpCntrl::INIT_DONE.shift,
        };
        self.clear_bits(CSR_GP_CNTRL, init);
        // re-take ownership to prevent other users from stealing the device
        let r = self.sw_reset(hal, true).await;
        if matches!(r, Err(Error::Gone)) {
            return r;
        }
        // linux: iwl_trans_pcie_sw_reset(trans, true)'s result is ignored here.
        hw::ignore(hal, Wait::PrepareCard, r);
        // "Upon stop, the IVAR table gets erased"
        self.conf_msix_hw(hal, false).await?;
        self.disable_interrupts();
        self.enable_rfkill_int();
        Ok(())
    }
}

/// Route one packet of the default queue: release the command slot of a
/// response, then hand it on.
fn route<D: DmaBuffer, F: FnMut(Inbound<'_, D>)>(
    cmdq: &mut CmdQueue<D>,
    cmd_queue: u8,
    p: Packet<'_, D>,
    deliver: &mut F,
) {
    if p.hdr.is_response_on(cmd_queue) && cmdq.complete(p.hdr.seq).is_some() {
        deliver(Inbound::Response {
            seq: p.hdr.seq,
            packet: p,
        });
    } else {
        deliver(Inbound::Notification(p));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::family::{MAC_BZ, MAC_QU, MAC_SO, MAC_TY};
    use hw::pci::{PciId, vendor};

    #[test]
    fn for_pci_reads_the_table() {
        let key = PciKey::new(PciId::new(vendor::INTEL, 0x2725));
        let c = Config::for_pci(key).unwrap();
        assert_eq!(c.mac.name, "iwl_ty_mac_cfg");
        assert_eq!(c.rx_queue_size, 4096);
        assert_eq!(c.timeouts, Timeouts::LINUX);
        assert!(Config::for_pci(PciKey::new(PciId::new(vendor::INTEL, 0x4232))).is_none());
    }

    #[test]
    fn ltr_rows() {
        assert_eq!(MAC_TY.ltr(), Ltr::Csr);
        assert_eq!(MAC_SO.ltr(), Ltr::SpinForIml);
        assert_eq!(MAC_QU.ltr(), Ltr::Prph);
        assert_eq!(MAC_BZ.ltr(), Ltr::None);
        // NO_SNOOP_REQ | scale 2 | 250 | SNOOP_REQ | scale 2 | 250
        assert_eq!(boot_ltr_value(), 0x88FA_88FA);
    }

    const _: () = {
        assert!(BOOT_V2_CTXT + crate::wire::ctxt::CTXT_INFO_V2_SIZE <= BOOT_V2_SCRATCH);
        assert!(BOOT_V2_SCRATCH + crate::wire::ctxt::PRPH_SCRATCH_SIZE <= BOOT_BYTES);
        assert!(CTXT_INFO_SIZE <= BOOT_BYTES);
    };
}
