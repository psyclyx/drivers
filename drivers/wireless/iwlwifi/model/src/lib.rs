//! # halos-iwlwifi-model
//!
//! A software Intel Wi-Fi NIC behind the iwlwifi PCIe transport,
//! implementing [`sim::Device`], with a minimal firmware:
//!
//! * the CSR block: host ownership (`PCI_OWN_SET`, refusable to emulate the
//!   ME holding the NIC), `CSR_GP_CNTRL` power states (`INIT_DONE`/`MAC_INIT`
//!   bring the MAC clock up, `MAC_ACCESS_REQ`/`BZ_MAC_ACCESS_REQ` grant
//!   access), software reset through `CSR_RESET` or `CSR_GP_CNTRL`, bus
//!   master stop, the RF-kill switch;
//! * the periphery window (`HBUS_TARG_PRPH_*`, honoured while the host owns
//!   the NIC; reads otherwise return the `0xa5a5a5a2` a powered-down part
//!   gives) and the device-memory window (`HBUS_TARG_MEM_*`) over an SRAM
//!   holding the firmware's error tables;
//! * interrupts: `CSR_INT`/`CSR_INT_MASK` (with the ICT table when the
//!   host programs `CSR_DRAM_INT_TBL_REG`) or, once `UREG_CHICK` selects
//!   MSI-X, the FH/HW cause and mask registers;
//! * before 22000 ([`Gen::G7000`], [`Gen::G8000`], [`Gen::G9000`], in
//!   `gen1.rs`): a ROM that takes sections through the FH service channel
//!   (pause, address, length, buffer status, enable, all under NIC access;
//!   `LMPM_CHICK` for the extended address space), checks the 8000/9000
//!   secure-boot handshake (`RELEASE_CPU_RESET` first, one
//!   `FH_UCODE_LOAD_STATUS` bit per section in order, `0xFFFF` /
//!   `0xFFFFFFFF`) or the 7000's `CSR_RESET` release, verifies every
//!   section at its device address, and boots on the RX DMA (FH single
//!   queue or RFH) and command queue (`FH_MEM_CBBC_QUEUE`) the host
//!   configured; a scheduler that serves a queue only once the host has
//!   cleared its context, set the command queue's window, FIFO, `SCD_EN_CTRL`,
//!   the FIFOs and the DMA channels, and (data queues) sent `SCD_QUEUE_CFG`
//!   with the write pointer at the SSN; gen1 TFDs whose byte-count entries
//!   (and mirrors) and scratch pointers it checks; the paging blocks of
//!   `FW_PAGING_BLOCK_CMD`. A host that breaks an order gets nothing and
//!   the refusal lands in [`Stats::violations`];
//! * the ROM: at `UREG_CPU_INIT_RUN` (22000, AX210) or `ROM_START` (Bz) it
//!   reads the context info (v1 at `CSR_CTXT_INFO_BA`, or v2 + periphery
//!   scratch + IML), checks every DRAM-map entry against the firmware
//!   sections it was configured with, and after
//!   [`ModelConfig::alive_latency`] raises `ALIVE`;
//! * the firmware: it waits for free RBs, sends `UCODE_ALIVE_NTFY`
//!   (version 8 or 3 layout), answers `ECHO_CMD` with the same bytes and
//!   any other command with a 4-byte status, allocates TX queues
//!   (`SCD_QUEUE_CFG`, `SCD_QUEUE_CONFIG_CMD`), and for every frame on a
//!   TX queue sends a TX response (with the SCD SSN after the status) and
//!   echoes the frame back as `REPLY_RX_MPDU_CMD`;
//! * with [`OpMode`] ([`ModelConfig::ac8265`], in `mvm.rs`), the op mode's
//!   half of the firmware instead of the echo: two images, the device's
//!   memory, scans over made-up networks, contexts, stations, keys, and
//!   TX responses;
//! * faults ([`Fault`], [`IwlModel::inject`]): a firmware assert (error
//!   tables in SRAM, `SW_ERR`), a DMA hardware error, unanswered commands,
//!   a bad RB id, a bad alive status, no alive; the reset handshake and NMI
//!   doorbells; RF-kill toggles; surprise removal ([`IwlModel::vanish`]).
//!
//! It decodes with `iwlwifi::regs` offsets and `iwlwifi::wire` decoders;
//! everything it writes into host memory it encodes itself.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{HashMap, VecDeque};
use std::time::Duration;

use hw::Instant;
use hw::pci::{PciId, vendor};
use iwlwifi::regs::{
    CSR_CTXT_INFO_ADDR, CSR_CTXT_INFO_BA, CSR_DOORBELL_VECTOR, CSR_DRAM_INT_TBL_REG,
    CSR_FH_INT_STATUS, CSR_GP_CNTRL, CSR_HW_IF_CONFIG_REG, CSR_HW_REV, CSR_HW_RF_ID,
    CSR_IML_DATA_ADDR, CSR_IML_SIZE_ADDR, CSR_INT, CSR_INT_MASK, CSR_MSIX_AUTOMASK_ST_AD,
    CSR_MSIX_FH_INT_CAUSES_AD, CSR_MSIX_FH_INT_MASK_AD, CSR_MSIX_HW_INT_CAUSES_AD,
    CSR_MSIX_HW_INT_MASK_AD, CSR_RESET, FH_MEM_RSSR_RX_STATUS_REG, FH_TSSR_TX_STATUS_REG,
    FH_UCODE_LOAD_STATUS, HBUS_TARG_MEM_RADDR, HBUS_TARG_MEM_RDAT, HBUS_TARG_MEM_WADDR,
    HBUS_TARG_MEM_WDAT, HBUS_TARG_PRPH_RADDR, HBUS_TARG_PRPH_RDAT, HBUS_TARG_PRPH_WADDR,
    HBUS_TARG_PRPH_WDAT, HBUS_TARG_WRPTR, RFH_Q0_FRBDCB_WIDX_TRG, prph,
};
use iwlwifi::wire::cmd::{CmdId, PacketHeader, Seq, group, op};
use iwlwifi::wire::ctxt::ContextInfoV2;
use iwlwifi::wire::tlv::Part;
use iwlwifi::wire::txq::decode_add;
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

mod gen1;
mod mvm;
pub use gen1::firmware_for;
pub use mvm::{Network, OpMode};

/// The NIC generation the model behaves as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gen {
    /// 7000 (7260): a section-loading ROM released through `CSR_RESET`,
    /// single-queue RX configured by the host through the FH, gen1 TFDs
    /// and the scheduler, MSI only.
    G7000,
    /// 8000 (8260): as 7000 with the secure-boot handshake
    /// (`RELEASE_CPU_RESET`, `FH_UCODE_LOAD_STATUS`).
    G8000,
    /// 9000 (9260): as 8000 with multi-queue RX the host configures
    /// through the RFH periphery registers, MSI-X, and firmware paging.
    G9000,
    /// 22000 (AX200, "Cc"): context info v1, 64-bit free / 32-bit used RX
    /// descriptors, `UREG_CPU_INIT_RUN` in the periphery.
    G22000,
    /// AX210 ("Ty"): context info v2 + IML, 16/32-byte RX descriptors, the
    /// UMAC periphery at `+0x300000`.
    Ax210,
    /// Bz ("Gl"): as AX210 with 4-byte completions, `BZ_MAC_ACCESS_REQ`,
    /// `GP_CNTRL` software reset and `ROM_START`, `SW_ERR` at bit 5, RX
    /// write index through `HBUS_TARG_WRPTR`.
    Bz,
}

impl Gen {
    /// The host loads the firmware and drives the scheduler (before 22000).
    #[must_use]
    pub const fn gen1(self) -> bool {
        matches!(self, Gen::G7000 | Gen::G8000 | Gen::G9000)
    }
    /// The single-queue RX of 7000/8000.
    #[must_use]
    pub const fn legacy_rx(self) -> bool {
        matches!(self, Gen::G7000 | Gen::G8000)
    }
    const fn umac(self) -> u32 {
        match self {
            Gen::G7000 | Gen::G8000 | Gen::G9000 | Gen::G22000 => 0,
            Gen::Ax210 | Gen::Bz => 0x30_0000,
        }
    }
    const fn max_tfd(self) -> u32 {
        match self {
            Gen::G7000 | Gen::G8000 | Gen::G9000 | Gen::G22000 => 256,
            Gen::Ax210 | Gen::Bz => 65536,
        }
    }
    const fn prph_mask(self) -> u32 {
        match self {
            Gen::G7000 | Gen::G8000 | Gen::G9000 | Gen::G22000 => 0x000F_FFFF,
            Gen::Ax210 | Gen::Bz => 0x00FF_FFFF,
        }
    }
    const fn free_size(self) -> u64 {
        match self {
            Gen::G7000 | Gen::G8000 => 4,
            Gen::G9000 | Gen::G22000 => 8,
            Gen::Ax210 | Gen::Bz => 16,
        }
    }
    const fn used_size(self) -> u64 {
        match self {
            Gen::G7000 | Gen::G8000 => 0,
            Gen::G9000 | Gen::G22000 | Gen::Bz => 4,
            Gen::Ax210 => 32,
        }
    }
    const fn sw_err(self) -> u32 {
        match self {
            Gen::Bz => 1 << 5,
            _ => 1 << 25,
        }
    }
}

/// What the model is and how it behaves.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The generation.
    pub generation: Gen,
    /// PCI device id.
    pub device_id: u16,
    /// PCI subsystem device id.
    pub subsystem: u16,
    /// `CSR_HW_REV`.
    pub hw_rev: u32,
    /// `CSR_HW_RF_ID`.
    pub hw_rf_id: u32,
    /// The firmware sections the ROM expects (in the DRAM map from 22000
    /// on, in device memory before), in context-info order, with their
    /// device addresses (from the same synthetic file the test loads).
    pub sections: Vec<(Part, u32, Vec<u8>)>,
    /// The image loader the ROM expects (AX210 and later).
    pub iml: Vec<u8>,
    /// Send the version-8 alive layout (else version 3).
    pub alive_v8: bool,
    /// The LMAC error table's SRAM address the alive notification names.
    pub lmac_table: u32,
    /// The UMAC error table's SRAM address.
    pub umac_table: u32,
    /// From the CPU start to `ALIVE`.
    pub alive_latency: Duration,
    /// Times the ME refuses `PCI_OWN_SET` before the host gets the NIC.
    pub me_refusals: u32,
    /// The RF-kill switch is on.
    pub rfkill: bool,
    /// The first TX queue number handed out.
    pub first_txq: u16,
    /// The write pointer a new TX queue starts at.
    pub txq_start: u16,
    /// The firmware has an op mode's half; without, frames are echoed.
    pub op_mode: Option<OpMode>,
}

impl ModelConfig {
    /// An AX200 (22000 family).
    #[must_use]
    pub fn ax200() -> Self {
        Self {
            generation: Gen::G22000,
            device_id: 0x2723,
            subsystem: 0x0080,
            hw_rev: 0x0340,
            hw_rf_id: 0x0010_A100,
            sections: Vec::new(),
            iml: Vec::new(),
            alive_v8: false,
            lmac_table: 0x0080_0000,
            umac_table: 0x0080_4000,
            alive_latency: Duration::from_millis(20),
            me_refusals: 0,
            rfkill: false,
            first_txq: 4,
            txq_start: 0,
            op_mode: None,
        }
    }
    /// An AX210 ("Ty").
    #[must_use]
    pub fn ax210() -> Self {
        Self {
            generation: Gen::Ax210,
            device_id: 0x2725,
            subsystem: 0x0090,
            hw_rev: 0x0420,
            hw_rf_id: 0x0010_D000,
            alive_v8: true,
            ..Self::ax200()
        }
    }
    /// A 7260 (7000 family): MSI, single-queue RX, section-loaded.
    #[must_use]
    pub fn ac7260() -> Self {
        Self {
            generation: Gen::G7000,
            device_id: 0x08B1,
            subsystem: 0x4070,
            hw_rev: 0x0144,
            hw_rf_id: 0,
            ..Self::ax200()
        }
    }
    /// An 8260 (8000 family): as 7260 with the secure-boot handshake.
    #[must_use]
    pub fn ac8260() -> Self {
        Self {
            generation: Gen::G8000,
            device_id: 0x24F3,
            subsystem: 0x0010,
            hw_rev: 0x0201,
            hw_rf_id: 0,
            ..Self::ax200()
        }
    }
    /// An 8265 (8000 family) whose firmware has an op mode's half, with
    /// `networks` in the air.
    #[must_use]
    pub fn ac8265(networks: Vec<Network>) -> Self {
        Self {
            device_id: 0x24FD,
            hw_rev: 0x0230,
            op_mode: Some(OpMode {
                networks,
                ..OpMode::new([2, 0, 0, 0, 0, 1])
            }),
            ..Self::ac8260()
        }
    }
    /// A 9260 (9000 family): MSI-X, multi-queue RX, paging.
    #[must_use]
    pub fn ac9260() -> Self {
        Self {
            generation: Gen::G9000,
            device_id: 0x2526,
            subsystem: 0x0014,
            hw_rev: 0x0321,
            hw_rf_id: 0x0010_5100,
            ..Self::ax200()
        }
    }
    /// A BE200 ("Gl", Bz family).
    #[must_use]
    pub fn bz() -> Self {
        Self {
            generation: Gen::Bz,
            device_id: 0x272b,
            subsystem: 0x0000,
            hw_rev: 0x0470,
            hw_rf_id: 0x0011_3000,
            alive_v8: true,
            ..Self::ax200()
        }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::ax210()
    }
}

/// Faults only the device can express.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The firmware asserts with these LMAC and UMAC error ids: tables in
    /// SRAM, `SW_ERR` raised.
    Assert {
        /// LMAC `error_id`.
        lmac: u32,
        /// UMAC `error_id`.
        umac: u32,
    },
    /// A DMA hardware error (`HW_ERR`).
    HwError,
    /// The next `n` commands get no response.
    MuteCommands(u32),
    /// The next RB is returned with id 0.
    BadRb,
    /// The alive notification carries this status.
    AliveStatus(u16),
    /// The firmware never sends its alive notification.
    NoAlive,
}

/// Where the firmware is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwState {
    /// No firmware.
    Off,
    /// Loaded; `ALIVE` due at this time.
    Loading(Instant),
    /// `ALIVE` raised; the notification goes out once RBs are posted.
    AliveRaised,
    /// Running.
    Running,
    /// Asserted or reset away.
    Dead,
}

/// What the model saw (for assertions).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Stats {
    /// Successful ROM boots.
    pub boots: u32,
    /// Why the last boot was refused, if it was.
    pub boot_error: Option<&'static str>,
    /// Commands consumed: `(group, opcode, payload)`.
    pub commands: Vec<(u8, u8, Vec<u8>)>,
    /// Frames transmitted: `(queue, tx command bytes, payload)`.
    pub frames: Vec<(u16, Vec<u8>, Vec<u8>)>,
    /// Software resets.
    pub resets: u32,
    /// NMIs the host forced.
    pub nmis: u32,
    /// Reset handshakes the host asked for.
    pub handshakes: u32,
    /// Firmware chunks the FH service channel moved (before 22000).
    pub chunks: u32,
    /// The paging blocks the firmware was given and found intact.
    pub paging_blocks: Option<u32>,
    /// Hardware queues the scheduler was told about (`SCD_QUEUE_CFG`).
    pub scd_queues: Vec<u16>,
    /// Every host sequence the model refused (a wrong register order, an
    /// unprogrammed queue, a bad byte count): empty on a correct driver.
    pub violations: Vec<&'static str>,
}

#[derive(Debug, Clone, Copy)]
struct Boot {
    free: u64,
    used: u64,
    status: u64,
    rxq_size: u32,
    cmdq: u64,
    cmdq_size: u32,
}

#[derive(Debug, Clone, Copy)]
struct TxQ {
    tfdq: u64,
    size: u32,
    read: u32,
}

/// The software NIC.
#[derive(Debug)]
pub struct IwlModel {
    cfg: ModelConfig,
    bus: Presence,
    hw_if_config: u32,
    gp_cntrl: u32,
    csr_reset: u32,
    csr_int: u32,
    int_mask: u32,
    msix: bool,
    msix_fh: u32,
    msix_fh_mask: u32,
    msix_hw: u32,
    msix_hw_mask: u32,
    plain: HashMap<usize, u32>,
    ctxt_ba: u64,
    ctxt_addr: u64,
    iml_addr: u64,
    iml_size: u32,
    ict: Option<(u64, u32)>,
    prph: HashMap<u32, u32>,
    prph_raddr: u32,
    prph_waddr: u32,
    mem_addr: u32,
    sram: HashMap<u32, u32>,
    refusals: u32,
    rfkill: bool,
    fw: FwState,
    boot: Option<Boot>,
    rx_fw_read: u32,
    rx_host_write: u32,
    rx_used_write: u32,
    rx_pending: VecDeque<(PacketHeader, Vec<u8>)>,
    cmd_read: u32,
    txqs: HashMap<u16, TxQ>,
    next_qid: u16,
    mute: u32,
    bad_rb: bool,
    alive_status: u16,
    no_alive: bool,
    stats: Stats,
    ld: gen1::Loader,
    mem_waddr: u32,
    wrptrs: HashMap<u16, u32>,
    brain: mvm::Brain,
}

/// `CSR_HW_IF_CONFIG_REG_PCI_OWN_SET`.
const PCI_OWN_SET: u32 = 1 << 22;
/// `CSR_AUTO_FUNC_BOOT_ENA`.
const AUTO_FUNC_BOOT_ENA: u32 = 1 << 1;
/// `UREG_DOORBELL_TO_ISR6_*` / `UREG_NIC_SET_NMI_DRIVER_*` handshake vs NMI.
const fn handshake_value(v: u32) -> bool {
    v == 0b11 || v == (1 << 24) | (1 << 25)
}

impl IwlModel {
    /// A NIC with `cfg`, present, powered down.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            refusals: cfg.me_refusals,
            rfkill: cfg.rfkill,
            next_qid: cfg.first_txq,
            cfg,
            bus: Presence::new(0x4000),
            hw_if_config: 0,
            gp_cntrl: 0,
            csr_reset: 0,
            csr_int: 0,
            int_mask: 0,
            msix: false,
            msix_fh: 0,
            msix_fh_mask: !0,
            msix_hw: 0,
            msix_hw_mask: !0,
            plain: HashMap::new(),
            ctxt_ba: 0,
            ctxt_addr: 0,
            iml_addr: 0,
            iml_size: 0,
            ict: None,
            prph: HashMap::new(),
            prph_raddr: 0,
            prph_waddr: 0,
            mem_addr: 0,
            sram: HashMap::new(),
            fw: FwState::Off,
            boot: None,
            rx_fw_read: 0,
            rx_host_write: 0,
            rx_used_write: 0,
            rx_pending: VecDeque::new(),
            cmd_read: 0,
            txqs: HashMap::new(),
            mute: 0,
            bad_rb: false,
            alive_status: 0xCAFE,
            no_alive: false,
            stats: Stats::default(),
            ld: gen1::Loader::default(),
            mem_waddr: 0,
            wrptrs: HashMap::new(),
            brain: mvm::Brain::default(),
        }
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// What the model saw.
    #[must_use]
    pub const fn stats(&self) -> &Stats {
        &self.stats
    }
    /// The firmware state.
    #[must_use]
    pub const fn fw_state(&self) -> FwState {
        self.fw
    }
    /// The TX queues allocated: `(qid, entries)`.
    #[must_use]
    pub fn txqs(&self) -> Vec<(u16, u32)> {
        let mut v: Vec<_> = self.txqs.iter().map(|(q, t)| (*q, t.size)).collect();
        v.sort_unstable();
        v
    }
    /// Leave the bus.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Flip the RF-kill switch (raises `RF_KILL`).
    pub fn set_rfkill(&mut self, on: bool) {
        self.rfkill = on;
        self.raise(1 << 7, 1 << 7, 0);
    }

    /// Inject a device fault.
    pub fn inject(&mut self, cx: &mut Ctx, f: Fault) {
        match f {
            Fault::Assert { lmac, umac } => self.assert(cx, lmac, umac),
            Fault::HwError => self.raise(1 << 29, 1 << 29, 0),
            Fault::MuteCommands(n) => self.mute = n,
            Fault::BadRb => self.bad_rb = true,
            Fault::AliveStatus(s) => self.alive_status = s,
            Fault::NoAlive => self.no_alive = true,
        }
    }

    /// Send a notification from the firmware (an op-mode event, a frame).
    pub fn notify(&mut self, cx: &mut Ctx, opcode: u8, grp: u8, payload: &[u8]) {
        self.push_rx(cx, opcode, grp, Seq(0x8000), payload.to_vec());
    }

    fn owned(&self) -> bool {
        self.hw_if_config & PCI_OWN_SET != 0
    }

    fn active(&self) -> bool {
        // INIT_DONE (pre-Bz) or MAC_INIT (Bz)
        self.gp_cntrl & ((1 << 2) | (1 << 6)) != 0
    }

    fn read_gp_cntrl(&self) -> u32 {
        let mut v = self.gp_cntrl & !((1 << 0) | (1 << 20) | (1 << 27) | (1 << 28));
        if self.active() {
            v |= 1 << 0;
            if self.gp_cntrl & ((1 << 21) | (1 << 6)) != 0 {
                v |= 1 << 20;
            }
        }
        if !self.rfkill {
            v |= 1 << 27;
        }
        if self.gp_cntrl & (1 << 29) != 0 {
            v |= 1 << 28;
        }
        v
    }

    /// Raise a cause: `inta` in `CSR_INT` (and the ICT table), or in MSI-X
    /// mode `hw`/`fh` in the cause registers.
    fn raise(&mut self, inta: u32, hw: u32, fh: u32) {
        if self.msix {
            self.msix_hw |= hw;
            self.msix_fh |= fh;
        } else {
            self.csr_int |= inta;
        }
    }

    /// Write an ICT entry for `inta` (the device's half of
    /// `iwl_pcie_int_cause_ict()`).
    fn ict_write(&mut self, cx: &mut Ctx, inta: u32) {
        if self.msix {
            return;
        }
        if let Some((base, idx)) = self.ict {
            let e = (inta & 0xff) | ((inta >> 16) & 0xff00);
            cx.write_u32_le(hw::BusAddr(base + u64::from(idx) * 4), e);
            self.ict = Some((base, (idx + 1) & 1023));
        }
    }

    fn reset(&mut self) {
        self.stats.resets += 1;
        self.hw_if_config &= !(PCI_OWN_SET | AUTO_FUNC_BOOT_ENA);
        self.gp_cntrl = 0;
        self.csr_reset = 0;
        self.fw = FwState::Off;
        self.boot = None;
        self.rx_pending.clear();
        self.txqs.clear();
        self.next_qid = self.cfg.first_txq;
        self.cmd_read = 0;
        // UREG_CHICK (MSI vs MSI-X) survives SHRD_HW_RST: Linux selects it
        // once in start_hw and restarts the firmware after a stop without
        // selecting it again.
        self.prph.clear();
        // The FH (the RX/TX DMA configuration, the TFD ring bases, the
        // service channel) comes back zeroed.
        self.plain.retain(|o, _| !(0x1000..0x2000).contains(o));
        self.ld = gen1::Loader::default();
        self.wrptrs.clear();
        self.brain = mvm::Brain::default();
        self.stats.scd_queues.clear();
    }

    fn assert(&mut self, cx: &mut Ctx, lmac: u32, umac: u32) {
        let mut l = [0u32; 38];
        l[0] = 1;
        l[1] = lmac;
        l[16] = 77;
        let mut u = [0u32; 15];
        u[0] = 1;
        u[1] = umac;
        for (i, w) in l.iter().enumerate() {
            self.sram.insert(self.cfg.lmac_table + 4 * i as u32, *w);
        }
        for (i, w) in u.iter().enumerate() {
            self.sram.insert(self.cfg.umac_table + 4 * i as u32, *w);
        }
        self.fw = FwState::Dead;
        self.raise(1 << 25, self.cfg.generation.sw_err(), 0);
        self.ict_write(cx, 1 << 25);
    }

    // ------------------------------------------------------------------
    // The ROM
    // ------------------------------------------------------------------

    fn rd64(cx: &Ctx, a: u64) -> u64 {
        cx.read_u64_le(hw::BusAddr(a))
    }

    fn check_dram(&self, cx: &Ctx, map: u64) -> Result<(), &'static str> {
        let mut idx = [0usize; 3];
        for (part, _, body) in &self.cfg.sections {
            let (arr, i) = match part {
                Part::Umac => (0, &mut idx[1]),
                Part::Lmac => (1, &mut idx[0]),
                Part::Paging => (2, &mut idx[2]),
            };
            let addr = Self::rd64(cx, map + (arr * 64 + *i as u64) * 8);
            *i += 1;
            if addr == 0 {
                return Err("missing DRAM map entry");
            }
            let mut got = vec![0u8; body.len()];
            cx.read(hw::BusAddr(addr), &mut got);
            if &got != body {
                return Err("section contents differ");
            }
        }
        Ok(())
    }

    fn start_cpu(&mut self, cx: &mut Ctx) {
        let g = self.cfg.generation;
        let r = match g {
            Gen::G7000 | Gen::G8000 | Gen::G9000 => self.boot_gen1(),
            Gen::G22000 => self.boot_v1(cx),
            Gen::Ax210 | Gen::Bz => self.boot_v2(cx),
        };
        match r {
            Ok(b) => {
                self.boot = Some(b);
                self.stats.boots += 1;
                self.stats.boot_error = None;
                if !g.gen1() {
                    // gen1: the host configured (and stocked) the RX DMA
                    // before the load.
                    self.rx_fw_read = 0;
                    self.rx_host_write = 0;
                    self.rx_used_write = 0;
                }
                self.cmd_read = 0;
                let at = cx.now() + self.cfg.alive_latency;
                self.fw = FwState::Loading(at);
                cx.wake_at(at);
            }
            Err(e) => self.stats.boot_error = Some(e),
        }
    }

    fn boot_v1(&self, cx: &Ctx) -> Result<Boot, &'static str> {
        let c = self.ctxt_ba;
        if c == 0 {
            return Err("no context info address");
        }
        let mut head = [0u8; 64];
        cx.read(hw::BusAddr(c), &mut head);
        if u16::from_le_bytes([head[4], head[5]]) != 1792 / 4 {
            return Err("context info size");
        }
        if u16::from_le_bytes([head[0], head[1]]) != self.cfg.hw_rev as u16 {
            return Err("context info mac id");
        }
        let flags = u32::from_le_bytes(head[8..12].try_into().unwrap());
        if flags & 0x100 == 0 {
            return Err("TFD format not long");
        }
        let cb = (flags >> 4) & 0xf;
        self.check_dram(cx, c + 192)?;
        let q = |o: usize| u64::from_le_bytes(head[o..o + 8].try_into().unwrap());
        Ok(Boot {
            free: q(24),
            used: q(32),
            status: q(40),
            rxq_size: 1 << cb,
            cmdq: q(48),
            cmdq_size: 1 << (u32::from(head[56]) + 3),
        })
    }

    fn boot_v2(&self, cx: &Ctx) -> Result<Boot, &'static str> {
        if self.hw_if_config & AUTO_FUNC_BOOT_ENA == 0 || self.ctxt_addr == 0 {
            return Err("self-load not enabled");
        }
        let mut b = [0u8; 104];
        cx.read(hw::BusAddr(self.ctxt_addr), &mut b);
        let v2 = ContextInfoV2::decode(&b);
        let mut iml = vec![0u8; self.iml_size as usize];
        cx.read(hw::BusAddr(self.iml_addr), &mut iml);
        if iml != self.cfg.iml {
            return Err("IML differs");
        }
        let mut sc = [0u8; 124];
        cx.read(hw::BusAddr(v2.prph_scratch), &mut sc);
        if u16::from_le_bytes([sc[0], sc[1]]) != self.cfg.hw_rev as u16 {
            return Err("scratch mac id");
        }
        let flags = u32::from_le_bytes(sc[8..12].try_into().unwrap());
        if flags & (1 << 17) == 0 || flags & 0xC0000 != 0xC0000 {
            return Err("MTR mode/format");
        }
        if v2.prph_scratch_size < 1660 {
            return Err("scratch size");
        }
        self.check_dram(cx, v2.prph_scratch + 124)?;
        Ok(Boot {
            free: u64::from_le_bytes(sc[48..56].try_into().unwrap()),
            used: v2.used_rbd,
            status: v2.rx_status,
            rxq_size: v2.rx_queue_size,
            cmdq: v2.cmd_queue,
            cmdq_size: v2.cmd_queue_size,
        })
    }

    // ------------------------------------------------------------------
    // RX
    // ------------------------------------------------------------------

    fn push_rx(&mut self, cx: &mut Ctx, opcode: u8, grp: u8, seq: Seq, payload: Vec<u8>) {
        let hdr = PacketHeader {
            len_n_flags: payload.len() as u32 + 4,
            opcode,
            group: grp,
            seq,
        };
        self.rx_pending.push_back((hdr, payload));
        self.drain_rx(cx);
    }

    fn drain_rx(&mut self, cx: &mut Ctx) {
        let Some(b) = self.boot else { return };
        let mask = b.rxq_size - 1;
        let g = self.cfg.generation;
        let mut delivered = false;
        while self.rx_fw_read != self.rx_host_write {
            let Some((hdr, payload)) = self.rx_pending.pop_front() else {
                break;
            };
            let fa = b.free + u64::from(self.rx_fw_read) * g.free_size();
            let (vid, addr) = match g {
                // The single queue: `addr >> 8`, no id.
                Gen::G7000 | Gen::G8000 => (0, u64::from(cx.read_u32_le(hw::BusAddr(fa))) << 8),
                Gen::G9000 | Gen::G22000 => {
                    let w = Self::rd64(cx, fa);
                    ((w & 0xfff) as u16, w & !0xfff)
                }
                Gen::Ax210 | Gen::Bz => {
                    let mut d = [0u8; 2];
                    cx.read(hw::BusAddr(fa), &mut d);
                    (u16::from_le_bytes(d), Self::rd64(cx, fa + 8))
                }
            };
            let mut pkt = hdr.encode().to_vec();
            pkt.extend_from_slice(&payload);
            let end = (pkt.len() + 63) & !63;
            pkt.resize(end, 0);
            pkt.extend_from_slice(&0x5555_0000u32.to_le_bytes());
            cx.write(hw::BusAddr(addr), &pkt);
            let vid = if std::mem::take(&mut self.bad_rb) {
                0
            } else {
                vid
            };
            if !g.legacy_rx() {
                let ua = b.used + u64::from(self.rx_used_write) * g.used_size();
                let mut d = vec![0u8; g.used_size() as usize];
                match g {
                    Gen::Ax210 => d[4..6].copy_from_slice(&vid.to_le_bytes()),
                    Gen::Bz => d[..2].copy_from_slice(&vid.to_le_bytes()),
                    _ => d[..4].copy_from_slice(&u32::from(vid).to_le_bytes()),
                }
                cx.write(hw::BusAddr(ua), &d);
            }
            self.rx_used_write = (self.rx_used_write + 1) & mask;
            self.rx_fw_read = (self.rx_fw_read + 1) & mask;
            cx.write(
                hw::BusAddr(b.status),
                &(self.rx_used_write as u16).to_le_bytes(),
            );
            delivered = true;
        }
        if delivered {
            self.raise(1 << 31, 0, 1);
            self.ict_write(cx, 1 << 31);
        }
    }

    // ------------------------------------------------------------------
    // Commands and TX
    // ------------------------------------------------------------------

    /// The TBs of the TFD at `tfd`, each read from host memory.
    fn gather(&self, cx: &Ctx, tfd: u64) -> Vec<Vec<u8>> {
        let tbs: Vec<(u64, usize)> = if self.cfg.generation.gen1() {
            let mut t = [0u8; 128];
            cx.read(hw::BusAddr(tfd), &mut t);
            let n = (t[3] & 0x1f) as usize;
            (0..n.min(20))
                .map(|i| {
                    let (a, l) = iwlwifi::wire::tfd::decode_tb_gen1(&t, i);
                    (a, usize::from(l))
                })
                .collect()
        } else {
            let mut t = [0u8; 256];
            cx.read(hw::BusAddr(tfd), &mut t);
            let n = (u16::from_le_bytes([t[0], t[1]]) & 0x1f) as usize;
            (0..n.min(25))
                .map(|i| {
                    let o = 2 + i * 10;
                    let len = u16::from_le_bytes([t[o], t[o + 1]]) as usize;
                    (
                        u64::from_le_bytes(t[o + 2..o + 10].try_into().unwrap()),
                        len,
                    )
                })
                .collect()
        };
        tbs.into_iter()
            .map(|(addr, len)| {
                let mut b = vec![0u8; len];
                cx.read(hw::BusAddr(addr), &mut b);
                b
            })
            .collect()
    }

    fn run_commands(&mut self, cx: &mut Ctx, write: u32) {
        let Some(b) = self.boot else { return };
        if self.fw != FwState::Running {
            return;
        }
        let g = self.cfg.generation;
        let max = g.max_tfd();
        if g.gen1()
            && self.cmd_read != write & (max - 1)
            && let Err(e) = self.scd_ready(0)
        {
            self.stats.violations.push(e);
            return;
        }
        while self.cmd_read != write & (max - 1) {
            // gen1: the TFD at the full pointer; gen2: at the slot.
            let (ring, tsz) = if g.gen1() {
                (self.cmdq_ring(), 128)
            } else {
                (b.cmdq, 256)
            };
            let slot = if g.gen1() {
                self.cmd_read
            } else {
                self.cmd_read & (b.cmdq_size - 1)
            };
            let tbs = self.gather(cx, ring + u64::from(slot) * tsz);
            self.cmd_read = (self.cmd_read + 1) & (max - 1);
            let bytes: Vec<u8> = tbs.concat();
            if bytes.len() < 4 {
                continue;
            }
            let (opc, grp) = (bytes[0], bytes[1]);
            let seq = Seq(u16::from_le_bytes([bytes[2], bytes[3]]));
            // gen1 sends group 0 with the 4-byte header.
            let (payload, version) = if g.gen1() && grp == group::LEGACY {
                (bytes[4..].to_vec(), 0)
            } else {
                if bytes.len() < 8 {
                    continue;
                }
                let len = u16::from_le_bytes([bytes[4], bytes[5]]) as usize;
                (bytes[8..(8 + len).min(bytes.len())].to_vec(), bytes[7])
            };
            self.stats.commands.push((grp, opc, payload.clone()));
            if self.mute > 0 {
                self.mute -= 1;
                continue;
            }
            let id = CmdId::wide(grp, opc).with_version(version);
            let rsp = if grp == group::LEGACY && opc == op::ECHO_CMD {
                payload
            } else if g.gen1() {
                self.gen1_command(cx, id, &payload)
            } else if let Some(add) = decode_add(id, &payload) {
                let q = self.next_qid;
                self.next_qid += 1;
                self.txqs.insert(
                    q,
                    TxQ {
                        tfdq: add.tfdq_addr,
                        size: add.size,
                        read: u32::from(self.cfg.txq_start),
                    },
                );
                let mut r = q.to_le_bytes().to_vec();
                r.extend_from_slice(&[0, 0]);
                r.extend_from_slice(&self.cfg.txq_start.to_le_bytes());
                r.extend_from_slice(&[0, 0]);
                r
            } else {
                vec![0; 4]
            };
            self.push_rx(cx, opc, grp, seq, rsp);
        }
    }

    fn run_tx(&mut self, cx: &mut Ctx, qid: u16, write: u32) {
        if self.fw != FwState::Running {
            return;
        }
        let Some(mut q) = self.txqs.get(&qid).copied() else {
            return;
        };
        let g = self.cfg.generation;
        let max = g.max_tfd();
        if g.gen1()
            && q.read != write & (max - 1)
            && let Err(e) = self.scd_ready(qid)
        {
            self.stats.violations.push(e);
            return;
        }
        while q.read != write & (max - 1) {
            let (slot, tsz) = if g.gen1() {
                (q.read, 128)
            } else {
                (q.read & (q.size - 1), 256)
            };
            let tbs = self.gather(cx, q.tfdq + u64::from(slot) * tsz);
            let ptr = q.read;
            q.read = (q.read + 1) & (max - 1);
            if tbs.len() < 2 {
                continue;
            }
            let cmd = [tbs[0].as_slice(), tbs[1].as_slice()].concat();
            if g.gen1()
                && let Err(e) = self.check_tx_gen1(cx, qid, ptr, q.tfdq, &cmd)
            {
                self.stats.violations.push(e);
                continue;
            }
            let seq = Seq(u16::from_le_bytes([cmd[2], cmd[3]]));
            let payload: Vec<u8> = tbs[2..].concat();
            self.stats
                .frames
                .push((qid, cmd[4..].to_vec(), payload.clone()));
            if self.cfg.op_mode.is_some() {
                self.op_sent(cx, qid, seq, &cmd, q.read);
                continue;
            }
            // struct iwl_tx_resp: frame_count 1, byte_cnt, tx_queue, one
            // agg_tx_status, then the SCD SSN.
            let mut r = vec![0u8; 48];
            r[0] = 1;
            r[30..32].copy_from_slice(&(payload.len() as u16).to_le_bytes());
            r[36..38].copy_from_slice(&qid.to_le_bytes());
            r[42..44].copy_from_slice(&seq.0.to_le_bytes());
            r[44..48].copy_from_slice(&(q.read & 0xfff).to_le_bytes());
            self.push_rx(cx, op::TX_CMD, group::LEGACY, seq, r);
            self.push_rx(
                cx,
                op::REPLY_RX_MPDU_CMD,
                group::LEGACY,
                Seq(0x8000),
                payload,
            );
        }
        self.txqs.insert(qid, q);
    }

    fn alive_packet(&self) -> Vec<u8> {
        let mut b = vec![0u8; if self.cfg.alive_v8 { 152 } else { 68 }];
        b[0..2].copy_from_slice(&self.alive_status.to_le_bytes());
        // lmac_data[0]: ucode_major/minor, then dbg_ptrs.error_event_table_ptr at +16
        b[4..8].copy_from_slice(&77u32.to_le_bytes());
        b[20..24].copy_from_slice(&self.cfg.lmac_table.to_le_bytes());
        let umac = if self.cfg.alive_v8 { 100 } else { 52 };
        b[umac..umac + 4].copy_from_slice(&77u32.to_le_bytes());
        // error_info_addr with the cache-control bits Linux masks off
        b[umac + 8..umac + 12].copy_from_slice(&(self.cfg.umac_table | 0xC000_0000).to_le_bytes());
        b
    }

    // ------------------------------------------------------------------
    // Periphery and doorbells
    // ------------------------------------------------------------------

    fn prph_read(&self, addr: u32) -> u32 {
        if !self.owned() {
            return 0xa5a5_a5a2;
        }
        let g = self.cfg.generation;
        let u = g.umac();
        if addr == prph::RFH_GEN_STATUS || addr == (prph::RFH_GEN_STATUS_AX210 + u) & g.prph_mask()
        {
            return prph::RXF_DMA_IDLE;
        }
        self.prph.get(&addr).copied().unwrap_or(0)
    }

    fn prph_write(&mut self, cx: &mut Ctx, addr: u32, v: u32) {
        if !self.owned() {
            return;
        }
        let g = self.cfg.generation;
        let u = g.umac();
        let m = g.prph_mask();
        self.prph.insert(addr, v);
        if g.gen1() && self.gen1_prph_write(cx, addr, v) {
            return;
        }
        if addr == (prph::UREG_CPU_INIT_RUN + u) & m && v == 1 && g != Gen::Bz && !g.gen1() {
            self.start_cpu(cx);
        } else if addr == (prph::UREG_CHICK + u) & m {
            self.msix = v & prph::UREG_CHICK_MSIX_ENABLE != 0;
        } else if (addr == (prph::UREG_NIC_SET_NMI_DRIVER + u) & m
            && matches!(g, Gen::G22000 | Gen::G9000))
            || (addr == prph::DEVICE_SET_NMI_REG & m && g.legacy_rx())
            || (addr == (prph::UREG_DOORBELL_TO_ISR6 + u) & m && g == Gen::Ax210)
        {
            self.doorbell(cx, v);
        }
    }

    fn doorbell(&mut self, cx: &mut Ctx, v: u32) {
        if handshake_value(v) {
            self.stats.handshakes += 1;
            if self.fw == FwState::Running {
                self.fw = FwState::Dead;
                self.raise(1 << 2, 1 << 2, 0);
            }
        } else if v != 0 {
            self.stats.nmis += 1;
            if matches!(self.fw, FwState::Running | FwState::AliveRaised) {
                self.assert(cx, 0x66, 0x66);
            }
        }
    }
}

impl DwordRegs for IwlModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        match offset {
            o if o == CSR_HW_IF_CONFIG_REG.offset => self.hw_if_config,
            o if o == CSR_INT.offset => self.csr_int,
            o if o == CSR_INT_MASK.offset => self.int_mask,
            o if o == CSR_RESET.offset => {
                let mut v = self.csr_reset;
                if v & (1 << 9) != 0 {
                    v |= 1 << 8;
                }
                v
            }
            o if o == CSR_GP_CNTRL.offset => self.read_gp_cntrl(),
            o if o == CSR_HW_REV.offset => self.cfg.hw_rev,
            o if o == CSR_HW_RF_ID.offset => self.cfg.hw_rf_id,
            o if o == HBUS_TARG_PRPH_RDAT.offset => self.prph_read(self.prph_raddr),
            o if o == HBUS_TARG_MEM_RDAT.offset => {
                let a = self.mem_addr;
                self.mem_addr = a.wrapping_add(4);
                if self.owned() {
                    self.sram.get(&a).copied().unwrap_or(0)
                } else {
                    0xa5a5_a5a2
                }
            }
            o if o == CSR_MSIX_FH_INT_CAUSES_AD.offset => self.msix_fh,
            o if o == CSR_MSIX_FH_INT_MASK_AD.offset => self.msix_fh_mask,
            o if o == FH_UCODE_LOAD_STATUS.offset => self.ld.status,
            // Every TX DMA channel idle; the RX channel idle.
            o if o == FH_TSSR_TX_STATUS_REG.offset => 0x00ff_0000,
            o if o == FH_MEM_RSSR_RX_STATUS_REG.offset => 1 << 24,
            o if o == CSR_MSIX_HW_INT_CAUSES_AD.offset => self.msix_hw,
            o if o == CSR_MSIX_HW_INT_MASK_AD.offset => self.msix_hw_mask,
            o => self.plain.get(&o).copied().unwrap_or(0),
        }
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        match offset {
            o if o == CSR_HW_IF_CONFIG_REG.offset => {
                let own = v & PCI_OWN_SET != 0 && self.hw_if_config & PCI_OWN_SET == 0;
                let mut nv = v & !PCI_OWN_SET;
                if v & PCI_OWN_SET != 0 {
                    if own && self.refusals > 0 {
                        self.refusals -= 1;
                    } else {
                        nv |= PCI_OWN_SET;
                    }
                }
                self.hw_if_config = nv;
            }
            o if o == CSR_INT.offset => self.csr_int &= !v,
            o if o == CSR_INT_MASK.offset => self.int_mask = v,
            o if o == CSR_FH_INT_STATUS.offset => {}
            o if o == CSR_RESET.offset => {
                if v & (1 << 7) != 0 {
                    self.reset();
                } else if v == 0 && self.cfg.generation == Gen::G7000 && self.ld.any_loaded() {
                    // iwl_pcie_load_given_ucode(): "release CPU reset"
                    self.csr_reset = 0;
                    self.release_cpu(cx);
                } else {
                    if v & (1 << 1) != 0 {
                        self.stats.nmis += 1;
                        if self.fw == FwState::Running {
                            self.assert(cx, 0x66, 0x66);
                        }
                    }
                    self.csr_reset = v & !((1 << 1) | (1 << 7));
                }
            }
            o if o == CSR_GP_CNTRL.offset => {
                if v & (1 << 31) != 0 {
                    self.reset();
                    return;
                }
                let start = v & (1 << 7) != 0 && self.gp_cntrl & (1 << 7) == 0;
                self.gp_cntrl = v;
                if start && self.cfg.generation == Gen::Bz {
                    self.start_cpu(cx);
                }
            }
            o if o == CSR_CTXT_INFO_BA.offset => {
                self.ctxt_ba = (self.ctxt_ba & !0xffff_ffff) | u64::from(v);
            }
            o if o == CSR_CTXT_INFO_BA.offset + 4 => {
                self.ctxt_ba = (self.ctxt_ba & 0xffff_ffff) | (u64::from(v) << 32);
            }
            o if o == CSR_CTXT_INFO_ADDR.offset => {
                self.ctxt_addr = (self.ctxt_addr & !0xffff_ffff) | u64::from(v);
            }
            o if o == CSR_CTXT_INFO_ADDR.offset + 4 => {
                self.ctxt_addr = (self.ctxt_addr & 0xffff_ffff) | (u64::from(v) << 32);
            }
            o if o == CSR_IML_DATA_ADDR.offset => {
                self.iml_addr = (self.iml_addr & !0xffff_ffff) | u64::from(v);
            }
            o if o == CSR_IML_DATA_ADDR.offset + 4 => {
                self.iml_addr = (self.iml_addr & 0xffff_ffff) | (u64::from(v) << 32);
            }
            o if o == CSR_IML_SIZE_ADDR.offset => self.iml_size = v,
            o if o == CSR_DRAM_INT_TBL_REG.offset => {
                self.ict = (v & (1 << 31) != 0).then(|| (u64::from(v & 0x00FF_FFFF) << 12, 0));
            }
            o if o == CSR_DOORBELL_VECTOR.offset => {
                if self.cfg.generation == Gen::Bz {
                    self.doorbell(cx, v);
                }
            }
            o if o == HBUS_TARG_PRPH_RADDR.offset => {
                self.prph_raddr = v & self.cfg.generation.prph_mask();
            }
            o if o == HBUS_TARG_PRPH_WADDR.offset => {
                self.prph_waddr = v & self.cfg.generation.prph_mask();
            }
            o if o == HBUS_TARG_PRPH_WDAT.offset => {
                let a = self.prph_waddr;
                self.prph_write(cx, a, v);
            }
            o if o == HBUS_TARG_MEM_RADDR.offset => self.mem_addr = v,
            o if o == HBUS_TARG_MEM_WADDR.offset => self.mem_waddr = v,
            o if o == HBUS_TARG_MEM_WDAT.offset => {
                let a = self.mem_waddr;
                self.mem_waddr = a.wrapping_add(4);
                if self.owned() {
                    self.sram.insert(a, v);
                }
            }
            o if o == HBUS_TARG_WRPTR.offset && self.cfg.generation.gen1() => {
                // ptr | queue << 8
                let (q, ptr) = ((v >> 8) as u16, v & 0xff);
                self.wrptrs.insert(q, ptr);
                if q == 0 {
                    self.run_commands(cx, ptr);
                } else {
                    self.run_tx(cx, q, ptr);
                }
            }
            o if (0x1000..0x2000).contains(&o) && self.cfg.generation.gen1() => {
                self.plain.insert(o, v);
                self.fh_write(cx, o, v);
            }
            o if o == HBUS_TARG_WRPTR.offset => {
                let q = v >> 16;
                if q >= 512 {
                    if q == 512 {
                        self.rx_host_write = v & 0xfff;
                        self.drain_rx(cx);
                        self.fw_after_restock(cx);
                    }
                } else if q == 0 {
                    self.run_commands(cx, v & 0xffff);
                } else {
                    self.run_tx(cx, q as u16, v & 0xffff);
                }
            }
            o if o == RFH_Q0_FRBDCB_WIDX_TRG.offset => {
                self.rx_host_write = v;
                self.drain_rx(cx);
                self.fw_after_restock(cx);
            }
            o if o == CSR_MSIX_FH_INT_CAUSES_AD.offset => self.msix_fh &= !v,
            o if o == CSR_MSIX_FH_INT_MASK_AD.offset => self.msix_fh_mask = v,
            o if o == CSR_MSIX_HW_INT_CAUSES_AD.offset => self.msix_hw &= !v,
            o if o == CSR_MSIX_HW_INT_MASK_AD.offset => self.msix_hw_mask = v,
            o if o == CSR_MSIX_AUTOMASK_ST_AD.offset => {}
            o => {
                self.plain.insert(o, v);
            }
        }
    }
}

impl Device for IwlModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        sim::catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if let FwState::Loading(at) = self.fw {
            if cx.now() >= at {
                self.fw = FwState::AliveRaised;
                // ALIVE, and on AX210 the IML-done cause the host may spin on.
                self.raise(1 << 0, (1 << 0) | (1 << 1), 0);
                self.ict_write(cx, 1);
                self.fw_after_restock(cx);
            } else {
                return Some(at);
            }
        }
        None
    }

    fn irq_asserted(&self) -> bool {
        if !self.bus.is_present() {
            return false;
        }
        if self.msix {
            (self.msix_fh & !self.msix_fh_mask) != 0 || (self.msix_hw & !self.msix_hw_mask) != 0
        } else {
            self.csr_int & self.int_mask != 0
        }
    }
}

impl IwlModel {
    /// Once the host has posted RBs after `ALIVE`, the firmware reports in.
    fn fw_after_restock(&mut self, cx: &mut Ctx) {
        if self.fw != FwState::AliveRaised || self.rx_host_write == 0 || self.no_alive {
            return;
        }
        self.fw = FwState::Running;
        let p = self.alive_packet();
        self.push_rx(cx, op::UCODE_ALIVE_NTFY, group::LEGACY, Seq(0x8000), p);
    }
}

/// Configuration space for `cfg`: Intel, the device and subsystem ids,
/// class network/other, and a PCIe capability with ASPM L1 and LTR on.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let mut c = ConfigBytes::new()
        .with_id(PciId::new(vendor::INTEL, cfg.device_id))
        .with_subsystem(PciId::new(vendor::INTEL, cfg.subsystem))
        .with_class(0x02_8000);
    // PCI_CAP_ID_EXP: flags, devcap, devctl, devsta, lnkcap, lnkctl (L1 only),
    // lnksta, slot/root registers, devcap2, devctl2 (LTR_EN).
    let mut body = [0u8; 0x3a];
    body[0x10 - 2] = 0b10;
    body[0x28 - 2] = 0x00;
    body[0x29 - 2] = 0x04;
    c.add_capability(0x10, 0x3c, &body);
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ownership_and_access() {
        let mut cx = Ctx::new(hw::BusAddr(0x1000));
        let mut m = IwlModel::new(ModelConfig {
            me_refusals: 1,
            ..ModelConfig::ax210()
        });
        m.mmio_write(&mut cx, 0, Width::W32, u64::from(PCI_OWN_SET));
        assert_eq!(m.mmio_read(&mut cx, 0, Width::W32) as u32 & PCI_OWN_SET, 0);
        m.mmio_write(&mut cx, 0, Width::W32, u64::from(PCI_OWN_SET));
        assert_ne!(m.mmio_read(&mut cx, 0, Width::W32) as u32 & PCI_OWN_SET, 0);
        m.mmio_write(&mut cx, 0x24, Width::W32, 1 << 2);
        assert_eq!(m.mmio_read(&mut cx, 0x24, Width::W32) & 1, 1);
        m.vanish();
        assert_eq!(m.mmio_read(&mut cx, 0x28, Width::W32), 0xffff_ffff);
    }
}

/// A synthetic firmware file for tests and demos (the real blob is the
/// caller's and never in the repo): two LMAC sections, one UMAC section,
/// one paging section, an IML, `CMD_VERSIONS` declaring alive version 8
/// (when `v8`) and the reset-handshake capability.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SyntheticFw {
    /// The file.
    pub file: Vec<u8>,
    /// The sections in context-info order, with their device addresses.
    pub sections: Vec<(Part, u32, Vec<u8>)>,
    /// The image loader.
    pub iml: Vec<u8>,
    /// The sections of the initialization image, if it has one.
    pub init: Vec<(Part, u32, Vec<u8>)>,
}

/// Build a [`SyntheticFw`].
#[must_use]
pub fn synthetic_firmware(v8: bool) -> SyntheticFw {
    use iwlwifi::wire::tlv::{
        CPU1_CPU2_SEPARATOR_SECTION, PAGING_SEPARATOR_SECTION, ty, write_file,
    };
    let pattern = |seed: u8, len: usize| -> Vec<u8> {
        (0..len)
            .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
            .collect()
    };
    let sec = |offset: u32, body: &[u8]| -> Vec<u8> {
        let mut v = offset.to_le_bytes().to_vec();
        v.extend_from_slice(body);
        v
    };
    let lmac0 = pattern(1, 3000);
    let lmac1 = pattern(2, 100);
    let umac0 = pattern(3, 5000);
    let paging = pattern(4, 4096);
    let iml = pattern(5, 1500);
    let secs = [
        sec(0x0040_0000, &lmac0),
        sec(0x0040_4000, &lmac1),
        sec(CPU1_CPU2_SEPARATOR_SECTION, &[]),
        sec(0x0080_0000, &umac0),
        sec(PAGING_SEPARATOR_SECTION, &[]),
        sec(0xAA00_0000, &paging),
    ];
    let versions: Vec<u8> = if v8 { vec![1, 0, 0, 8] } else { vec![] };
    // IWL_UCODE_TLV_CAPA_FW_RESET_HANDSHAKE (57): word 1, bit 25.
    let capa = [1u8, 0, 0, 0, 0, 0, 0, 2];
    let mut tlvs: Vec<(u32, &[u8])> = secs.iter().map(|s| (ty::SEC_RT, s.as_slice())).collect();
    tlvs.push((ty::IML, &iml));
    tlvs.push((ty::CMD_VERSIONS, &versions));
    tlvs.push((ty::ENABLED_CAPABILITIES, &capa));
    tlvs.push((ty::NUM_OF_CPU, &[2, 0, 0, 0]));
    let mut file = vec![0u8; 64 * 1024];
    let n = write_file(&mut file, 0x4d00_5900, 12, &tlvs).unwrap_or(0);
    file.truncate(n);
    SyntheticFw {
        file,
        sections: vec![
            (Part::Lmac, 0x0040_0000, lmac0),
            (Part::Lmac, 0x0040_4000, lmac1),
            (Part::Umac, 0x0080_0000, umac0),
            (Part::Paging, 0xAA00_0000, paging),
        ],
        iml,
        init: Vec::new(),
    }
}

impl ModelConfig {
    /// This configuration expecting `fw`'s sections and IML.
    #[must_use]
    pub fn expecting(mut self, fw: &SyntheticFw) -> Self {
        self.sections.clone_from(&fw.sections);
        self.iml.clone_from(&fw.iml);
        if let Some(m) = &mut self.op_mode {
            m.init.clone_from(&fw.init);
        }
        self
    }
}
