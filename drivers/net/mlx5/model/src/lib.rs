//! # halos-mlx5-model
//!
//! A software ConnectX with a minimal firmware, implementing
//! [`sim::Device`], for exercising `halos-mlx5` against something that
//! behaves like the device the PRM describes:
//!
//! * BAR0: the big-endian initialization segment (`fw_rev`, command
//!   interface revision, command queue address and geometry,
//!   `nic_interface`, the `initializing` handshake, the health buffer and
//!   health counter, the init-segment timeouts) and UAR pages (CQ arm, EQ
//!   consumer-index and BlueFlame send doorbells);
//! * the command interface: entries read from the queue page on a
//!   doorbell, entry signature, token and mailbox chains (block numbers,
//!   tokens, alignment) checked, the output written back through the
//!   output chain, ownership returned after a configurable latency;
//! * a minimal firmware: ENABLE/DISABLE_HCA, QUERY/SET_ISSI,
//!   QUERY/MANAGE_PAGES with boot, init and run-time page accounting,
//!   QUERY/SET_HCA_CAP (general and Ethernet pages), INIT/TEARDOWN_HCA,
//!   UARs, PDs, transport domains, physical-address mkeys, EQs, CQs, TISs,
//!   SQs and RQs with their RST/RDY/ERR states, direct and RSS TIRs, RQTs,
//!   NIC receive flow tables (groups with outer-header criteria, entries
//!   forwarding to a TIR or a higher-level table, the root), vport state,
//!   NIC vport context (MTU), ACCESS_REG (HOST_ENDIANNESS, DTOR, PAOS,
//!   PMTU), with the PRM's state checks;
//! * receive steering: a frame from the wire is dropped while the port is
//!   down or longer than its MTU, else walked from the root table through
//!   the installed rules (first matching entry in index order) to a TIR;
//!   an RSS TIR picks the RQ by the Toeplitz hash of the selected fields
//!   and reports it in the CQE. Nothing arrives without rules;
//! * event queues with owner bits and arming, completion queues with
//!   owner bits, arm sequence and completion events, cyclic send and
//!   receive queues driven by their doorbell records, LSO sends segmented
//!   at their MSS with lengths, sequence numbers and checksums fixed
//!   ([`wire::segment`]), a wire (transmitted frames are kept; [`Mlx5Model::inject_frame`] receives one) and an
//!   optional loopback;
//! * faults: failed, undelivered or dropped commands, a command held
//!   until the host gives pages, page requests, port changes, health
//!   syndromes with reset-for-recovery, a stopped heartbeat, the NIC
//!   interface taken away, a firmware software reset, send errors, and
//!   the device vanishing.
//!
//! It decodes with `mlx5::wire` (the PRM field offsets, the EQE/CQE/WQE
//! codecs); what it *does* with a command is written here, from the PRM
//! and Linux's expectations, independently of the driver.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

use hw::{BusAddr, Instant};
use mlx5::regs::{ADAPTER_PAGE_SIZE, UAR_PAGES, nic_interface, uar};
use mlx5::wire::cmd::{BLOCK_DATA, CmdStatus, Delivery, INLINE, block, blocks_for, entry};
use mlx5::wire::cqe::{Cqe, checks, opcode as cqe_op, syndrome as cqe_synd};
use mlx5::wire::eqe::{EQE_SIZE, Event, eqe_owner_for, event_type, port_subtype};
use mlx5::wire::ifc::{
    self, OBJ_ID, access_register, cmd_hca_cap as cap, cqc, create_cq, create_eq,
    create_flow_table, dest_format, dtor_reg, eqc, eth_cap, flow_context, flow_group, flow_table,
    fte, hca_cap, host_endianness_reg, manage_pages, mbox_in, mbox_out, mkc,
    modify_nic_vport_context, modify_wq, nic_vport_context, opcode as op, paos_reg, pmtu_reg,
    query_issi_out, query_pages, query_vport_state, reg_id, rqc, rqtc, sqc, teardown_hca, tirc,
    tisc, wq,
};
use mlx5::wire::prm::{Fld, get_u64_at, set_u64_at, xor8};
use mlx5::wire::steering::Match;
use mlx5::wire::wqe::{
    CTRL_CQ_UPDATE, CtrlSeg, DataSeg, EthSeg, OPCODE_LSO, OPCODE_NOP, OPCODE_SEND, SEND_WQE_BB,
    wqebbs_for,
};

pub mod wire;
use sim::regfile::DwordRegs;
use sim::{Bus, Ctx, Device, Presence, Width};

/// Static device properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Firmware version (major, minor, sub-minor).
    pub fw: (u16, u16, u16),
    /// `cmd_interface_rev`.
    pub cmdif_rev: u16,
    /// `log_cmdq_size`.
    pub log_cmdq_size: u8,
    /// `log_cmdq_stride`.
    pub log_cmdq_stride: u8,
    /// How long `initializing` stays set after power-on or a reset.
    pub pre_init: Duration,
    /// How long `initializing` is set after the command queue address is written.
    pub init_latency: Duration,
    /// Time from a doorbell to a command's completion.
    pub cmd_latency: Duration,
    /// `cmd_exec_to` / `cmd_q_init_to` words (zero: not advertised).
    pub iseg_timeouts: (u32, u32),
    /// Boot pages QUERY_PAGES asks for.
    pub boot_pages: u32,
    /// Init pages QUERY_PAGES asks for.
    pub init_pages: u32,
    /// `supported_issi_dw0`.
    pub issi_supported: u32,
    /// `initializing.fw_reset_supported`.
    pub fw_reset_supported: bool,
    /// `initializing.embedded_cpu`.
    pub embedded_cpu: bool,
    /// Time a firmware software reset takes before `nic_interface` reads DISABLED.
    pub reset_latency: Duration,
    /// `port_type` (1: Ethernet).
    pub port_type: u8,
    /// `log_max_cq_sz`.
    pub log_max_cq_sz: u8,
    /// `log_max_wq_sz`.
    pub log_max_wq_sz: u8,
    /// `log_max_eq_sz`.
    pub log_max_eq_sz: u8,
    /// `log_max_qp` (maximum).
    pub log_max_qp: u8,
    /// `vport_group_manager`.
    pub vport_group_manager: bool,
    /// `eth_net_offloads`.
    pub eth_net_offloads: bool,
    /// `wqe_inline_mode` (2: not required).
    pub wqe_inline_mode: u8,
    /// NIC vport `min_wqe_inline_mode`.
    pub min_inline_mode: u8,
    /// `sw_owner_id` capability.
    pub sw_owner_id: bool,
    /// Permanent MAC address.
    pub mac: [u8; 6],
    /// Vport MTU.
    pub mtu: u16,
    /// The link is up at start.
    pub link_up: bool,
    /// Transmitted frames are also received.
    pub loopback: bool,
    /// Receive completions report verified L3/L4 checksums.
    pub rx_csum_ok: bool,
    /// The health counter advances once per this.
    pub health_tick: Duration,
    /// The port's hardware MTU at power-on (PMTU `admin_mtu`/`oper_mtu`).
    pub port_mtu: u16,
    /// PMTU `max_mtu`.
    pub max_mtu: u16,
    /// The DTOR register's timeout words (Linux reads it when
    /// `iseg_timeouts` are set).
    pub dtor: DtorWords,
}

/// DTOR timeout words (`default_timeout`: the unit in bits 31..29, the
/// value in 19..0).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DtorWords {
    /// `pcie_toggle_to`.
    pub pcie_toggle: u32,
    /// `health_poll_to`.
    pub health_poll: u32,
    /// `fw_reset_to`.
    pub fw_reset: u32,
    /// `reclaim_pages_to`.
    pub reclaim_pages: u32,
    /// `tear_down_to`.
    pub tear_down: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            fw: (16, 35, 2000),
            cmdif_rev: 5,
            log_cmdq_size: 5,
            log_cmdq_stride: 6,
            pre_init: Duration::from_millis(5),
            init_latency: Duration::from_millis(3),
            cmd_latency: Duration::from_micros(20),
            iseg_timeouts: (0, 0),
            boot_pages: 12,
            init_pages: 40,
            issi_supported: 0b11,
            fw_reset_supported: true,
            embedded_cpu: false,
            reset_latency: Duration::from_millis(50),
            port_type: 1,
            log_max_cq_sz: 22,
            log_max_wq_sz: 16,
            log_max_eq_sz: 22,
            log_max_qp: 24,
            vport_group_manager: true,
            eth_net_offloads: true,
            wqe_inline_mode: eth_cap::INLINE_MODE_NOT_REQUIRED as u8,
            min_inline_mode: 0,
            sw_owner_id: true,
            mac: [0x00, 0x02, 0xc9, 0x12, 0x34, 0x56],
            mtu: 1500,
            link_up: true,
            loopback: false,
            rx_csum_ok: true,
            health_tick: Duration::from_millis(100),
            port_mtu: 1522,
            max_mtu: 9978,
            dtor: DtorWords::default(),
        }
    }
}

/// A device-level fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The next command with `opcode` completes with this status and syndrome.
    CmdStatus {
        /// Which command.
        opcode: u16,
        /// `status`.
        status: u8,
        /// `syndrome`.
        syndrome: u32,
    },
    /// The next command with `opcode` is not delivered (`status_own >> 1`).
    CmdDelivery {
        /// Which command.
        opcode: u16,
        /// Delivery status.
        status: u8,
    },
    /// The next command with `opcode` never completes.
    CmdDrop {
        /// Which command.
        opcode: u16,
    },
    /// The next command with `opcode` is held until the host gives `pages`
    /// more pages, which the firmware asks for with a page request.
    CmdNeedsPages {
        /// Which command.
        opcode: u16,
        /// Pages wanted.
        pages: u32,
    },
    /// The health buffer reports `synd`, with reset-for-recovery if `rfr`.
    Health {
        /// Syndrome.
        synd: u8,
        /// Reset for recovery requested.
        rfr: bool,
    },
    /// The health counter stops.
    StopHeartbeat,
    /// `nic_interface` reads this (DISABLED: the firmware was reset by
    /// another function and forgot this one).
    NicInterface(u8),
    /// The next send completes with an error CQE (`MLX5_CQE_REQ_ERR`).
    SendError,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// `initializing` set until `until`; then waiting for the command queue.
    PreInit { until: Instant },
    /// The command queue address is unset.
    WaitCmdq,
    /// Initialising after the address was written.
    Init { until: Instant },
    /// Commands are taken.
    Ready,
    /// A software reset: `nic_interface` reads SW_RESET until `until`, then DISABLED.
    Reset { until: Instant },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Hca {
    Disabled,
    Enabled,
    Initialized,
}

#[derive(Debug, Clone)]
struct EqState {
    base: u64,
    log: u8,
    intr: u16,
    mask: [u64; 4],
    pi: u32,
    ci: u32,
    armed: bool,
}

#[derive(Debug, Clone)]
struct CqState {
    base: u64,
    log: u8,
    eqn: u8,
    dbr: u64,
    pi: u32,
    armed: bool,
    overrun: bool,
}

#[derive(Debug, Clone)]
struct WqState {
    cqn: u32,
    base: u64,
    log: u8,
    dbr: u64,
    state: u32,
    hw_cc: u16,
}

/// A NIC receive flow table.
#[derive(Debug, Clone, Default)]
struct FlowTable {
    level: u8,
    log_size: u8,
    groups: BTreeMap<u32, FlowGroup>,
    entries: BTreeMap<u32, FlowEntry>,
}

#[derive(Debug, Clone, Copy)]
struct FlowGroup {
    start: u32,
    end: u32,
    criteria: Match,
}

#[derive(Debug, Clone, Copy)]
struct FlowEntry {
    group: u32,
    value: Match,
    /// `(destination_type, destination_id)`.
    dest: (u32, u32),
}

/// A TIR: straight to an RQ, or through an RQT by a hash.
#[derive(Debug, Clone, Copy)]
enum Tir {
    Direct(u32),
    Indirect {
        rqt: u32,
        key: [u8; 40],
        l3: u32,
        l4: u32,
        fields: u32,
    },
}

#[derive(Debug, Clone, Copy)]
struct PendingCmd {
    slot: u32,
    ready_at: Instant,
}

/// A command the model executed, for assertions.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Executed {
    /// Opcode.
    pub opcode: u16,
    /// `op_mod`.
    pub op_mod: u16,
    /// Command status returned.
    pub status: u8,
    /// When it completed.
    pub at: Instant,
}

/// The device model.
#[derive(Debug)]
pub struct Mlx5Model {
    cfg: ModelConfig,
    presence: Presence,
    now: Instant,
    phase: Phase,
    cmdq_h: u32,
    cmdq_l: u32,
    nic: u32,
    hca: Hca,
    issi: u16,
    pages: BTreeSet<u64>,
    runtime_need: u32,
    caps_cur: Vec<u8>,
    caps_max: Vec<u8>,
    caps_set: u32,
    pending: Vec<PendingCmd>,
    held: Vec<(u32, u32)>,
    faults: Vec<Fault>,
    health_synd: u8,
    health_rfr: bool,
    heartbeat_stopped_at: Option<u32>,
    uars: BTreeSet<u32>,
    pds: BTreeSet<u32>,
    tds: BTreeSet<u32>,
    mkeys: BTreeSet<u32>,
    eqs: BTreeMap<u8, EqState>,
    cqs: BTreeMap<u32, CqState>,
    tises: BTreeSet<u32>,
    sqs: BTreeMap<u32, WqState>,
    rqs: BTreeMap<u32, WqState>,
    tirs: BTreeMap<u32, Tir>,
    rqts: BTreeMap<u32, Vec<u32>>,
    flow_tables: BTreeMap<u32, FlowTable>,
    root: Option<u32>,
    host_endianness: Option<u8>,
    port_admin_up: bool,
    port_mtu: u16,
    vport_mtu: u16,
    next_id: u32,
    cq_arm_word: BTreeMap<u32, u32>,
    link_up: bool,
    executed: Vec<Executed>,
    tx_frames: Vec<Vec<u8>>,
    asserted: BTreeSet<u16>,
    /// Receive packets dropped for want of a posted buffer.
    pub rx_dropped: u64,
    /// Send WQEs whose index did not match the queue's counter.
    pub bad_wqes: u64,
    /// Doorbells or records that named no object.
    pub bad_doorbells: u64,
    /// Received frames no flow rule accepted.
    pub rx_unsteered: u64,
    /// Received frames longer than the port MTU.
    pub rx_oversize: u64,
}

/// The BAR0 size the model answers on.
pub const BAR_SIZE: usize = UAR_PAGES * ADAPTER_PAGE_SIZE;
/// The first UAR index ALLOC_UAR hands out (the initialization segment
/// occupies the pages below).
pub const FIRST_UAR: u32 = 8;

impl Mlx5Model {
    /// A model with `cfg`, just powered on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            presence: Presence::new(BAR_SIZE),
            now: Instant::ZERO,
            phase: Phase::PreInit {
                until: Instant::ZERO + cfg.pre_init,
            },
            cmdq_h: 0,
            cmdq_l: 0,
            nic: nic_interface::FULL_DRIVER,
            hca: Hca::Disabled,
            issi: 0,
            pages: BTreeSet::new(),
            runtime_need: 0,
            caps_cur: Vec::new(),
            caps_max: Vec::new(),
            caps_set: 0,
            pending: Vec::new(),
            held: Vec::new(),
            faults: Vec::new(),
            health_synd: 0,
            health_rfr: false,
            heartbeat_stopped_at: None,
            uars: BTreeSet::new(),
            pds: BTreeSet::new(),
            tds: BTreeSet::new(),
            mkeys: BTreeSet::new(),
            eqs: BTreeMap::new(),
            cqs: BTreeMap::new(),
            tises: BTreeSet::new(),
            sqs: BTreeMap::new(),
            rqs: BTreeMap::new(),
            tirs: BTreeMap::new(),
            rqts: BTreeMap::new(),
            flow_tables: BTreeMap::new(),
            root: None,
            host_endianness: None,
            port_admin_up: true,
            port_mtu: cfg.port_mtu,
            vport_mtu: cfg.mtu,
            next_id: 1,
            cq_arm_word: BTreeMap::new(),
            link_up: cfg.link_up,
            executed: Vec::new(),
            tx_frames: Vec::new(),
            asserted: BTreeSet::new(),
            rx_dropped: 0,
            bad_wqes: 0,
            bad_doorbells: 0,
            rx_unsteered: 0,
            rx_oversize: 0,
            cfg,
        };
        m.build_caps();
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    fn build_caps(&mut self) {
        let c = &self.cfg;
        let mut max = vec![0u8; hca_cap::CAP_LEN];
        let s = |b: &mut Vec<u8>, f: Fld, v: u32| f.set(b.as_mut_slice(), v);
        s(&mut max, cap::LOG_MAX_QP, u32::from(c.log_max_qp));
        s(&mut max, cap::LOG_MAX_CQ_SZ, u32::from(c.log_max_cq_sz));
        s(&mut max, cap::LOG_MAX_CQ, 24);
        s(&mut max, cap::LOG_MAX_EQ_SZ, u32::from(c.log_max_eq_sz));
        s(&mut max, cap::LOG_MAX_EQ, 8);
        s(&mut max, cap::LOG_MAX_MKEY, 24);
        s(&mut max, cap::PKEY_TABLE_SIZE, 3);
        s(
            &mut max,
            cap::VPORT_GROUP_MANAGER,
            u32::from(c.vport_group_manager),
        );
        s(&mut max, cap::PORT_TYPE, u32::from(c.port_type));
        s(&mut max, cap::NUM_PORTS, 1);
        s(&mut max, cap::CQE_VERSION, 1);
        s(&mut max, cap::CMDIF_CHECKSUM, 3);
        s(
            &mut max,
            cap::ETH_NET_OFFLOADS,
            u32::from(c.eth_net_offloads),
        );
        s(&mut max, cap::UAR_4K, 1);
        s(&mut max, cap::LOG_PG_SZ, 12);
        s(&mut max, cap::BF, 1);
        s(&mut max, cap::LOG_BF_REG_SIZE, 9);
        s(&mut max, cap::MAX_WQE_SZ_SQ, 1024);
        s(&mut max, cap::LOG_MAX_TRANSPORT_DOMAIN, 20);
        s(&mut max, cap::LOG_MAX_PD, 20);
        s(&mut max, cap::LOG_MAX_RQ, 20);
        s(&mut max, cap::LOG_MAX_SQ, 20);
        s(&mut max, cap::LOG_MAX_TIR, 20);
        s(&mut max, cap::LOG_MAX_TIS, 20);
        s(&mut max, cap::LOG_MAX_WQ_SZ, u32::from(c.log_max_wq_sz));
        s(&mut max, cap::MAX_NUM_EQS, 256);
        s(&mut max, cap::SW_OWNER_ID, u32::from(c.sw_owner_id));
        s(&mut max, cap::CACHE_LINE_128BYTE, 1);
        let mut cur = max.clone();
        // What a function starts with before the driver sets its own.
        s(&mut cur, cap::LOG_MAX_QP, 17);
        s(&mut cur, cap::CACHE_LINE_128BYTE, 1);
        self.caps_max = max;
        self.caps_cur = cur;
    }

    fn eth_caps(&self) -> Vec<u8> {
        let mut b = vec![0u8; hca_cap::CAP_LEN];
        eth_cap::CSUM_CAP.set(b.as_mut_slice(), 1);
        eth_cap::VLAN_CAP.set(b.as_mut_slice(), 1);
        eth_cap::MAX_LSO_CAP.set(b.as_mut_slice(), 18);
        eth_cap::WQE_INLINE_MODE.set(b.as_mut_slice(), u32::from(self.cfg.wqe_inline_mode));
        b
    }

    // -- observation ----------------------------------------------------

    /// Commands executed so far.
    #[must_use]
    pub fn executed(&self) -> &[Executed] {
        &self.executed
    }
    /// Opcodes executed so far, in order.
    #[must_use]
    pub fn opcodes(&self) -> Vec<u16> {
        self.executed.iter().map(|e| e.opcode).collect()
    }
    /// Pages the firmware holds.
    #[must_use]
    pub fn pages_held(&self) -> usize {
        self.pages.len()
    }
    /// Is the HCA initialised?
    #[must_use]
    pub fn is_initialized(&self) -> bool {
        self.hca == Hca::Initialized
    }
    /// Is the HCA enabled (or initialised)?
    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.hca != Hca::Disabled
    }
    /// The current general capability's `log_max_qp` (what SET_HCA_CAP left).
    #[must_use]
    pub fn cur_log_max_qp(&self) -> u32 {
        cap::LOG_MAX_QP.get(self.caps_cur.as_slice())
    }
    /// How many SET_HCA_CAP commands were accepted.
    #[must_use]
    pub fn caps_set(&self) -> u32 {
        self.caps_set
    }
    /// Frames sent so far.
    #[must_use]
    pub fn tx_frames(&self) -> &[Vec<u8>] {
        &self.tx_frames
    }
    /// Take the frames sent so far.
    pub fn take_tx_frames(&mut self) -> Vec<Vec<u8>> {
        std::mem::take(&mut self.tx_frames)
    }
    /// Objects alive: (EQs, CQs, SQs, RQs, TIRs, TISs, mkeys, PDs, TDs, UARs).
    #[must_use]
    pub fn objects(&self) -> [usize; 10] {
        [
            self.eqs.len(),
            self.cqs.len(),
            self.sqs.len(),
            self.rqs.len(),
            self.tirs.len(),
            self.tises.len(),
            self.mkeys.len(),
            self.pds.len(),
            self.tds.len(),
            self.uars.len(),
        ]
    }
    /// The state of SQ `sqn` (`MLX5_SQC_STATE_*`).
    #[must_use]
    pub fn sq_state(&self, sqn: u32) -> Option<u32> {
        self.sqs.get(&sqn).map(|s| s.state)
    }
    /// `nic_interface` as it reads now.
    #[must_use]
    pub fn nic_interface(&self) -> u32 {
        self.nic_now()
    }
    /// What HOST_ENDIANNESS was last written with, since the last reset.
    #[must_use]
    pub fn host_endianness(&self) -> Option<u8> {
        self.host_endianness
    }
    /// Steering objects alive: (flow tables, flow groups, flow entries, RQTs).
    #[must_use]
    pub fn steering_objects(&self) -> [usize; 4] {
        [
            self.flow_tables.len(),
            self.flow_tables.values().map(|t| t.groups.len()).sum(),
            self.flow_tables.values().map(|t| t.entries.len()).sum(),
            self.rqts.len(),
        ]
    }
    /// The NIC receive root flow table.
    #[must_use]
    pub fn root_table(&self) -> Option<u32> {
        self.root
    }
    /// The port's administrative state (PAOS).
    #[must_use]
    pub fn port_admin_up(&self) -> bool {
        self.port_admin_up
    }
    /// The port's hardware MTU (PMTU `oper_mtu`) and the vport's.
    #[must_use]
    pub fn mtus(&self) -> (u16, u16) {
        (self.port_mtu, self.vport_mtu)
    }

    // -- injection --------------------------------------------------------

    /// Arm a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Health { synd, rfr } => {
                self.health_synd = synd;
                self.health_rfr = rfr;
            }
            Fault::StopHeartbeat => {
                self.heartbeat_stopped_at = Some(self.health_counter());
            }
            Fault::NicInterface(v) => {
                // DISABLED is what a firmware reset (by another function)
                // leaves: the firmware forgot this function.
                if u32::from(v) == nic_interface::DISABLED {
                    self.reset_state();
                }
                self.nic = u32::from(v);
            }
            _ => self.faults.push(f),
        }
    }

    /// The device falls off the bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    /// The firmware asks for `npages` more pages (negative: offers them
    /// back) through a page-request event.
    pub fn request_pages(&mut self, bus: &mut Bus, npages: i32) {
        if npages > 0 {
            self.runtime_need += npages.unsigned_abs();
        }
        self.post_async(
            bus,
            event_type::PAGE_REQUEST,
            Event::PageRequest {
                function_id: 0,
                npages,
                ec_function: false,
                release_all: false,
            },
        );
    }

    /// The link goes up or down: a port-change event.
    pub fn set_link(&mut self, bus: &mut Bus, up: bool) {
        self.link_up = up;
        let subtype = if up {
            port_subtype::ACTIVE
        } else {
            port_subtype::DOWN
        };
        self.post_async(
            bus,
            event_type::PORT_CHANGE,
            Event::PortChange { port: 1, subtype },
        );
    }

    /// A frame arrives on the wire: dropped while the port is down or if
    /// longer than its MTU, else steered from the NIC receive root table
    /// through the installed rules to a TIR and the RQ it picks. Returns
    /// whether a buffer took it.
    pub fn inject_frame(&mut self, bus: &mut Bus, frame: &[u8]) -> bool {
        if !self.port_admin_up || !self.link_up {
            self.rx_dropped += 1;
            return false;
        }
        if frame.len() + eth::frame::ETH_FCS_LEN > usize::from(self.port_mtu) {
            self.rx_oversize += 1;
            return false;
        }
        let Some((rqn, hash)) = self.steer(frame) else {
            self.rx_unsteered += 1;
            return false;
        };
        self.receive(bus, rqn, frame, hash)
    }

    /// The RQ (and the hash that picked it) the rules send `frame` to.
    fn steer(&self, frame: &[u8]) -> Option<(u32, u32)> {
        let p = wire::parse(frame);
        let fields = Match {
            dmac: p.dmac,
            ethertype: p.ethertype,
            ip_protocol: p.ip_protocol,
        };
        let mut table = self.root?;
        // levels only rise, so a walk is at most as long as the tables
        for _ in 0..=self.flow_tables.len() {
            let t = self.flow_tables.get(&table)?;
            let e = t.entries.values().find(|e| {
                t.groups
                    .get(&e.group)
                    .is_some_and(|g| masked_eq(&g.criteria, &e.value, &fields))
            })?;
            match e.dest {
                (dest_format::TYPE_FLOW_TABLE, id) => table = id,
                (dest_format::TYPE_TIR, id) => return self.tir_target(id, &p),
                _ => return None,
            }
        }
        None
    }

    fn tir_target(&self, tirn: u32, p: &wire::Parsed) -> Option<(u32, u32)> {
        match *self.tirs.get(&tirn)? {
            Tir::Direct(rqn) => Some((rqn, 0)),
            Tir::Indirect {
                rqt,
                key,
                l3,
                l4,
                fields,
            } => {
                let table = self.rqts.get(&rqt)?;
                let v6 = p.ethertype == eth::frame::ETH_P_IPV6;
                let l3_ok = !p.src.is_empty() && u32::from(v6) == l3;
                let ports = fields & (tirc::SEL_L4_SPORT | tirc::SEL_L4_DPORT) != 0;
                let proto = if l4 == tirc::L4_UDP {
                    eth::ip::IPPROTO_UDP
                } else {
                    eth::ip::IPPROTO_TCP
                };
                let l4_ok = !ports || (p.ip_protocol == proto && p.ports.is_some());
                let hash = if l3_ok && l4_ok {
                    let mut input = Vec::new();
                    if fields & tirc::SEL_SRC_IP != 0 {
                        input.extend_from_slice(&p.src);
                    }
                    if fields & tirc::SEL_DST_IP != 0 {
                        input.extend_from_slice(&p.dst);
                    }
                    let (sp, dp) = p.ports.unwrap_or((0, 0));
                    if fields & tirc::SEL_L4_SPORT != 0 {
                        input.extend_from_slice(&sp.to_be_bytes());
                    }
                    if fields & tirc::SEL_L4_DPORT != 0 {
                        input.extend_from_slice(&dp.to_be_bytes());
                    }
                    eth::rss::toeplitz(&key, &input)
                } else {
                    0
                };
                let rqn = table[hash as usize % table.len()];
                Some((rqn, hash))
            }
        }
    }

    // -- registers -------------------------------------------------------

    fn health_counter(&self) -> u32 {
        if let Some(c) = self.heartbeat_stopped_at {
            return c;
        }
        let t = self.cfg.health_tick.as_nanos().max(1) as u64;
        ((self.now.as_nanos() / t) as u32) & 0xff_ffff
    }

    fn nic_now(&self) -> u32 {
        match self.phase {
            Phase::Reset { until } if self.now < until => nic_interface::SW_RESET,
            _ => self.nic,
        }
    }

    fn initializing(&self) -> bool {
        match self.phase {
            Phase::PreInit { until } | Phase::Init { until } => self.now < until,
            Phase::Reset { .. } => true,
            Phase::WaitCmdq | Phase::Ready => false,
        }
    }

    fn advance(&mut self) {
        match self.phase {
            Phase::PreInit { until } if self.now >= until => self.phase = Phase::WaitCmdq,
            Phase::Init { until } if self.now >= until => self.phase = Phase::Ready,
            Phase::Reset { until } if self.now >= until => {
                self.nic = nic_interface::DISABLED;
                self.phase = Phase::WaitCmdq;
            }
            _ => {}
        }
    }

    fn dword(&self, off: usize) -> u32 {
        let c = &self.cfg;
        match off {
            0x000 => (u32::from(c.fw.1) << 16) | u32::from(c.fw.0),
            0x004 => (u32::from(c.cmdif_rev) << 16) | u32::from(c.fw.2),
            0x010 => self.cmdq_h,
            0x014 => {
                (self.cmdq_l & !0xfff)
                    | (self.nic_now() << 8)
                    | (u32::from(c.log_cmdq_size) << 4)
                    | u32::from(c.log_cmdq_stride)
            }
            0x1fc => {
                (u32::from(self.initializing()) << 31)
                    | (u32::from(c.fw_reset_supported) << 30)
                    | (1 << 24)
                    | (u32::from(c.embedded_cpu) << 23)
            }
            0x230 => (u32::from(c.fw.0) << 16) | u32::from(c.fw.1),
            0x234 => 0x20d,
            0x238 => {
                if self.health_synd != 0 {
                    (u32::from(self.health_rfr) << 31) | (1 << 27) | (3 << 24)
                } else {
                    0
                }
            }
            0x23c => u32::from(self.health_synd) << 16,
            0xff8 => c.iseg_timeouts.0,
            0xffc => c.iseg_timeouts.1,
            0x1000 => (self.now.as_nanos() >> 32) as u32,
            0x1004 => self.now.as_nanos() as u32,
            0x1010 => self.health_counter(),
            _ => 0,
        }
    }

    fn write_reg(&mut self, bus: &mut Bus, off: usize, v: u32) {
        match off {
            0x010 => self.cmdq_h = v,
            0x014 => {
                let nic = (v >> 8) & 7;
                if nic == nic_interface::SW_RESET {
                    if self.cfg.fw_reset_supported {
                        self.sw_reset();
                    }
                    return;
                }
                self.cmdq_l = v & !0xfff;
                self.nic = nic;
                if matches!(self.phase, Phase::WaitCmdq | Phase::Ready) {
                    self.phase = Phase::Init {
                        until: self.now + self.cfg.init_latency,
                    };
                }
            }
            0x018 => self.doorbell(bus, v),
            o if o >= uar::page(FIRST_UAR) => self.uar_write(bus, o, v),
            _ => {}
        }
    }

    /// `nic_interface = SW_RESET`: the firmware resets; everything the
    /// host gave it is forgotten.
    fn sw_reset(&mut self) {
        self.phase = Phase::Reset {
            until: self.now + self.cfg.reset_latency,
        };
        self.reset_state();
        self.health_synd = 0;
        self.health_rfr = false;
        self.heartbeat_stopped_at = None;
    }

    fn reset_state(&mut self) {
        self.hca = Hca::Disabled;
        self.pages.clear();
        self.runtime_need = 0;
        self.pending.clear();
        self.held.clear();
        self.uars.clear();
        self.pds.clear();
        self.tds.clear();
        self.mkeys.clear();
        self.eqs.clear();
        self.cqs.clear();
        self.tises.clear();
        self.sqs.clear();
        self.rqs.clear();
        self.tirs.clear();
        self.rqts.clear();
        self.flow_tables.clear();
        self.root = None;
        self.host_endianness = None;
        self.cq_arm_word.clear();
        self.asserted.clear();
        self.build_caps();
    }

    // -- the command interface -----------------------------------------------

    fn doorbell(&mut self, bus: &mut Bus, v: u32) {
        if !matches!(self.phase, Phase::Ready) {
            self.bad_doorbells += 1;
            return;
        }
        for slot in 0..32 {
            if v & (1 << slot) != 0 {
                if slot >= 1 << self.cfg.log_cmdq_size {
                    self.bad_doorbells += 1;
                    continue;
                }
                self.pending.push(PendingCmd {
                    slot,
                    ready_at: self.now + self.cfg.cmd_latency,
                });
            }
        }
        self.run_due(bus);
    }

    fn cmdq_base(&self) -> u64 {
        (u64::from(self.cmdq_h) << 32) | u64::from(self.cmdq_l & !0xfff)
    }

    fn run_due(&mut self, bus: &mut Bus) {
        let now = self.now;
        let mut i = 0;
        while i < self.pending.len() {
            if self.pending[i].ready_at <= now {
                let p = self.pending.remove(i);
                self.execute(bus, p.slot);
            } else {
                i += 1;
            }
        }
        // Commands held for pages complete once the host gave them.
        if self.runtime_need == 0 && !self.held.is_empty() {
            let held = std::mem::take(&mut self.held);
            for (slot, _) in held {
                self.execute(bus, slot);
            }
        }
    }

    fn take_fault(&mut self, opcode: u16) -> Option<Fault> {
        let pos = self.faults.iter().position(|f| match *f {
            Fault::CmdStatus { opcode: o, .. }
            | Fault::CmdDelivery { opcode: o, .. }
            | Fault::CmdDrop { opcode: o }
            | Fault::CmdNeedsPages { opcode: o, .. } => o == opcode,
            _ => false,
        })?;
        Some(self.faults.remove(pos))
    }

    /// Read a mailbox chain of `n` blocks from `ptr`; `Err` is the
    /// delivery status.
    fn read_chain(
        bus: &Bus,
        mut ptr: u64,
        n: usize,
        token: u8,
        data: &mut Vec<u8>,
    ) -> Result<(), u8> {
        for k in 0..n {
            if ptr == 0 || !ptr.is_multiple_of(512) {
                return Err(Delivery::IN_PTR_ALIGN_ERR.0);
            }
            let mut b = vec![0u8; block::SIZE];
            bus.read(BusAddr(ptr), &mut b);
            let num = u32::from_be_bytes(
                b[block::BLOCK_NUM..block::BLOCK_NUM + 4]
                    .try_into()
                    .unwrap(),
            );
            if num != k as u32 {
                return Err(Delivery::BAD_BLK_NUM_ERR.0);
            }
            if b[block::TOKEN] != token {
                return Err(Delivery::TOK_ERR.0);
            }
            data.extend_from_slice(&b[..BLOCK_DATA]);
            ptr = u64::from_be_bytes(b[block::NEXT..block::NEXT + 8].try_into().unwrap());
        }
        Ok(())
    }

    fn check_out_chain(bus: &Bus, mut ptr: u64, n: usize, token: u8) -> Result<Vec<u64>, u8> {
        let mut blocks = Vec::new();
        for k in 0..n {
            if ptr == 0 || !ptr.is_multiple_of(512) {
                return Err(Delivery::OUT_PTR_ALIGN_ERR.0);
            }
            let mut b = vec![0u8; block::SIZE];
            bus.read(BusAddr(ptr), &mut b);
            let num = u32::from_be_bytes(
                b[block::BLOCK_NUM..block::BLOCK_NUM + 4]
                    .try_into()
                    .unwrap(),
            );
            if num != k as u32 || b[block::TOKEN] != token {
                return Err(Delivery::BAD_BLK_NUM_ERR.0);
            }
            blocks.push(ptr);
            ptr = u64::from_be_bytes(b[block::NEXT..block::NEXT + 8].try_into().unwrap());
        }
        Ok(blocks)
    }

    fn execute(&mut self, bus: &mut Bus, slot: u32) {
        let at = self.cmdq_base() + (u64::from(slot) << self.cfg.log_cmdq_stride);
        let mut e = [0u8; entry::SIZE];
        bus.read(BusAddr(at), &mut e);
        if e[entry::STATUS_OWN] & 1 == 0 {
            self.bad_doorbells += 1;
            return;
        }
        let be32 = |b: &[u8]| u32::from_be_bytes(b[..4].try_into().unwrap());
        let be64 = |b: &[u8]| u64::from_be_bytes(b[..8].try_into().unwrap());
        let inlen = be32(&e[entry::INLEN..]) as usize;
        let outlen = be32(&e[entry::OUTLEN..]) as usize;
        let token = e[entry::TOKEN];
        let mut input = e[entry::IN..entry::IN + INLINE].to_vec();
        let opcode = mbox_in::OPCODE.get(input.as_slice()) as u16;
        let op_mod = mbox_in::OP_MOD.get(input.as_slice()) as u16;
        let mut delivery = 0u8;
        if e[entry::TYPE] != mlx5::wire::cmd::TYPE_PCIE_CMD_IF_TRANSPORT {
            delivery = Delivery::CMD_DESCR_ERR.0;
        } else if xor8(&e) != 0xff {
            delivery = Delivery::SIGNAT_ERR.0;
        }
        if delivery == 0
            && let Err(d) = Self::read_chain(
                bus,
                be64(&e[entry::IN_PTR..]),
                blocks_for(inlen),
                token,
                &mut input,
            )
        {
            delivery = d;
        }
        let out_blocks = if delivery == 0 {
            match Self::check_out_chain(bus, be64(&e[entry::OUT_PTR..]), blocks_for(outlen), token)
            {
                Ok(b) => b,
                Err(d) => {
                    delivery = d;
                    Vec::new()
                }
            }
        } else {
            Vec::new()
        };
        input.resize(inlen.max(INLINE), 0);
        let mut out = vec![0u8; outlen.max(INLINE)];
        if delivery == 0 {
            match self.take_fault(opcode) {
                Some(Fault::CmdDrop { .. }) => return,
                Some(Fault::CmdDelivery { status, .. }) => delivery = status,
                Some(Fault::CmdStatus {
                    status, syndrome, ..
                }) => {
                    mbox_out::STATUS.set(out.as_mut_slice(), u32::from(status));
                    mbox_out::SYNDROME.set(out.as_mut_slice(), syndrome);
                }
                Some(Fault::CmdNeedsPages { pages, .. }) => {
                    self.held.push((slot, pages));
                    self.request_pages(bus, pages.cast_signed());
                    return;
                }
                _ => {
                    let (status, syndrome) =
                        match self.command(bus, opcode, op_mod, &input, &mut out) {
                            Ok(()) => (0, 0),
                            Err(s) => (s.0, 0x1000 | u32::from(opcode)),
                        };
                    if status != 0 {
                        out.fill(0);
                        mbox_out::STATUS.set(out.as_mut_slice(), u32::from(status));
                        mbox_out::SYNDROME.set(out.as_mut_slice(), syndrome);
                    }
                }
            }
        }
        // Write the output back: inline, then the chain.
        e[entry::OUT..entry::OUT + INLINE].copy_from_slice(&out[..INLINE]);
        for (k, b) in out_blocks.iter().enumerate() {
            let from = INLINE + k * BLOCK_DATA;
            let to = (from + BLOCK_DATA).min(out.len());
            if from < to {
                bus.write(BusAddr(*b), &out[from..to]);
            }
        }
        bus.write(
            BusAddr(at + entry::OUT as u64),
            &e[entry::OUT..entry::OUT + INLINE],
        );
        bus.write(BusAddr(at + entry::STATUS_OWN as u64), &[delivery << 1]);
        self.executed.push(Executed {
            opcode,
            op_mod,
            status: out[0],
            at: self.now,
        });
    }

    fn alloc_id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    #[allow(clippy::too_many_lines, clippy::many_single_char_names)]
    fn command(
        &mut self,
        bus: &mut Bus,
        opcode: u16,
        op_mod: u16,
        i: &[u8],
        o: &mut [u8],
    ) -> Result<(), CmdStatus> {
        let init = self.hca == Hca::Initialized;
        let need_init = |ok: bool| {
            if ok {
                Ok(())
            } else {
                Err(CmdStatus::BAD_SYS_STATE_ERR)
            }
        };
        match opcode {
            op::ENABLE_HCA => {
                if self.hca != Hca::Disabled {
                    return Err(CmdStatus::BAD_SYS_STATE_ERR);
                }
                self.hca = Hca::Enabled;
            }
            op::DISABLE_HCA => {
                self.reset_state();
            }
            op::QUERY_ISSI => {
                query_issi_out::CURRENT_ISSI.set(o, u32::from(self.issi));
                query_issi_out::SUPPORTED_ISSI_DW0.set(o, self.cfg.issi_supported);
            }
            op::SET_ISSI => {
                let v = ifc::set_issi_in::CURRENT_ISSI.get(i);
                if v >= 32 || self.cfg.issi_supported & (1 << v) == 0 {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                self.issi = v as u16;
            }
            op::QUERY_PAGES => {
                let have = self.pages.len() as u32;
                let want = match op_mod {
                    query_pages::OP_MOD_BOOT => self.cfg.boot_pages,
                    query_pages::OP_MOD_INIT => self.cfg.boot_pages + self.cfg.init_pages,
                    _ => have + self.runtime_need,
                };
                query_pages::NUM_PAGES.set(o, want.saturating_sub(have));
            }
            op::MANAGE_PAGES => self.manage_pages(op_mod, i, o)?,
            op::QUERY_HCA_CAP => {
                let src = match (op_mod >> 1, op_mod & 1) {
                    (hca_cap::GENERAL, 0) => self.caps_max.clone(),
                    (hca_cap::GENERAL, _) => self.caps_cur.clone(),
                    (hca_cap::ETHERNET_OFFLOADS, _) => self.eth_caps(),
                    _ => return Err(CmdStatus::BAD_PARAM_ERR),
                };
                o[hca_cap::CAPABILITY..hca_cap::LEN].copy_from_slice(&src);
            }
            op::SET_HCA_CAP => {
                if self.hca != Hca::Enabled || op_mod >> 1 != hca_cap::GENERAL {
                    return Err(CmdStatus::BAD_SYS_STATE_ERR);
                }
                let new = &i[hca_cap::CAPABILITY..hca_cap::LEN];
                // The fields a driver may set; the rest are read-only.
                for f in [
                    cap::PKEY_TABLE_SIZE,
                    cap::LOG_MAX_QP,
                    cap::CMDIF_CHECKSUM,
                    cap::UAR_4K,
                    cap::LOG_UAR_PAGE_SZ,
                    cap::CACHE_LINE_128BYTE,
                    cap::DCT,
                    cap::RELEASE_ALL_PAGES,
                ] {
                    let v = f.get(new);
                    if v > f.get(self.caps_max.as_slice())
                        && f != cap::LOG_UAR_PAGE_SZ
                        && f != cap::PKEY_TABLE_SIZE
                    {
                        return Err(CmdStatus::BAD_PARAM_ERR);
                    }
                    f.set(self.caps_cur.as_mut_slice(), v);
                }
                self.caps_set += 1;
            }
            op::INIT_HCA => {
                if self.hca != Hca::Enabled {
                    return Err(CmdStatus::BAD_SYS_STATE_ERR);
                }
                if (self.pages.len() as u32) < self.cfg.boot_pages + self.cfg.init_pages {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                self.hca = Hca::Initialized;
            }
            op::TEARDOWN_HCA => {
                need_init(init)?;
                if teardown_hca::PROFILE.get(i) == u32::from(teardown_hca::FORCE_CLOSE) {
                    teardown_hca::FORCE_STATE.set(o, 0);
                }
                let pages = std::mem::take(&mut self.pages);
                let need = self.runtime_need;
                self.reset_state();
                self.pages = pages;
                self.runtime_need = need;
                self.hca = Hca::Enabled;
            }
            op::ALLOC_UAR => {
                need_init(init)?;
                let u = FIRST_UAR + self.uars.len() as u32;
                self.uars.insert(u);
                OBJ_ID.set(o, u);
            }
            op::DEALLOC_UAR => {
                if !self.uars.remove(&OBJ_ID.get(i)) {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::ALLOC_PD | op::ALLOC_TRANSPORT_DOMAIN => {
                need_init(init)?;
                let id = self.alloc_id();
                if opcode == op::ALLOC_PD {
                    self.pds.insert(id);
                } else {
                    self.tds.insert(id);
                }
                OBJ_ID.set(o, id);
            }
            op::DEALLOC_PD => {
                if !self.pds.remove(&OBJ_ID.get(i)) {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::DEALLOC_TRANSPORT_DOMAIN => {
                if !self.tds.remove(&OBJ_ID.get(i)) {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::CREATE_MKEY => {
                need_init(init)?;
                let at = ifc::create_mkey::MKC;
                if !self.pds.contains(&mkc::PD.at(at).get(i))
                    || mkc::ACCESS_MODE_1_0.at(at).get(i) != mkc::ACCESS_MODE_PA
                    || mkc::LENGTH64.at(at).get(i) != 1
                {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let id = self.alloc_id();
                self.mkeys.insert(id);
                OBJ_ID.set(o, id);
            }
            op::DESTROY_MKEY => {
                if !self.mkeys.remove(&OBJ_ID.get(i)) {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::CREATE_EQ => {
                need_init(init)?;
                let at = create_eq::EQC;
                let log = eqc::LOG_EQ_SIZE.at(at).get(i) as u8;
                if log > self.cfg.log_max_eq_sz || !self.uars.contains(&eqc::UAR_PAGE.at(at).get(i))
                {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let mut mask = [0u64; 4];
                for (k, m) in mask.iter_mut().enumerate() {
                    *m = get_u64_at(i, create_eq::EVENT_BITMASK, k);
                }
                let eqn = (1..=255u8)
                    .find(|n| !self.eqs.contains_key(n))
                    .ok_or(CmdStatus::NO_RES_ERR)?;
                self.eqs.insert(
                    eqn,
                    EqState {
                        base: get_u64_at(i, create_eq::PAS, 0),
                        log,
                        intr: eqc::INTR.at(at).get(i) as u16,
                        mask,
                        pi: 0,
                        ci: 0,
                        armed: false,
                    },
                );
                create_eq::EQ_NUMBER.set(o, u32::from(eqn));
            }
            op::DESTROY_EQ => {
                let eqn = create_eq::EQ_NUMBER.get(i) as u8;
                if self.cqs.values().any(|c| c.eqn == eqn) {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                if self.eqs.remove(&eqn).is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::CREATE_CQ => {
                need_init(init)?;
                let at = create_cq::CQC;
                let log = cqc::LOG_CQ_SIZE.at(at).get(i) as u8;
                let eqn = cqc::C_EQN.at(at).get(i) as u8;
                if log > self.cfg.log_max_cq_sz
                    || !self.eqs.contains_key(&eqn)
                    || !self.uars.contains(&cqc::UAR_PAGE.at(at).get(i))
                    || cqc::CQE_SZ.at(at).get(i) != cqc::CQE_SZ_64
                {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let cqn = self.alloc_id();
                self.cqs.insert(
                    cqn,
                    CqState {
                        base: get_u64_at(i, create_cq::PAS, 0),
                        log,
                        eqn,
                        dbr: cqc::DBR_ADDR.at(at).get(i),
                        pi: 0,
                        armed: false,
                        overrun: false,
                    },
                );
                OBJ_ID.set(o, cqn);
            }
            op::DESTROY_CQ => {
                let cqn = OBJ_ID.get(i);
                if self
                    .sqs
                    .values()
                    .chain(self.rqs.values())
                    .any(|w| w.cqn == cqn)
                {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                if self.cqs.remove(&cqn).is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::CREATE_TIS => {
                need_init(init)?;
                if !self
                    .tds
                    .contains(&tisc::TRANSPORT_DOMAIN.at(ifc::CTX).get(i))
                {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let id = self.alloc_id();
                self.tises.insert(id);
                OBJ_ID.set(o, id);
            }
            op::DESTROY_TIS => {
                let t = OBJ_ID.get(i);
                if self.sqs.is_empty() && self.tises.remove(&t) {
                } else if !self.tises.contains(&t) {
                    return Err(CmdStatus::BAD_RES_ERR);
                } else {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
            }
            op::CREATE_SQ | op::CREATE_RQ => {
                need_init(init)?;
                let sq = opcode == op::CREATE_SQ;
                let c = ifc::CTX;
                let w = c + if sq { sqc::WQ } else { rqc::WQ };
                let cqn = if sq {
                    sqc::CQN.at(c).get(i)
                } else {
                    rqc::CQN.at(c).get(i)
                };
                let stride = wq::LOG_WQ_STRIDE.at(w).get(i);
                let log = wq::LOG_WQ_SZ.at(w).get(i) as u8;
                let bad = !self.cqs.contains_key(&cqn)
                    || !self.pds.contains(&wq::PD.at(w).get(i))
                    || wq::WQ_TYPE.at(w).get(i) != wq::TYPE_CYCLIC
                    || log > self.cfg.log_max_wq_sz
                    || stride != if sq { 6 } else { 4 }
                    || (sq
                        && (!self.tises.contains(&sqc::TIS_NUM_0.at(c).get(i))
                            || !self.uars.contains(&wq::UAR_PAGE.at(w).get(i))))
                    || (sq && self.cfg.wqe_inline_mode as u32 == eth_cap::INLINE_MODE_L2);
                if bad {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let state = if sq {
                    sqc::STATE.at(c).get(i)
                } else {
                    rqc::STATE.at(c).get(i)
                };
                if state != sqc::STATE_RST {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let id = self.alloc_id();
                let s = WqState {
                    cqn,
                    base: get_u64_at(i, w + wq::PAS, 0),
                    log,
                    dbr: wq::DBR_ADDR.at(w).get(i),
                    state,
                    hw_cc: 0,
                };
                if sq {
                    self.sqs.insert(id, s);
                } else {
                    self.rqs.insert(id, s);
                }
                OBJ_ID.set(o, id);
            }
            op::MODIFY_SQ | op::MODIFY_RQ => {
                let sq = opcode == op::MODIFY_SQ;
                let n = modify_wq::NUMBER.get(i);
                let cur = modify_wq::CUR_STATE.get(i);
                let to = if sq {
                    sqc::STATE.at(ifc::CTX).get(i)
                } else {
                    rqc::STATE.at(ifc::CTX).get(i)
                };
                let map = if sq { &mut self.sqs } else { &mut self.rqs };
                let Some(s) = map.get_mut(&n) else {
                    return Err(CmdStatus::BAD_RES_ERR);
                };
                if s.state != cur {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                let ok = matches!((cur, to), (0, 1) | (1 | 3, 0 | 3));
                if !ok {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                s.state = to;
                if to == sqc::STATE_RST {
                    s.hw_cc = 0;
                }
            }
            op::DESTROY_SQ => {
                if self.sqs.remove(&OBJ_ID.get(i)).is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::DESTROY_RQ => {
                let rqn = OBJ_ID.get(i);
                let direct = self
                    .tirs
                    .values()
                    .any(|t| matches!(t, Tir::Direct(r) if *r == rqn));
                if direct || self.rqts.values().any(|t| t.contains(&rqn)) {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                if self.rqs.remove(&rqn).is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::CREATE_TIR => {
                need_init(init)?;
                let c = ifc::CTX;
                if !self.tds.contains(&tirc::TRANSPORT_DOMAIN.at(c).get(i)) {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let tir = match tirc::DISP_TYPE.at(c).get(i) {
                    tirc::DISP_TYPE_DIRECT => {
                        let rqn = tirc::INLINE_RQN.at(c).get(i);
                        if !self.rqs.contains_key(&rqn) {
                            return Err(CmdStatus::BAD_PARAM_ERR);
                        }
                        Tir::Direct(rqn)
                    }
                    tirc::DISP_TYPE_INDIRECT => {
                        let rqt = tirc::INDIRECT_TABLE.at(c).get(i);
                        // only the Toeplitz function is modelled
                        if !self.rqts.contains_key(&rqt)
                            || tirc::RX_HASH_FN.at(c).get(i) != tirc::RX_HASH_FN_TOEPLITZ
                        {
                            return Err(CmdStatus::BAD_PARAM_ERR);
                        }
                        let mut key = [0u8; 40];
                        key.copy_from_slice(
                            &i[c + tirc::RX_HASH_TOEPLITZ_KEY..][..tirc::TOEPLITZ_KEY_LEN],
                        );
                        Tir::Indirect {
                            rqt,
                            key,
                            l3: tirc::OUTER_L3_PROT_TYPE.at(c).get(i),
                            l4: tirc::OUTER_L4_PROT_TYPE.at(c).get(i),
                            fields: tirc::OUTER_SELECTED_FIELDS.at(c).get(i),
                        }
                    }
                    _ => return Err(CmdStatus::BAD_PARAM_ERR),
                };
                let id = self.alloc_id();
                self.tirs.insert(id, tir);
                OBJ_ID.set(o, id);
            }
            op::DESTROY_TIR => {
                let t = OBJ_ID.get(i);
                if self.dest_in_use(dest_format::TYPE_TIR, t) {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                if self.tirs.remove(&t).is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::CREATE_RQT => {
                need_init(init)?;
                let c = ifc::CTX;
                let max = rqtc::RQT_MAX_SIZE.at(c).get(i) as usize;
                let n = rqtc::RQT_ACTUAL_SIZE.at(c).get(i) as usize;
                if n == 0 || n > max || !n.is_power_of_two() || c + rqtc::RQ_NUM + 4 * n > i.len() {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let rqns: Vec<u32> = (0..n)
                    .map(|k| rqtc::RQ_NUM_FLD.at(c + rqtc::RQ_NUM + 4 * k).get(i))
                    .collect();
                if rqns.iter().any(|r| !self.rqs.contains_key(r)) {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let id = self.alloc_id();
                self.rqts.insert(id, rqns);
                OBJ_ID.set(o, id);
            }
            op::DESTROY_RQT => {
                let t = OBJ_ID.get(i);
                if self
                    .tirs
                    .values()
                    .any(|x| matches!(x, Tir::Indirect { rqt, .. } if *rqt == t))
                {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                if self.rqts.remove(&t).is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::CREATE_FLOW_TABLE
            | op::DESTROY_FLOW_TABLE
            | op::SET_FLOW_TABLE_ROOT
            | op::CREATE_FLOW_GROUP
            | op::DESTROY_FLOW_GROUP
            | op::SET_FLOW_TABLE_ENTRY
            | op::DELETE_FLOW_TABLE_ENTRY => {
                need_init(init)?;
                self.flow_command(opcode, op_mod, i, o)?;
            }
            op::ACCESS_REG => self.access_reg(op_mod, i, o)?,
            op::MODIFY_NIC_VPORT_CONTEXT => {
                need_init(init)?;
                if modify_nic_vport_context::FIELD_SELECT_MTU.get(i) != 0 {
                    let mtu = nic_vport_context::MTU
                        .at(modify_nic_vport_context::CONTEXT)
                        .get(i) as u16;
                    if mtu > self.cfg.max_mtu {
                        return Err(CmdStatus::BAD_PARAM_ERR);
                    }
                    self.vport_mtu = mtu;
                }
            }
            op::QUERY_VPORT_STATE => {
                need_init(init)?;
                query_vport_state::STATE.set(o, u32::from(self.link_up && self.port_admin_up));
                query_vport_state::ADMIN_STATE.set(o, 1);
                query_vport_state::MAX_TX_SPEED.set(o, 1000);
            }
            op::QUERY_NIC_VPORT_CONTEXT => {
                need_init(init)?;
                let at = nic_vport_context::CONTEXT;
                let m = self.cfg.mac;
                nic_vport_context::MTU
                    .at(at)
                    .set(o, u32::from(self.vport_mtu));
                nic_vport_context::MIN_WQE_INLINE_MODE
                    .at(at)
                    .set(o, u32::from(self.cfg.min_inline_mode));
                nic_vport_context::PERMANENT_ADDRESS_47_32
                    .at(at)
                    .set(o, u32::from(u16::from_be_bytes([m[0], m[1]])));
                nic_vport_context::PERMANENT_ADDRESS_31_0
                    .at(at)
                    .set(o, u32::from_be_bytes([m[2], m[3], m[4], m[5]]));
            }
            _ => return Err(CmdStatus::BAD_OP_ERR),
        }
        let _ = bus;
        Ok(())
    }

    /// Does a flow entry forward to `(ty, id)`?
    fn dest_in_use(&self, ty: u32, id: u32) -> bool {
        self.flow_tables
            .values()
            .any(|t| t.entries.values().any(|e| e.dest == (ty, id)))
    }

    /// The flow-steering commands of the NIC receive namespace.
    #[allow(clippy::too_many_lines)]
    fn flow_command(
        &mut self,
        opcode: u16,
        op_mod: u16,
        i: &[u8],
        o: &mut [u8],
    ) -> Result<(), CmdStatus> {
        if flow_table::TABLE_TYPE.get(i) != flow_table::NIC_RX {
            return Err(CmdStatus::BAD_PARAM_ERR);
        }
        let tid = flow_table::TABLE_ID.get(i);
        match opcode {
            op::CREATE_FLOW_TABLE => {
                let at = create_flow_table::CONTEXT;
                let log_size = create_flow_table::LOG_SIZE.at(at).get(i) as u8;
                if log_size > 24 {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let id = self.alloc_id();
                self.flow_tables.insert(
                    id,
                    FlowTable {
                        level: create_flow_table::LEVEL.at(at).get(i) as u8,
                        log_size,
                        ..FlowTable::default()
                    },
                );
                create_flow_table::OUT_TABLE_ID.set(o, id);
            }
            op::DESTROY_FLOW_TABLE => {
                let Some(t) = self.flow_tables.get(&tid) else {
                    return Err(CmdStatus::BAD_RES_ERR);
                };
                if !t.groups.is_empty()
                    || self.root == Some(tid)
                    || self.dest_in_use(dest_format::TYPE_FLOW_TABLE, tid)
                {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                self.flow_tables.remove(&tid);
            }
            op::SET_FLOW_TABLE_ROOT => {
                if op_mod == ifc::set_flow_table_root::OP_MOD_DISCONNECT {
                    self.root = None;
                } else if self.flow_tables.contains_key(&tid) {
                    self.root = Some(tid);
                } else {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
            }
            op::CREATE_FLOW_GROUP => {
                let start = flow_group::START_FLOW_INDEX.get(i);
                let end = flow_group::END_FLOW_INDEX.get(i);
                let enable = flow_group::MATCH_CRITERIA_ENABLE.get(i);
                let criteria = Match::read(i, flow_group::MATCH_CRITERIA);
                let Some(t) = self.flow_tables.get(&tid) else {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                };
                let overlaps = t.groups.values().any(|g| start <= g.end && g.start <= end);
                // only outer headers are modelled; criteria without the
                // enable bit are ignored by the device, so refuse them
                let bad_enable = enable & !flow_group::MATCH_OUTER_HEADERS != 0
                    || (enable == 0) != (criteria == Match::NONE);
                if start > end || end >= 1 << t.log_size || overlaps || bad_enable {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let id = self.alloc_id();
                if let Some(t) = self.flow_tables.get_mut(&tid) {
                    t.groups.insert(
                        id,
                        FlowGroup {
                            start,
                            end,
                            criteria,
                        },
                    );
                }
                flow_group::OUT_GROUP_ID.set(o, id);
            }
            op::DESTROY_FLOW_GROUP => {
                let gid = flow_group::GROUP_ID.get(i);
                let Some(t) = self.flow_tables.get_mut(&tid) else {
                    return Err(CmdStatus::BAD_RES_ERR);
                };
                if t.entries.values().any(|e| e.group == gid) {
                    return Err(CmdStatus::BAD_RES_STATE_ERR);
                }
                if t.groups.remove(&gid).is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            op::SET_FLOW_TABLE_ENTRY => {
                let index = fte::FLOW_INDEX.get(i);
                let fc = fte::FLOW_CONTEXT;
                let gid = flow_context::GROUP_ID.at(fc).get(i);
                let value = Match::read(i, fc + flow_context::MATCH_VALUE);
                let dst = fc + flow_context::DESTINATION;
                let dest = (
                    dest_format::DESTINATION_TYPE.at(dst).get(i),
                    dest_format::DESTINATION_ID.at(dst).get(i),
                );
                let Some(t) = self.flow_tables.get(&tid) else {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                };
                let level = t.level;
                let in_group = t
                    .groups
                    .get(&gid)
                    .is_some_and(|g| (g.start..=g.end).contains(&index));
                // one forwarding destination, as this model implements
                let shape = flow_context::ACTION.at(fc).get(i) == flow_context::ACTION_FWD_DEST
                    && flow_context::DESTINATION_LIST_SIZE.at(fc).get(i) == 1
                    && op_mod == 0;
                let target = match dest {
                    (dest_format::TYPE_TIR, id) => self.tirs.contains_key(&id),
                    (dest_format::TYPE_FLOW_TABLE, id) => {
                        self.flow_tables.get(&id).is_some_and(|x| x.level > level)
                    }
                    _ => false,
                };
                if !in_group || !shape || !target || t.entries.contains_key(&index) {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                if let Some(t) = self.flow_tables.get_mut(&tid) {
                    t.entries.insert(
                        index,
                        FlowEntry {
                            group: gid,
                            value,
                            dest,
                        },
                    );
                }
            }
            op::DELETE_FLOW_TABLE_ENTRY => {
                let index = fte::FLOW_INDEX.get(i);
                let removed = self
                    .flow_tables
                    .get_mut(&tid)
                    .and_then(|t| t.entries.remove(&index));
                if removed.is_none() {
                    return Err(CmdStatus::BAD_RES_ERR);
                }
            }
            _ => return Err(CmdStatus::BAD_OP_ERR),
        }
        Ok(())
    }

    /// ACCESS_REG of the registers modelled.
    fn access_reg(&mut self, op_mod: u16, i: &[u8], o: &mut [u8]) -> Result<(), CmdStatus> {
        let at = access_register::DATA;
        let write = match op_mod {
            access_register::OP_MOD_WRITE => true,
            access_register::OP_MOD_READ => false,
            _ => return Err(CmdStatus::BAD_PARAM_ERR),
        };
        let id = access_register::REGISTER_ID.get(i) as u16;
        let need = |len: usize| {
            if i.len() < at + len || o.len() < at + len {
                Err(CmdStatus::BAD_INP_LEN_ERR)
            } else {
                Ok(())
            }
        };
        match id {
            reg_id::HOST_ENDIANNESS => {
                need(host_endianness_reg::LEN)?;
                if !write || self.hca == Hca::Disabled {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                self.host_endianness = Some(host_endianness_reg::HE.at(at).get(i) as u8);
            }
            reg_id::DTOR => {
                need(dtor_reg::LEN)?;
                if write {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                let d = self.cfg.dtor;
                dtor_reg::PCIE_TOGGLE_TO.at(at).set(o, d.pcie_toggle);
                dtor_reg::HEALTH_POLL_TO.at(at).set(o, d.health_poll);
                dtor_reg::FW_RESET_TO.at(at).set(o, d.fw_reset);
                dtor_reg::RECLAIM_PAGES_TO.at(at).set(o, d.reclaim_pages);
                dtor_reg::TEAR_DOWN_TO.at(at).set(o, d.tear_down);
            }
            reg_id::PAOS => {
                need(paos_reg::LEN)?;
                if self.hca != Hca::Initialized || paos_reg::LOCAL_PORT.at(at).get(i) != 1 {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                if write && paos_reg::ASE.at(at).get(i) != 0 {
                    match paos_reg::ADMIN_STATUS.at(at).get(i) {
                        paos_reg::UP => self.port_admin_up = true,
                        paos_reg::DOWN => self.port_admin_up = false,
                        _ => return Err(CmdStatus::BAD_PARAM_ERR),
                    }
                }
                let s = |up: bool| if up { paos_reg::UP } else { paos_reg::DOWN };
                paos_reg::LOCAL_PORT.at(at).set(o, 1);
                paos_reg::ADMIN_STATUS.at(at).set(o, s(self.port_admin_up));
                paos_reg::OPER_STATUS
                    .at(at)
                    .set(o, s(self.port_admin_up && self.link_up));
            }
            reg_id::PMTU => {
                need(pmtu_reg::LEN)?;
                if self.hca != Hca::Initialized || pmtu_reg::LOCAL_PORT.at(at).get(i) != 1 {
                    return Err(CmdStatus::BAD_PARAM_ERR);
                }
                if write {
                    let mtu = pmtu_reg::ADMIN_MTU.at(at).get(i) as u16;
                    if mtu > self.cfg.max_mtu || mtu < 64 {
                        return Err(CmdStatus::BAD_PARAM_ERR);
                    }
                    self.port_mtu = mtu;
                }
                pmtu_reg::LOCAL_PORT.at(at).set(o, 1);
                pmtu_reg::MAX_MTU.at(at).set(o, u32::from(self.cfg.max_mtu));
                pmtu_reg::ADMIN_MTU.at(at).set(o, u32::from(self.port_mtu));
                pmtu_reg::OPER_MTU.at(at).set(o, u32::from(self.port_mtu));
            }
            _ => return Err(CmdStatus::BAD_PARAM_ERR),
        }
        Ok(())
    }

    fn manage_pages(&mut self, op_mod: u16, i: &[u8], o: &mut [u8]) -> Result<(), CmdStatus> {
        if self.hca == Hca::Disabled {
            return Err(CmdStatus::BAD_SYS_STATE_ERR);
        }
        match op_mod {
            manage_pages::OP_MOD_GIVE => {
                let n = manage_pages::INPUT_NUM_ENTRIES.get(i) as usize;
                if manage_pages::PAS + 8 * n > i.len() {
                    return Err(CmdStatus::BAD_INP_LEN_ERR);
                }
                let mut new = Vec::with_capacity(n);
                for k in 0..n {
                    let a = get_u64_at(i, manage_pages::PAS, k);
                    if a % ADAPTER_PAGE_SIZE as u64 != 0
                        || self.pages.contains(&a)
                        || new.contains(&a)
                    {
                        return Err(CmdStatus::BAD_PARAM_ERR);
                    }
                    new.push(a);
                }
                self.pages.extend(new);
                self.runtime_need = self.runtime_need.saturating_sub(n as u32);
            }
            manage_pages::OP_MOD_TAKE => {
                let n = manage_pages::INPUT_NUM_ENTRIES.get(i) as usize;
                if manage_pages::PAS + 8 * n > o.len() {
                    return Err(CmdStatus::BAD_OUTP_LEN_ERR);
                }
                // Only pages the firmware no longer needs: all of them once
                // torn down, none while initialised beyond the init pages.
                let keep = if self.hca == Hca::Initialized {
                    (self.cfg.boot_pages + self.cfg.init_pages) as usize
                } else {
                    0
                };
                let give = self.pages.len().saturating_sub(keep).min(n);
                let back: Vec<u64> = self.pages.iter().copied().take(give).collect();
                for (k, a) in back.iter().enumerate() {
                    self.pages.remove(a);
                    set_u64_at(o, manage_pages::PAS, k, *a);
                }
                manage_pages::OUTPUT_NUM_ENTRIES.set(o, back.len() as u32);
            }
            manage_pages::OP_MOD_CANT_GIVE => self.runtime_need = 0,
            _ => return Err(CmdStatus::BAD_PARAM_ERR),
        }
        Ok(())
    }

    // -- event and completion queues -------------------------------------------

    fn post_eqe(&mut self, bus: &mut Bus, eqn: u8, ev: Event) {
        let Some(eq) = self.eqs.get_mut(&eqn) else {
            return;
        };
        let size = 1u32 << eq.log;
        if eq.pi.wrapping_sub(eq.ci) >= size {
            return; // overrun: the event is lost
        }
        let slot = u64::from(eq.pi & (size - 1));
        let raw = ev.encode(eqe_owner_for(eq.pi, u32::from(eq.log)));
        bus.write(BusAddr(eq.base + slot * EQE_SIZE as u64), &raw);
        eq.pi = eq.pi.wrapping_add(1);
        if eq.armed {
            eq.armed = false;
            self.asserted.insert(eq.intr);
        }
    }

    fn post_async(&mut self, bus: &mut Bus, ty: u8, ev: Event) {
        let eqn = self
            .eqs
            .iter()
            .find(|(_, e)| e.mask[usize::from(ty / 64)] & (1 << (ty % 64)) != 0)
            .map(|(n, _)| *n);
        if let Some(eqn) = eqn {
            self.post_eqe(bus, eqn, ev);
        }
    }

    fn post_cqe(&mut self, bus: &mut Bus, cqn: u32, cqe: Cqe) {
        let Some(cq) = self.cqs.get_mut(&cqn) else {
            return;
        };
        let size = 1u32 << cq.log;
        let mut ci = [0u8; 4];
        bus.read(BusAddr(cq.dbr), &mut ci);
        let ci = u32::from_be_bytes(ci);
        if (cq.pi.wrapping_sub(ci) & 0xff_ffff) >= size {
            cq.overrun = true;
            let eqn = cq.eqn;
            let _ = eqn;
            self.post_async(
                bus,
                event_type::CQ_ERROR,
                Event::CqError { cqn, syndrome: 1 },
            );
            return;
        }
        let slot = u64::from(cq.pi & (size - 1));
        let owner = ((cq.pi >> cq.log) & 1) as u8;
        bus.write(BusAddr(cq.base + slot * 64), &cqe.encode(owner));
        cq.pi = cq.pi.wrapping_add(1);
        if cq.armed {
            cq.armed = false;
            let eqn = cq.eqn;
            self.post_eqe(bus, eqn, Event::Completion { cqn });
        }
    }

    fn uar_write(&mut self, bus: &mut Bus, off: usize, v: u32) {
        let page = (off >> 12) as u32;
        let within = off & 0xfff;
        if !self.uars.contains(&page) {
            self.bad_doorbells += 1;
            return;
        }
        match within {
            0x20 => {
                self.cq_arm_word.insert(page, v);
            }
            0x24 => {
                let word = self.cq_arm_word.remove(&page).unwrap_or(0);
                self.arm_cq(bus, v & 0xff_ffff, word & 0xff_ffff);
            }
            0x40 | 0x48 => {
                let eqn = (v >> 24) as u8;
                let ci = v & 0xff_ffff;
                let Some(eq) = self.eqs.get_mut(&eqn) else {
                    self.bad_doorbells += 1;
                    return;
                };
                // the 24-bit index the host reports, extended to the device's count
                eq.ci = (eq.pi & !0xff_ffff) | ci;
                if eq.ci > eq.pi {
                    eq.ci = eq.ci.wrapping_sub(1 << 24);
                }
                if within == 0x40 {
                    if eq.pi == eq.ci {
                        eq.armed = true;
                    } else {
                        self.asserted.insert(eq.intr);
                    }
                }
            }
            0x800 | 0x900 => {}
            0x804 | 0x904 => {
                let sqn = v >> 8;
                self.send(bus, sqn);
            }
            _ => self.bad_doorbells += 1,
        }
    }

    fn arm_cq(&mut self, bus: &mut Bus, cqn: u32, ci: u32) {
        let Some(cq) = self.cqs.get_mut(&cqn) else {
            self.bad_doorbells += 1;
            return;
        };
        if (cq.pi & 0xff_ffff) == ci {
            cq.armed = true;
        } else {
            // entries already waiting: the event fires now
            let eqn = cq.eqn;
            self.post_eqe(bus, eqn, Event::Completion { cqn });
        }
    }

    fn send(&mut self, bus: &mut Bus, sqn: u32) {
        let Some(sq) = self.sqs.get(&sqn).cloned() else {
            self.bad_doorbells += 1;
            return;
        };
        if sq.state != sqc::STATE_RDY {
            return;
        }
        let mut pc = [0u8; 4];
        bus.read(BusAddr(sq.dbr + 4), &mut pc);
        let pc = u32::from_be_bytes(pc) as u16;
        let size = 1u32 << sq.log;
        let mut cc = sq.hw_cc;
        while cc != pc {
            let at = sq.base + (u64::from(u32::from(cc) & (size - 1)) * SEND_WQE_BB as u64);
            let mut wqe = [0u8; 16];
            bus.read(BusAddr(at), &mut wqe);
            let ctrl = CtrlSeg::decode(&wqe);
            if ctrl.wqe_index != cc || ctrl.sqn != sqn {
                self.bad_wqes += 1;
            }
            let blocks = wqebbs_for(u32::from(ctrl.ds)).max(1) as u16;
            let mut status = None;
            if ctrl.opcode == OPCODE_SEND || ctrl.opcode == OPCODE_LSO {
                let mut eseg = [0u8; 16];
                bus.read(BusAddr(at + 16), &mut eseg);
                let eseg = EthSeg::decode(&eseg);
                // an inlined header: two bytes in the Ethernet segment, the
                // rest in the 16-byte units after it
                let ihs = usize::from(eseg.inline_sz);
                let mut headers = Vec::new();
                let mut inl = 0usize;
                if ihs >= 2 {
                    headers.extend_from_slice(&eseg.inline_start);
                    let mut rest = vec![0u8; ihs - 2];
                    bus.read(BusAddr(at + 32), &mut rest);
                    headers.extend_from_slice(&rest);
                    inl = (ihs - 2).div_ceil(16);
                }
                let mut frame = Vec::new();
                let data = at + 32 + 16 * inl as u64;
                for k in 0..usize::from(ctrl.ds).saturating_sub(2 + inl) {
                    let mut d = [0u8; 16];
                    bus.read(BusAddr(data + 16 * k as u64), &mut d);
                    let d = DataSeg::decode(&d);
                    if !self.mkeys.contains(&(d.lkey >> 8)) {
                        status = Some(cqe_synd::LOCAL_PROT_ERR);
                    }
                    let mut b = vec![0u8; d.byte_count as usize];
                    bus.read(BusAddr(d.addr), &mut b);
                    frame.extend_from_slice(&b);
                }
                if let Some(p) = self.faults.iter().position(|f| *f == Fault::SendError) {
                    self.faults.remove(p);
                    status = Some(cqe_synd::LOCAL_LENGTH_ERR);
                }
                let frames = if ctrl.opcode == OPCODE_LSO {
                    if eseg.mss == 0 || ihs < 2 {
                        status = status.or(Some(cqe_synd::LOCAL_QP_OP_ERR));
                    }
                    wire::segment(&headers, &frame, usize::from(eseg.mss))
                } else {
                    headers.extend_from_slice(&frame);
                    vec![headers]
                };
                if status.is_none() {
                    for frame in frames {
                        if self.cfg.loopback {
                            self.inject_frame(bus, &frame);
                        }
                        self.tx_frames.push(frame);
                    }
                }
            } else if ctrl.opcode != OPCODE_NOP {
                status = Some(cqe_synd::LOCAL_QP_OP_ERR);
            }
            if let Some(s) = status {
                if let Some(q) = self.sqs.get_mut(&sqn) {
                    q.state = sqc::STATE_ERR;
                    q.hw_cc = cc;
                }
                let e = Cqe {
                    opcode: cqe_op::REQ_ERR,
                    wqe_counter: cc,
                    syndrome: s,
                    qpn: sqn,
                    ..Cqe::default()
                };
                self.post_cqe(bus, sq.cqn, e);
                return;
            }
            if ctrl.fm_ce_se & CTRL_CQ_UPDATE != 0 {
                let e = Cqe {
                    opcode: cqe_op::REQ,
                    wqe_counter: cc,
                    qpn: sqn,
                    ..Cqe::default()
                };
                self.post_cqe(bus, sq.cqn, e);
            }
            cc = cc.wrapping_add(blocks);
        }
        if let Some(q) = self.sqs.get_mut(&sqn) {
            q.hw_cc = cc;
        }
    }

    fn receive(&mut self, bus: &mut Bus, rqn: u32, frame: &[u8], hash: u32) -> bool {
        let Some(rq) = self.rqs.get(&rqn).cloned() else {
            self.rx_dropped += 1;
            return false;
        };
        if rq.state != rqc::STATE_RDY {
            self.rx_dropped += 1;
            return false;
        }
        let mut pc = [0u8; 4];
        bus.read(BusAddr(rq.dbr), &mut pc);
        let pc = u32::from_be_bytes(pc) as u16;
        if pc == rq.hw_cc {
            self.rx_dropped += 1;
            return false;
        }
        let size = 1u32 << rq.log;
        let at = rq.base + u64::from(u32::from(rq.hw_cc) & (size - 1)) * 16;
        let mut d = [0u8; 16];
        bus.read(BusAddr(at), &mut d);
        let d = DataSeg::decode(&d);
        let mut cqe = Cqe {
            opcode: cqe_op::RESP_SEND,
            wqe_counter: rq.hw_cc,
            byte_cnt: frame.len() as u32,
            checks: if self.cfg.rx_csum_ok {
                checks::L2_OK | checks::L3_OK | checks::L4_OK
            } else {
                checks::L2_OK
            },
            rss_hash: hash,
            qpn: rqn,
            ..Cqe::default()
        };
        if !self.mkeys.contains(&(d.lkey >> 8)) || (d.byte_count as usize) < frame.len() {
            cqe.opcode = cqe_op::RESP_ERR;
            cqe.syndrome = if (d.byte_count as usize) < frame.len() {
                cqe_synd::LOCAL_LENGTH_ERR
            } else {
                cqe_synd::LOCAL_PROT_ERR
            };
            cqe.byte_cnt = 0;
        } else {
            bus.write(BusAddr(d.addr), frame);
        }
        if let Some(q) = self.rqs.get_mut(&rqn) {
            q.hw_cc = q.hw_cc.wrapping_add(1);
        }
        self.post_cqe(bus, rq.cqn, cqe);
        true
    }

    fn next_wake(&self) -> Option<Instant> {
        let mut next: Option<Instant> = match self.phase {
            Phase::PreInit { until } | Phase::Init { until } | Phase::Reset { until } => {
                Some(until)
            }
            _ => None,
        };
        for p in &self.pending {
            next = Some(next.map_or(p.ready_at, |n| n.min(p.ready_at)));
        }
        next.filter(|n| *n > self.now)
    }
}

/// Does `pkt` equal `value` in every bit `mask` sets?
fn masked_eq(mask: &Match, value: &Match, pkt: &Match) -> bool {
    let dmac = (0..6).all(|k| (pkt.dmac[k] ^ value.dmac[k]) & mask.dmac[k] == 0);
    dmac && (pkt.ethertype ^ value.ethertype) & mask.ethertype == 0
        && (pkt.ip_protocol ^ value.ip_protocol) & mask.ip_protocol == 0
}

impl DwordRegs for Mlx5Model {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.dword(offset).swap_bytes()
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write_reg(cx, offset, value.swap_bytes());
    }
}

impl Device for Mlx5Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        self.now = self.now.max(cx.now());
        self.advance();
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        self.now = self.now.max(cx.now());
        self.advance();
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.now = self.now.max(cx.now());
        self.advance();
        if self.presence.is_present() {
            self.run_due(cx);
        }
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        !self.asserted.is_empty()
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        self.asserted.iter().copied().collect()
    }
}

impl Mlx5Model {
    /// Clear the asserted vectors (the host took the interrupts).
    pub fn ack_vectors(&mut self) {
        self.asserted.clear();
    }
}

/// A firmware page pool over one contiguous region (for tests and demos).
#[derive(Debug, Clone)]
pub struct RegionPool {
    free: Vec<BusAddr>,
    lent: BTreeSet<u64>,
}

impl RegionPool {
    /// `pages` 4 KiB pages starting at `base` (4 KiB aligned).
    #[must_use]
    pub fn new(base: BusAddr, pages: usize) -> Self {
        Self {
            free: (0..pages)
                .rev()
                .map(|i| base.offset((i * ADAPTER_PAGE_SIZE) as u64))
                .collect(),
            lent: BTreeSet::new(),
        }
    }
    /// Pages handed out and not back.
    #[must_use]
    pub fn lent(&self) -> usize {
        self.lent.len()
    }
    /// Pages available.
    #[must_use]
    pub fn available(&self) -> usize {
        self.free.len()
    }
}

impl mlx5::PagePool for RegionPool {
    fn take(&mut self) -> Option<BusAddr> {
        let p = self.free.pop()?;
        self.lent.insert(p.0);
        Some(p)
    }
    fn give_back(&mut self, page: BusAddr) {
        if self.lent.remove(&page.0) {
            self.free.push(page);
        }
    }
    fn release_all(&mut self) {
        for p in std::mem::take(&mut self.lent) {
            self.free.push(BusAddr(p));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registers_are_big_endian_and_initializing_clears() {
        let mut m = Mlx5Model::new(ModelConfig::default());
        let mut cx = Ctx::new(BusAddr(0));
        let fw = m.read_dword(&mut cx, 0).swap_bytes();
        assert_eq!(fw & 0xffff, 16);
        assert_eq!(m.read_dword(&mut cx, 0x1fc).swap_bytes() >> 31, 1);
        m.tick(cx.at(Instant::ZERO + Duration::from_millis(6)));
        assert_eq!(m.read_dword(&mut cx, 0x1fc).swap_bytes() >> 31, 0);
        let l = m.read_dword(&mut cx, 0x14).swap_bytes();
        assert_eq!(l & 0xff, 0x56);
    }

    #[test]
    fn pages_round_trip_through_the_pool() {
        use mlx5::PagePool;
        let mut p = RegionPool::new(BusAddr(0x10_0000), 3);
        let a = p.take().unwrap();
        let b = p.take().unwrap();
        assert_eq!(p.lent(), 2);
        p.give_back(a);
        p.release_all();
        assert_eq!((p.lent(), p.available()), (0, 3));
        let _ = b;
    }
}
