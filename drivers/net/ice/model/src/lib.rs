//! # halos-ice-model
//!
//! A software Intel E800 PF implementing [`sim::Device`], with a minimal
//! firmware behind its admin queue. Written from the register and command
//! definitions (`ice_hw_autogen.h`, `ice_adminq_cmd.h`, `libie/adminq.h`)
//! independently of the driver's sequences; it shares only the driver's
//! register names and the pure codecs in `ice::wire`:
//!
//! * resets: `PFGEN_CTRL.PFSWR` self-clearing after
//!   [`ModelConfig::reset_latency`] and returning the PF to power-on
//!   state; `GLGEN_RTRIG` core/global resets holding `GLGEN_RSTAT.DEVSTATE`
//!   busy and `GLNVM_ULD` incomplete for [`ModelConfig::global_reset_latency`]
//!   (and forgetting the package);
//! * the admin queue and the mailbox: rings at the programmed bases,
//!   commands executed when `ATQT` moves, completions written back with
//!   `DD|CMP` (and `ERR`), responses into the indirect buffers, `ATQH`
//!   advanced; events posted on the receive ring between `ARQH` and `ARQT`
//!   (overflow sets `ARQLEN.OVFL`);
//! * a firmware that answers Get Version, Queue Shutdown, Request/Release
//!   Resource (NVM, global configuration lock with its "done" state),
//!   List Device/Function Capabilities, Manage MAC Read, Clear PXE Mode,
//!   Clear PF Configuration, Get Switch Configuration, NVM Read (Shadow
//!   RAM), Query Scheduler Resources, Get Default Topology, Add/Delete
//!   Scheduler Elements (a TEID tree with layer and fan-out rules), Get
//!   Link Status (with link status events), Set Event Mask, Set MAC
//!   Configuration, Add/Free VSI, Add Switch Rules, Add/Disable Tx LAN
//!   Queues, Download Package (validating every buffer header, the lock
//!   and the "last" flag) and Get Package Info List;
//! * after a download, under the global configuration lock: Upload Section
//!   (the metadata init table's VLAN mode bit), Get/Set VLAN Mode (only
//!   then; DVM only for a package that supports it), Get/Add Recipe, Set
//!   Port Parameters (double VLAN only in DVM) and Update Package (boost
//!   TCAM entries the package has), all forgotten on a global reset;
//! * RSS: Set/Get RSS LUT and key per VSI (an existing VSI, the table type
//!   its context selects, exactly that table's size, entries naming its
//!   queues);
//! * the PHY: Get PHY Capabilities in four report modes (the default
//!   configuration only for API 1.7.3+), Set PHY Configuration (types,
//!   FEC and abilities within the port's) and Restart Autonegotiation;
//!   the link stays down until a configuration enables it (or
//!   [`ModelConfig::link_enabled_at_boot`]), advertises the partner's
//!   speed and has media;
//! * LAN queues: Tx rings fetched from the context Add Tx LAN Queues
//!   delivered (`DTYPE_DESC_DONE` written back on `RS`, VLAN insertion
//!   from `L2TAG1` or a context descriptor's `L2TAG2`,
//!   TSO context recorded), Rx rings from `QRX_CONTEXT` once
//!   `QRX_CTRL.QENA_REQ` is acknowledged, frames steered by the switch
//!   rules into the VSI's first queue and written back in the flexible
//!   NIC format;
//! * interrupts: `PFINT_OICR` (read to clear), the control queue causes
//!   on the vector `PFINT_FW_CTL` names, queue causes through
//!   `QINT_TQCTL`/`QINT_RQCTL`, each vector gated by `GLINT_DYN_CTL`;
//! * fault injection ([`Fault`]) and [`IceModel::vanish`].

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(
    clippy::std_instead_of_core,
    clippy::alloc_instead_of_core,
    clippy::many_single_char_names
)]

pub mod pkg;

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::time::Duration;

use hw::{BusAddr, ByteSource, Instant, PciId};
use ice::quirks::{MacInfo, MacType, dev_id, mac_type};
use ice::regs::{self, ADMINQ, MAILBOXQ};
use ice::wire::aq::{Version, opc};
use ice::wire::ctx::RxqCtx;
use ice::wire::ddp::{self, Meta, PkgInfo, PkgVer};
use ice::wire::desc::{self, RxStatus0, RxWriteback, Tso, TxCmd, TxCtx, TxData};
use ice::wire::link::{self, LinkStatus, Speed};
use ice::wire::phy::{self, PhyCaps, PhyCfg, ReportMode};
use ice::wire::rss::{self, LutType};
use ice::wire::sched::{self, Node, elem_type};
use ice::wire::txq::AddedTxq;
use ice::wire::vlan::{self, VlanModeParams};
use ice::wire::vsi::{self, Rule, SwCfgElem, VsiProps};
use libie::caps::{self, Elem};
use libie::cq::{CqLen, CqRegs, HEAD_MASK};
use libie::desc::{AqFlags, AqRc, DESC_SIZE, Desc};
use libie::res;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// From a reset trigger to the reset itself: the warning interrupt's window.
pub const GRST_WARNING: Duration = Duration::from_millis(1);
/// The default station address.
pub const DEFAULT_MAC: [u8; 6] = [0x52, 0x54, 0x00, 0x1c, 0xe8, 0x10];
/// The PCI id for `device`.
#[must_use]
pub const fn pci_id(device: u16) -> PciId {
    PciId::new(0x8086, device)
}

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id: selects the MAC generation.
    pub device: u16,
    /// Station address.
    pub mac: [u8; 6],
    /// This PF's number.
    pub pf_id: u8,
    /// Valid functions bitmap.
    pub valid_functions: u32,
    /// The firmware version reported (the API from the MAC's row unless set).
    pub fw: Option<Version>,
    /// Queues (each way) and MSI-X vectors this PF owns.
    pub queues: u16,
    /// MSI-X vectors.
    pub vectors: u16,
    /// A link partner is there.
    pub partner: bool,
    /// From reset to link up.
    pub link_latency: Duration,
    /// The speed the link comes up at.
    pub speed: Speed,
    /// `PFSWR` stays set this long.
    pub reset_latency: Duration,
    /// A core/global reset keeps the device busy this long.
    pub global_reset_latency: Duration,
    /// `GL_MNG_FWSM.FW_LOADING` stays set this long after power-on.
    pub phy_fw_load: Duration,
    /// Scheduler layers (9 on E810, 5 in compatibility mode).
    pub sched_layers: u16,
    /// Leaves per queue group (`max_sibl_grp_sz` of the leaf layer).
    pub qgrp_fanout: u16,
    /// The package in the NVM.
    pub nvm_pkg: PkgVer,
    /// Every transmitted frame is also received.
    pub loopback: bool,
    /// Shadow RAM `SR_SIZE` (`1 << n` KiB).
    pub sr_size: u32,
    /// Firmware knows VLAN modes (Get/Set VLAN Mode); older firmware
    /// answers `ESRCH`.
    pub fw_dvm: bool,
    /// Media (a module or cable) is present.
    pub media: bool,
    /// The link is enabled at power-on, before any PHY configuration (an
    /// NVM default); otherwise it stays down until the driver enables it.
    pub link_enabled_at_boot: bool,
    /// The port's PHY types (`None`: those of 1G, 10G and [`speed`](Self::speed)).
    pub phy_types: Option<(u64, u64)>,
    /// FEC options the port reports.
    pub fec_options: u8,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            device: dev_id::E810C_SFP,
            mac: DEFAULT_MAC,
            pf_id: 0,
            valid_functions: 0b11,
            fw: None,
            queues: 64,
            vectors: 32,
            partner: true,
            link_latency: Duration::from_millis(50),
            speed: Speed::G25,
            reset_latency: Duration::from_micros(200),
            global_reset_latency: Duration::from_millis(300),
            phy_fw_load: Duration::ZERO,
            sched_layers: 9,
            qgrp_fanout: 8,
            nvm_pkg: pkg::DEFAULT_VERSION,
            loopback: false,
            sr_size: 5,
            fw_dvm: true,
            media: true,
            link_enabled_at_boot: false,
            phy_types: None,
            fec_options: phy::fec::MASK,
        }
    }
}

impl ModelConfig {
    /// An E830 port.
    #[must_use]
    pub fn e830() -> Self {
        Self {
            device: dev_id::E830CC_SFP,
            speed: Speed::G100,
            ..Self::default()
        }
    }
    /// An E823 (generic MAC) port with a 5-layer scheduler.
    #[must_use]
    pub fn e823() -> Self {
        Self {
            device: dev_id::E823L_SFP,
            speed: Speed::G10,
            sched_layers: 5,
            ..Self::default()
        }
    }
    /// The port's PHY types: the override, or a few optical and copper
    /// types of 1G, 10G and the link speed.
    #[must_use]
    pub fn port_phy_types(&self) -> (u64, u64) {
        const LOW: u64 = (1 << 3)
            | (1 << 13)
            | (1 << 14)
            | (1 << 20)
            | (1 << 23)
            | (1 << 36)
            | (1 << 51)
            | (1 << 52);
        const HIGH: u64 = 1 << 5;
        if let Some(t) = self.phy_types {
            return t;
        }
        let want = Speed::G1.bit() | Speed::G10.bit() | self.speed.bit();
        let (lo, hi) = phy::phy_types_for_speeds(want);
        (lo & LOW, hi & HIGH)
    }
    /// The MAC row.
    #[must_use]
    pub fn info(&self) -> MacInfo {
        MacInfo::of(mac_type(self.device).unwrap_or(MacType::E810))
    }
    /// The firmware version.
    #[must_use]
    pub fn version(&self) -> Version {
        self.fw.unwrap_or_else(|| {
            let (maj, min) = self.info().api;
            Version {
                rom_ver: 1,
                fw_build: 0x1234,
                fw_major: 1,
                fw_minor: 7,
                fw_patch: 2,
                api_major: maj,
                api_minor: min,
                api_patch: 0,
                ..Version::default()
            }
        })
    }
}

/// Device-level faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Firmware stops processing the admin queue.
    AqHang,
    /// Firmware marks the admin queue critical and stops.
    AqCritical,
    /// Fail every command with this opcode with this return code.
    Command {
        /// The opcode.
        opcode: u16,
        /// The return code.
        rc: AqRc,
    },
    /// `PFSWR` never clears.
    PfResetStuck,
    /// A global reset is in progress at power-on for this long.
    GlobalResetAtStart(Duration),
    /// Refuse the package signature this many times.
    PkgSignature(u32),
    /// Another function holds the global configuration lock for this
    /// many requests.
    GlblLockBusy(u32),
    /// Another function already loaded the package.
    PkgPreloaded,
    /// The NVM is in blank mode.
    BlankNvm,
    /// `QRX_CTRL.QENA_STAT` never follows.
    RxQueueStuck,
}

#[derive(Debug, Clone, Copy)]
struct SchedNode {
    parent: u32,
    layer: u8,
    kind: u8,
}

#[derive(Debug, Clone)]
struct TxQ {
    ctx: ice::wire::ctx::TxqCtx,
    head: u32,
    teid: u32,
    parent: u32,
}

#[derive(Debug, Clone, Copy, Default)]
struct RxQ {
    head: u32,
}

#[derive(Debug, Clone, Copy)]
struct VsiState {
    props: VsiProps,
}

/// A transmitted frame as the wire saw it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxFrame {
    /// The queue it left on.
    pub queue: u16,
    /// Bytes (with any inserted VLAN tag).
    pub bytes: Vec<u8>,
    /// The TSO context, if any.
    pub tso: Option<Tso>,
    /// The outer tag inserted from a context descriptor's `L2TAG2`.
    pub outer_vlan: Option<u16>,
    /// The command bits of its first data descriptor.
    pub cmd: TxCmd,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lock {
    Free,
    Ours,
    Done,
}

/// The model.
pub struct IceModel {
    cfg: ModelConfig,
    regs: BTreeMap<usize, u32>,
    bus: Presence,
    faults: Vec<Fault>,
    pf_reset_until: Option<Instant>,
    devstate_until: Option<Instant>,
    grst_at: Option<(Instant, u32)>,
    epoch: Instant,
    link_at: Instant,
    link_up: bool,
    lse: bool,
    event_mask: u16,
    sched: BTreeMap<u32, SchedNode>,
    next_teid: u32,
    vsis: BTreeMap<u16, VsiState>,
    next_vsi: u16,
    rules: Vec<Rule>,
    txqs: BTreeMap<u16, TxQ>,
    rxqs: BTreeMap<u16, RxQ>,
    nvm_owned: bool,
    glbl: Lock,
    glbl_busy: u32,
    pkg_sig_refusals: u32,
    downloaded: Vec<Vec<u8>>,
    active_pkg: Option<Meta>,
    nvm: Vec<u16>,
    pending: BTreeSet<u16>,
    transmitted: VecDeque<TxFrame>,
    commands: Vec<u16>,
    mbx_sent: Vec<Desc>,
    rx_missed: u64,
    max_frame: u16,
    /// The package download finished (the "last" buffer) while we hold the lock.
    pkg_complete: bool,
    vlan_dvm: bool,
    port_dvm: Option<bool>,
    recipes: BTreeMap<u8, Vec<u8>>,
    boost: BTreeMap<u16, [u8; 2]>,
    rss_luts: BTreeMap<u16, Vec<u8>>,
    rss_keys: BTreeMap<u16, Vec<u8>>,
    phy_cfg: Option<PhyCfg>,
    link_enabled: bool,
    phy_cfgs: u32,
}

/// Opcode-specific completion: the descriptor to write back and response bytes.
struct Answer {
    desc: Desc,
    data: Option<Vec<u8>>,
}

impl Answer {
    fn ok(desc: Desc) -> Self {
        Self { desc, data: None }
    }
    fn data(desc: Desc, data: Vec<u8>) -> Self {
        Self {
            desc,
            data: Some(data),
        }
    }
    fn err(desc: Desc, rc: AqRc) -> Self {
        Self {
            desc: Desc {
                retval: u16::from(rc.code()),
                ..desc
            },
            data: None,
        }
    }
}

impl IceModel {
    /// A model of `cfg`, freshly powered on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut nvm = vec![0u16; (ice::wire::nvm::sr_words(cfg.sr_size)) as usize];
        nvm[usize::from(ice::wire::nvm::SR_NVM_DEV_STARTER_VER)] = 0x4028;
        nvm[usize::from(ice::wire::nvm::SR_NVM_EETRACK_LO)] = 0x5678;
        nvm[usize::from(ice::wire::nvm::SR_NVM_EETRACK_LO) + 1] = 0x8000;
        let mut m = Self {
            cfg,
            regs: BTreeMap::new(),
            bus: Presence::new(regs::BAR0_SIZE),
            faults: Vec::new(),
            pf_reset_until: None,
            devstate_until: None,
            grst_at: None,
            epoch: Instant::ZERO,
            link_at: Instant::ZERO,
            link_up: false,
            lse: false,
            event_mask: 0,
            sched: BTreeMap::new(),
            next_teid: 0x100,
            vsis: BTreeMap::new(),
            next_vsi: 3,
            rules: Vec::new(),
            txqs: BTreeMap::new(),
            rxqs: BTreeMap::new(),
            nvm_owned: false,
            glbl: Lock::Free,
            glbl_busy: 0,
            pkg_sig_refusals: 0,
            downloaded: Vec::new(),
            active_pkg: None,
            nvm,
            pending: BTreeSet::new(),
            transmitted: VecDeque::new(),
            commands: Vec::new(),
            mbx_sent: Vec::new(),
            rx_missed: 0,
            max_frame: 0,
            pkg_complete: false,
            vlan_dvm: false,
            port_dvm: None,
            recipes: BTreeMap::new(),
            boost: BTreeMap::new(),
            rss_luts: BTreeMap::new(),
            rss_keys: BTreeMap::new(),
            phy_cfg: None,
            link_enabled: false,
            phy_cfgs: 0,
        };
        m.power_on(Instant::ZERO);
        m.link_at = Instant::ZERO + m.cfg.link_latency;
        m.link_enabled = m.cfg.link_enabled_at_boot;
        m.default_recipes();
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    fn get(&self, off: usize) -> u32 {
        self.regs.get(&off).copied().unwrap_or(0)
    }
    fn set(&mut self, off: usize, v: u32) {
        self.regs.insert(off, v);
    }
    fn has(&self, f: impl Fn(&Fault) -> bool) -> bool {
        self.faults.iter().any(f)
    }

    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::PkgSignature(n) => self.pkg_sig_refusals = n,
            Fault::GlblLockBusy(n) => self.glbl_busy = n,
            Fault::PkgPreloaded => {
                self.glbl = Lock::Done;
                self.active_pkg = Some(Meta {
                    ver: pkg::DEFAULT_VERSION,
                    name: name28(pkg::DEFAULT_NAME),
                    track_id: 0,
                });
            }
            Fault::GlobalResetAtStart(d) => self.devstate_until = Some(self.epoch + d),
            Fault::BlankNvm => self.set(regs::GLNVM_FLA.offset, 0),
            Fault::AqCritical => {
                let v = self.get(regs::PF_FW_ATQLEN.offset);
                self.set(regs::PF_FW_ATQLEN.offset, v | CqLen::CRIT.mask());
            }
            _ => {}
        }
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// Leave the bus.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// A register, without side effects.
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        self.get(off)
    }
    /// Opcodes executed, in order.
    #[must_use]
    pub fn commands(&self) -> &[u16] {
        &self.commands
    }
    /// The package buffers downloaded since the last reset.
    #[must_use]
    pub fn downloaded(&self) -> &[Vec<u8>] {
        &self.downloaded
    }
    /// The active package's metadata.
    #[must_use]
    pub fn active_package(&self) -> Option<Meta> {
        self.active_pkg
    }
    /// The scheduler nodes, `(teid, parent, layer, type)`.
    #[must_use]
    pub fn sched_nodes(&self) -> Vec<(u32, u32, u8, u8)> {
        self.sched
            .iter()
            .map(|(t, n)| (*t, n.parent, n.layer, n.kind))
            .collect()
    }
    /// Hardware VSI numbers in use.
    #[must_use]
    pub fn vsis(&self) -> Vec<u16> {
        self.vsis.keys().copied().collect()
    }
    /// VSI `num`'s context as added.
    #[must_use]
    pub fn vsi_props(&self, num: u16) -> Option<VsiProps> {
        self.vsis.get(&num).map(|v| v.props)
    }
    /// The switch rules.
    #[must_use]
    pub fn rules(&self) -> &[Rule] {
        &self.rules
    }
    /// Tx queues firmware created, `(queue, teid, parent)`.
    #[must_use]
    pub fn tx_queues(&self) -> Vec<(u16, u32, u32)> {
        self.txqs
            .iter()
            .map(|(q, t)| (*q, t.teid, t.parent))
            .collect()
    }
    /// Frames transmitted so far.
    #[must_use]
    pub fn transmitted(&self) -> &VecDeque<TxFrame> {
        &self.transmitted
    }
    /// Take the oldest transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<TxFrame> {
        self.transmitted.pop_front()
    }
    /// Frames dropped for lack of a posted buffer or a destination.
    #[must_use]
    pub const fn rx_missed(&self) -> u64 {
        self.rx_missed
    }
    /// Descriptors the PF sent on the mailbox.
    #[must_use]
    pub fn mailbox_sent(&self) -> &[Desc] {
        &self.mbx_sent
    }
    /// Firmware runs in double VLAN mode.
    #[must_use]
    pub const fn vlan_dvm(&self) -> bool {
        self.vlan_dvm
    }
    /// The port's double VLAN flag (Set Port Parameters), if set.
    #[must_use]
    pub const fn port_dvm(&self) -> Option<bool> {
        self.port_dvm
    }
    /// Recipe `rid`'s 64-byte element.
    #[must_use]
    pub fn recipe(&self, rid: u8) -> Option<&[u8]> {
        self.recipes.get(&rid).map(Vec::as_slice)
    }
    /// Boost TCAM entries updated: address → the first key and key-invert bytes.
    #[must_use]
    pub fn boost_updates(&self) -> &BTreeMap<u16, [u8; 2]> {
        &self.boost
    }
    /// VSI `vsi`'s RSS lookup table.
    #[must_use]
    pub fn rss_lut(&self, vsi: u16) -> Option<&[u8]> {
        self.rss_luts.get(&vsi).map(Vec::as_slice)
    }
    /// VSI `vsi`'s RSS key.
    #[must_use]
    pub fn rss_key(&self, vsi: u16) -> Option<&[u8]> {
        self.rss_keys.get(&vsi).map(Vec::as_slice)
    }
    /// The PHY configuration in force (Set PHY Configuration), if any.
    #[must_use]
    pub const fn phy_cfg(&self) -> Option<PhyCfg> {
        self.phy_cfg
    }
    /// Set PHY Configurations accepted.
    #[must_use]
    pub const fn phy_cfgs(&self) -> u32 {
        self.phy_cfgs
    }
    /// The link is enabled (by a configuration or restart).
    #[must_use]
    pub const fn link_enabled(&self) -> bool {
        self.link_enabled
    }
    /// Plug or pull the module (media).
    pub fn set_media(&mut self, cx: &mut Ctx, on: bool) {
        self.cfg.media = on;
        if on {
            self.link_at = cx.now() + self.cfg.link_latency;
        }
        self.advance(cx);
    }

    /// Is the link up right now?
    #[must_use]
    pub const fn link_up(&self) -> bool {
        self.link_up
    }

    /// Power-on (and PF reset) register values.
    fn power_on(&mut self, now: Instant) {
        let keep_fla = self.regs.get(&regs::GLNVM_FLA.offset).copied();
        self.regs.clear();
        self.set(regs::PF_FUNC_RID.offset, u32::from(self.cfg.pf_id));
        self.set(regs::GLGEN_RSTCTL.offset, 8);
        self.set(regs::GLNVM_ULD.offset, regs::RESET_DONE_MASK | (1 << 10));
        self.set(regs::GLNVM_GENS.offset, self.cfg.sr_size << 5);
        self.set(regs::GLNVM_FLA.offset, keep_fla.unwrap_or(1 << 6));
        self.set(regs::GL_PWR_MODE_CTL.offset, 1 << 30);
        self.epoch = now;
        self.reset_state();
    }

    /// What a PF reset (or a power-on) clears in the firmware's view of the PF.
    fn reset_state(&mut self) {
        self.sched.clear();
        self.vsis.clear();
        self.rules.clear();
        self.txqs.clear();
        self.rxqs.clear();
        self.pending.clear();
        self.lse = false;
        self.event_mask = 0;
        self.nvm_owned = false;
        if self.glbl == Lock::Ours {
            self.glbl = if self.pkg_complete {
                Lock::Done
            } else {
                Lock::Free
            };
        }
        self.rss_luts.clear();
        self.rss_keys.clear();
        self.default_topology();
    }

    fn default_topology(&mut self) {
        self.sched.clear();
        let layers = self.cfg.sched_layers.max(3) as u8;
        let mut parent = 0xFFFF_FFFF;
        for layer in 0..layers {
            let kind = match layer {
                0 => elem_type::ROOT_PORT,
                1 => elem_type::TC,
                2 => elem_type::ENTRY_POINT,
                l if l + 1 == layers => elem_type::LEAF,
                _ => elem_type::SE_GENERIC,
            };
            let teid = self.alloc_teid();
            self.sched.insert(
                teid,
                SchedNode {
                    parent,
                    layer,
                    kind,
                },
            );
            parent = teid;
        }
    }

    fn alloc_teid(&mut self) -> u32 {
        self.next_teid += 1;
        self.next_teid
    }

    fn link_should_be_up(&self, now: Instant) -> bool {
        self.cfg.partner
            && self.cfg.media
            && self.link_enabled
            && self.speed_advertised()
            && now >= self.link_at
            && self.devstate_until.is_none_or(|d| now >= d)
    }

    /// The configuration in force advertises a PHY type of the partner's
    /// speed (no configuration: the NVM default advertises every type).
    fn speed_advertised(&self) -> bool {
        let Some(c) = self.phy_cfg else {
            return true;
        };
        let (lo, hi) = phy::phy_types_for_speeds(self.cfg.speed.bit());
        c.phy_type_low & lo != 0 || c.phy_type_high & hi != 0
    }

    fn default_recipes(&mut self) {
        self.recipes.clear();
        for rid in 0..10u8 {
            let mut e = vec![0u8; vlan::RECIPE_ELEM_SIZE];
            e[0] = rid;
            // content.rid: the recipe is its own root
            e[vlan::RECIPE_CONTENT] = rid | 0x80;
            self.recipes.insert(rid, e);
        }
    }

    /// Bring time-driven state up to `now`: resets finishing, the link
    /// coming up (with its event).
    fn advance(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        if let Some((at, kind)) = self.grst_at
            && now >= at
        {
            self.grst_at = None;
            self.power_on(at);
            self.link_up = false;
            self.link_at = at + self.cfg.global_reset_latency + self.cfg.link_latency;
            self.active_pkg = None;
            self.glbl = Lock::Free;
            self.pkg_complete = false;
            self.vlan_dvm = false;
            self.port_dvm = None;
            self.boost.clear();
            self.default_recipes();
            self.phy_cfg = None;
            self.link_enabled = self.cfg.link_enabled_at_boot;
            self.set(regs::GLGEN_RSTAT.offset, kind << 2);
        }
        if let Some(d) = self.devstate_until
            && now >= d
        {
            self.devstate_until = None;
            self.set(regs::GLNVM_ULD.offset, regs::RESET_DONE_MASK | (1 << 10));
        }
        let up = self.link_should_be_up(now);
        if up != self.link_up {
            self.link_up = up;
            if self.lse && self.event_mask & link::event::UPDOWN == 0 {
                let s = self.link_status();
                self.post_event(
                    cx,
                    ADMINQ,
                    Desc::direct(opc::GET_LINK_STATUS).with_p8(0, self.cfg.pf_id),
                    &s.encode(),
                );
            }
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        let mut w: Option<Instant> = None;
        let mut add = |t: Instant| w = Some(w.map_or(t, |x| x.min(t)));
        if !self.link_up && self.cfg.partner && self.link_enabled && self.cfg.media {
            add(self.link_at);
        }
        if let Some(d) = self.devstate_until {
            add(d);
        }
        if let Some((at, _)) = self.grst_at {
            add(at);
        }
        w
    }

    /// Change the link partner (pull or plug the cable): the link follows
    /// at once and a link status event is posted if enabled.
    pub fn set_partner(&mut self, cx: &mut Ctx, on: bool) {
        self.cfg.partner = on;
        if on {
            self.link_at = cx.now();
        }
        self.advance(cx);
    }

    fn link_status(&self) -> LinkStatus {
        LinkStatus {
            link_info: if self.link_up {
                link::LINK_UP | link::MEDIA_AVAILABLE
            } else if self.cfg.media {
                link::MEDIA_AVAILABLE
            } else {
                0
            },
            an_info: if self.link_up {
                let pause = self
                    .phy_cfg
                    .map_or(0, |c| c.caps & (phy::ena::TX_PAUSE | phy::ena::RX_PAUSE));
                link::AN_COMPLETED
                    | if pause & phy::ena::TX_PAUSE != 0 {
                        link::PAUSE_TX
                    } else {
                        0
                    }
                    | if pause & phy::ena::RX_PAUSE != 0 {
                        link::PAUSE_RX
                    } else {
                        0
                    }
            } else {
                0
            },
            max_frame_size: if self.max_frame == 0 {
                link::MAX_FRAME_SIZE
            } else {
                self.max_frame
            },
            link_speed: if self.link_up {
                self.cfg.speed.bit()
            } else {
                0
            },
            ..LinkStatus::default()
        }
    }

    // ------------------------------------------------------------------
    // Interrupts
    // ------------------------------------------------------------------

    fn raise_cause(&mut self, ctl: usize) {
        let c = regs::CauseCtl(self.get(ctl));
        if c.is_set(regs::CauseCtl::CAUSE_ENA) {
            self.pending.insert(c.get(regs::CauseCtl::MSIX_INDX) as u16);
        }
    }

    fn raise_oicr(&mut self, bits: u32) {
        let v = self.get(regs::PFINT_OICR.offset) | bits;
        self.set(regs::PFINT_OICR.offset, v);
        if bits & self.get(regs::PFINT_OICR_ENA.offset) != 0 {
            self.raise_cause(regs::PFINT_OICR_CTL.offset);
        }
    }

    /// Raise a software interrupt cause (`PFINT_OICR.SWINT`).
    pub fn raise_swint(&mut self) {
        self.raise_oicr(regs::Oicr::SWINT.mask());
    }

    // ------------------------------------------------------------------
    // Control queues
    // ------------------------------------------------------------------

    fn ring_base(&self, bal: hw::Reg<u32>, bah: hw::Reg<u32>) -> u64 {
        u64::from(self.get(bal.offset)) | (u64::from(self.get(bah.offset)) << 32)
    }

    fn ring_len(&self, len: hw::Reg<CqLen>) -> Option<u32> {
        let v = CqLen(self.get(len.offset));
        (v.is_set(CqLen::ENABLE) && !v.is_set(CqLen::CRIT))
            .then(|| v.get(CqLen::LEN))
            .filter(|l| *l >= 2)
    }

    /// Post an event on `q`'s receive ring.
    fn post_event(&mut self, cx: &mut Ctx, q: CqRegs, d: Desc, data: &[u8]) -> bool {
        let Some(len) = self.ring_len(q.arqlen) else {
            return false;
        };
        let head = self.get(q.arqh.offset);
        let tail = self.get(q.arqt.offset);
        if head == tail || head >= len {
            let v = self.get(q.arqlen.offset);
            self.set(q.arqlen.offset, v | CqLen::OVFL.mask());
            return false;
        }
        let base = self.ring_base(q.arqbal, q.arqbah) + u64::from(head) * DESC_SIZE as u64;
        let mut raw = [0u8; DESC_SIZE];
        cx.read(BusAddr(base), &mut raw);
        let posted = Desc::decode(&raw);
        let n = data.len().min(usize::from(posted.datalen));
        cx.write(BusAddr(posted.addr()), &data[..n]);
        let ev = Desc {
            flags: AqFlags(0)
                .with(AqFlags::DD, 1)
                .with(AqFlags::CMP, 1)
                .with(AqFlags::BUF, 1),
            datalen: n as u16,
            ..d
        };
        let mut ev = ev;
        ev.params[8..16].copy_from_slice(&posted.params[8..16]);
        cx.write(BusAddr(base), &ev.encode());
        self.set(q.arqh.offset, (head + 1) % len);
        let ctl = if q == ADMINQ {
            regs::PFINT_FW_CTL.offset
        } else {
            regs::PFINT_MBX_CTL.offset
        };
        self.raise_cause(ctl);
        true
    }

    /// A VF message to the PF on the mailbox (`ice_mbx_opc_send_msg_to_pf`).
    pub fn vf_message(&mut self, cx: &mut Ctx, vf: u16, v_opcode: u32, msg: &[u8]) -> bool {
        let d = Desc {
            cookie_high: v_opcode,
            ..Desc::direct(opc::MBX_SEND_MSG_TO_PF).with_p16(0, vf)
        };
        self.post_event(cx, MAILBOXQ, d, msg)
    }

    fn process_queue(&mut self, cx: &mut Ctx, q: CqRegs) {
        if q == ADMINQ && self.has(|f| matches!(f, Fault::AqHang | Fault::AqCritical)) {
            return;
        }
        let Some(len) = self.ring_len(q.atqlen) else {
            return;
        };
        let base = self.ring_base(q.atqbal, q.atqbah);
        let tail = self.get(q.atqt.offset);
        let mut head = self.get(q.atqh.offset);
        let mut guard = 0;
        while head != tail && head < len && tail < len && guard < len {
            guard += 1;
            let at = BusAddr(base + u64::from(head) * DESC_SIZE as u64);
            let mut raw = [0u8; DESC_SIZE];
            cx.read(at, &mut raw);
            let d = Desc::decode(&raw);
            let ans = if q == ADMINQ {
                self.execute(cx, d)
            } else {
                self.mbx_sent.push(d);
                Answer::ok(d)
            };
            let mut wb = ans.desc;
            if let Some(data) = &ans.data {
                let room = usize::from(d.datalen);
                let n = data.len().min(room);
                cx.write(BusAddr(d.addr()), &data[..n]);
                wb.datalen = n as u16;
            }
            wb.flags = wb.flags.with(AqFlags::DD, 1).with(AqFlags::CMP, 1);
            if wb.retval != 0 {
                wb.flags = wb.flags.with(AqFlags::ERR, 1);
            }
            if d.flags.is_set(AqFlags::BUF) {
                // the buffer address stays in an indirect completion
                wb.params[8..16].copy_from_slice(&d.params[8..16]);
            }
            cx.write(at, &wb.encode());
            head = (head + 1) % len;
            self.set(q.atqh.offset, head);
        }
    }

    fn read_buf(cx: &Ctx, d: &Desc) -> Vec<u8> {
        let mut v = vec![0u8; usize::from(d.datalen)];
        if d.flags.is_set(AqFlags::BUF) {
            cx.read(BusAddr(d.addr()), &mut v);
        }
        v
    }

    /// The firmware: one command.
    #[allow(clippy::too_many_lines)]
    fn execute(&mut self, cx: &mut Ctx, d: Desc) -> Answer {
        self.commands.push(d.opcode);
        if let Some(rc) = self.faults.iter().find_map(|f| match f {
            Fault::Command { opcode, rc } if *opcode == d.opcode => Some(*rc),
            _ => None,
        }) {
            return Answer::err(d, rc);
        }
        let buf = Self::read_buf(cx, &d);
        match d.opcode {
            libie::opc::GET_VER => Answer::ok(self.cfg.version().to_desc(d)),
            libie::opc::Q_SHUTDOWN | opc::CLEAR_PXE_MODE | opc::SET_MAC_CFG => {
                if d.opcode == opc::SET_MAC_CFG {
                    self.max_frame = d.p16(0);
                }
                Answer::ok(d)
            }
            opc::CLEAR_PF_CFG => {
                self.vsis.clear();
                self.rules.clear();
                self.txqs.clear();
                Answer::ok(d)
            }
            libie::opc::REQ_RES => self.req_res(d),
            libie::opc::RELEASE_RES => {
                match d.p16(0) {
                    res::NVM => self.nvm_owned = false,
                    res::GLBL_LOCK if self.glbl == Lock::Ours => {
                        self.glbl = if self.pkg_complete {
                            Lock::Done
                        } else {
                            Lock::Free
                        };
                    }
                    _ => {}
                }
                Answer::ok(d)
            }
            libie::opc::LIST_DEV_CAPS | libie::opc::LIST_FUNC_CAPS => {
                let elems = self.caps(d.opcode == libie::opc::LIST_DEV_CAPS);
                let n = elems.len();
                let bytes: Vec<u8> = elems.iter().flat_map(Elem::encode).collect();
                if bytes.len() > usize::from(d.datalen) {
                    return Answer::err(d.with_p32(4, n as u32), AqRc::Enomem);
                }
                Answer::data(d.with_p32(4, n as u32), bytes)
            }
            opc::MANAGE_MAC_READ => {
                let mut e = vec![self.cfg.pf_id, link::MAC_ADDR_TYPE_LAN];
                e.extend_from_slice(&self.cfg.mac);
                Answer::data(d.with_p16(0, link::MAN_MAC_LAN_ADDR_VALID).with_p8(4, 1), e)
            }
            opc::GET_SW_CFG => {
                let mut b = Vec::new();
                b.extend_from_slice(
                    &SwCfgElem {
                        num: 1,
                        kind: vsi::SW_CFG_VSI,
                        swid: 0x20 + u16::from(self.cfg.pf_id),
                        func: 0,
                        is_vf: false,
                    }
                    .encode(),
                );
                b.extend_from_slice(
                    &SwCfgElem {
                        num: u16::from(self.cfg.pf_id),
                        kind: vsi::SW_CFG_PHYS_PORT,
                        swid: 0x20 + u16::from(self.cfg.pf_id),
                        func: u16::from(self.cfg.pf_id),
                        is_vf: false,
                    }
                    .encode(),
                );
                Answer::data(d.with_p16(2, 0).with_p16(4, 2), b)
            }
            opc::NVM_READ => {
                if !self.nvm_owned {
                    return Answer::err(d, AqRc::Eacces);
                }
                let (off, module, len) = ice::wire::nvm::read_args(&d);
                if module != 0
                    || (off + u32::from(len)) as usize > self.nvm.len() * 2
                    || off % 4096 + u32::from(len) > 4096
                {
                    return Answer::err(d, AqRc::Einval);
                }
                let bytes: Vec<u8> = (off..off + u32::from(len))
                    .map(|b| {
                        let w = self.nvm[(b / 2) as usize];
                        if b % 2 == 0 { w as u8 } else { (w >> 8) as u8 }
                    })
                    .collect();
                Answer::data(d, bytes)
            }
            opc::QUERY_SCHED_RES => Answer::data(d, self.sched_res()),
            opc::GET_DFLT_TOPO => self.dflt_topo(d),
            opc::DELETE_SCHED_ELEMS => self.delete_elems(d, &buf),
            opc::ADD_SCHED_ELEMS => self.add_elems(d, buf),
            opc::GET_LINK_STATUS => {
                let flags = d.p16(2) & 0x3;
                if flags == link::LSE_ENA {
                    self.lse = true;
                } else if flags == link::LSE_DIS {
                    self.lse = false;
                }
                let s = self.link_status();
                let resp = d.with_p16(2, if self.lse { link::LSE_IS_ENABLED } else { 0 });
                Answer::data(resp, s.encode().to_vec())
            }
            opc::SET_EVENT_MASK => {
                self.event_mask = d.p16(8);
                Answer::ok(d)
            }
            opc::ADD_VSI => {
                if buf.len() < vsi::PROPS_SIZE {
                    return Answer::err(d, AqRc::Einval);
                }
                let props = VsiProps::read(&buf[..]);
                if d.p16(6) & 3 != vsi::TYPE_PF {
                    return Answer::err(d, AqRc::Einval);
                }
                let num = self.next_vsi;
                self.next_vsi += 1;
                self.vsis.insert(num, VsiState { props });
                let used = self.vsis.len() as u16;
                Answer::data(
                    d.with_p16(0, num).with_p16(4, used).with_p16(6, 768 - used),
                    buf,
                )
            }
            opc::FREE_VSI => {
                let num = d.p16(0) & vsi::VSI_NUM_M;
                if self.vsis.remove(&num).is_none() {
                    return Answer::err(d, AqRc::Enoent);
                }
                self.rules.retain(|r| r.vsi() != num);
                Answer::ok(d)
            }
            opc::ADD_SW_RULES => self.add_rules(d, buf),
            opc::ADD_TXQS => self.add_txqs(d, buf),
            opc::DIS_TXQS => {
                if buf.len() < 8 {
                    return Answer::err(d, AqRc::Einval);
                }
                let q = u16::from_le_bytes([buf[6], buf[7]]);
                match self.txqs.remove(&q) {
                    Some(t) => {
                        self.sched.remove(&t.teid);
                        Answer::ok(d)
                    }
                    None => Answer::err(d, AqRc::Enoent),
                }
            }
            opc::DOWNLOAD_PKG => self.download(d, buf),
            opc::GET_PKG_INFO_LIST => Answer::data(d, self.pkg_list()),
            opc::UPLOAD_SECTION => self.upload_section(d, buf),
            opc::UPDATE_PKG => self.update_pkg(d, &buf),
            opc::GET_VLAN_MODE | opc::SET_VLAN_MODE | opc::SET_PORT_PARAMS => {
                self.vlan_cmd(d, &buf)
            }
            opc::GET_RECIPE | opc::ADD_RECIPE => self.recipe_cmd(d, &buf),
            opc::SET_RSS_LUT | opc::GET_RSS_LUT | opc::SET_RSS_KEY | opc::GET_RSS_KEY => {
                self.rss_cmd(d, buf)
            }
            opc::GET_PHY_CAPS => self.phy_caps(d),
            opc::SET_PHY_CFG | opc::RESTART_AN => self.phy_cmd(cx, d, &buf),
            _ => Answer::err(d, AqRc::Esrch),
        }
    }

    fn req_res(&mut self, d: Desc) -> Answer {
        let id = d.p16(0);
        match id {
            res::NVM => {
                if self.nvm_owned {
                    return Answer::err(d.with_p32(4, 1000), AqRc::Ebusy);
                }
                self.nvm_owned = true;
                Answer::ok(d.with_p32(4, d.p32(4).min(180_000)))
            }
            res::GLBL_LOCK => match self.glbl {
                Lock::Done => Answer::ok(d.with_p16(12, res::GLBL_DONE)),
                _ if self.glbl_busy > 0 => {
                    self.glbl_busy -= 1;
                    Answer::err(
                        d.with_p16(12, res::GLBL_IN_PROG).with_p32(4, 3000),
                        AqRc::Eio,
                    )
                }
                Lock::Ours => Answer::err(
                    d.with_p16(12, res::GLBL_IN_PROG).with_p32(4, 3000),
                    AqRc::Eio,
                ),
                Lock::Free => {
                    self.glbl = Lock::Ours;
                    self.pkg_complete = false;
                    self.downloaded.clear();
                    Answer::ok(d.with_p16(12, res::GLBL_SUCCESS).with_p32(4, 5000))
                }
            },
            _ => Answer::err(d, AqRc::Einval),
        }
    }

    fn caps(&self, dev: bool) -> Vec<Elem> {
        let q = u32::from(self.cfg.queues);
        let first = if dev {
            0
        } else {
            u32::from(self.cfg.pf_id) * q
        };
        let mut v = vec![
            Elem {
                cap: caps::id::VALID_FUNCTIONS,
                number: self.cfg.valid_functions,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::RXQS,
                number: q,
                phys_id: first,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::TXQS,
                number: q,
                phys_id: first,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::MSIX,
                number: u32::from(self.cfg.vectors),
                phys_id: first,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::VSI,
                number: if dev { 768 } else { 1 },
                ..Elem::default()
            },
            Elem {
                cap: caps::id::RSS,
                number: 2048,
                logical_id: 6,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::MAX_MTU,
                number: 9702,
                ..Elem::default()
            },
            Elem {
                cap: caps::id::DCB,
                number: 1,
                logical_id: 1,
                phys_id: 8,
                ..Elem::default()
            },
            Elem {
                cap: 0x00F2,
                number: 1,
                ..Elem::default()
            },
        ];
        if !dev {
            v.retain(|e| e.cap != caps::id::VALID_FUNCTIONS);
        }
        v
    }

    fn sched_res(&self) -> Vec<u8> {
        let layers = self.cfg.sched_layers;
        let mut b = vec![0u8; sched::QUERY_RES_SIZE];
        b[0..2].copy_from_slice(&layers.to_le_bytes());
        b[2..4].copy_from_slice(&layers.to_le_bytes());
        for i in 0..usize::from(layers).min(sched::MAX_LAYERS) {
            let o = 32 + i * 32;
            b[o] = i as u8;
            let sib: u16 = if i + 1 == usize::from(layers) {
                self.cfg.qgrp_fanout
            } else {
                8
            };
            b[o + 10..o + 12].copy_from_slice(&sib.to_le_bytes());
        }
        b
    }

    fn max_children(&self, layer: u8) -> usize {
        let next = layer + 1;
        if u16::from(next) + 1 == self.cfg.sched_layers {
            usize::from(self.cfg.qgrp_fanout)
        } else {
            8
        }
    }

    fn dflt_topo(&mut self, d: Desc) -> Answer {
        // the first (TC 0) branch, root down
        let mut chain = Vec::new();
        let mut at = self
            .sched
            .iter()
            .find(|(_, n)| n.layer == 0)
            .map(|(t, _)| *t);
        while let Some(t) = at {
            chain.push(t);
            at = self
                .sched
                .iter()
                .filter(|(_, n)| n.parent == t)
                .map(|(c, _)| *c)
                .min();
        }
        let mut b = vec![0u8; sched::BRANCH_SIZE];
        b[4..6].copy_from_slice(&(chain.len() as u16).to_le_bytes());
        for (j, t) in chain.iter().enumerate() {
            let n = self.sched[t];
            let node = Node {
                parent_teid: n.parent,
                node_teid: *t,
                data: sched::Elem {
                    elem_type: n.kind,
                    ..sched::Elem::default()
                },
            };
            let o = sched::GRP_HDR_SIZE + j * sched::ELEM_DATA_SIZE;
            b[o..o + sched::ELEM_DATA_SIZE].copy_from_slice(&node.encode());
        }
        Answer::data(d.with_p8(1, 1), b)
    }

    fn delete_elems(&mut self, d: Desc, buf: &[u8]) -> Answer {
        if buf.len() < sched::GRP_HDR_SIZE + 4 {
            return Answer::err(d, AqRc::Einval);
        }
        let parent = buf.u32_at(0);
        let n = usize::from(buf.u16_at(4));
        for i in 0..n {
            let teid = buf.u32_at(8 + 4 * i);
            let Some(node) = self.sched.get(&teid).copied() else {
                return Answer::err(d, AqRc::Enoent);
            };
            if node.parent != parent
                || matches!(node.kind, elem_type::ROOT_PORT | elem_type::TC)
                || self.sched.values().any(|c| c.parent == teid)
            {
                return Answer::err(d, AqRc::Einval);
            }
            self.sched.remove(&teid);
        }
        Answer::ok(d.with_p16(2, 1))
    }

    fn add_elems(&mut self, d: Desc, mut buf: Vec<u8>) -> Answer {
        if buf.len() < sched::GRP_HDR_SIZE + sched::ELEM_DATA_SIZE {
            return Answer::err(d, AqRc::Einval);
        }
        let parent = buf.u32_at(0);
        let n = usize::from(buf.u16_at(4));
        let Some(p) = self.sched.get(&parent).copied() else {
            return Answer::err(d, AqRc::Enoent);
        };
        let layer = p.layer + 1;
        if u16::from(layer) + 1 >= self.cfg.sched_layers {
            // generic nodes stop above the leaf layer
            return Answer::err(d, AqRc::Einval);
        }
        let children = self.sched.values().filter(|c| c.parent == parent).count();
        if children + n > self.max_children(p.layer) {
            return Answer::err(d, AqRc::Enospc);
        }
        for i in 0..n {
            let o = sched::GRP_HDR_SIZE + i * sched::ELEM_DATA_SIZE;
            let e = Node::read(&buf[..], o);
            if e.data.valid_sections & sched::VALID_GENERIC_CIR_EIR == 0 {
                return Answer::err(d, AqRc::Einval);
            }
            let teid = self.alloc_teid();
            self.sched.insert(
                teid,
                SchedNode {
                    parent,
                    layer,
                    kind: e.data.elem_type,
                },
            );
            buf[o + 4..o + 8].copy_from_slice(&teid.to_le_bytes());
        }
        Answer::data(d.with_p16(2, 1), buf)
    }

    fn add_rules(&mut self, d: Desc, mut buf: Vec<u8>) -> Answer {
        let n = usize::from(d.p16(0));
        if n == 0 || buf.len() < n * vsi::RULE_SIZE {
            return Answer::err(d, AqRc::Einval);
        }
        for i in 0..n {
            let o = i * vsi::RULE_SIZE;
            let mut r = Rule::read(&buf[..], o);
            if r.recipe != vsi::LKUP_MAC
                || !self.vsis.contains_key(&r.vsi())
                || r.act & vsi::ACT_VALID_BIT == 0
            {
                return Answer::err(d, AqRc::Einval);
            }
            r.index = 0x10 + self.rules.len() as u16;
            buf[o + 12..o + 14].copy_from_slice(&r.index.to_le_bytes());
            self.rules.push(r);
        }
        Answer::data(d, buf)
    }

    fn add_txqs(&mut self, d: Desc, mut buf: Vec<u8>) -> Answer {
        if d.p8(0) != 1 || buf.len() < ice::wire::txq::ADD_ONE || buf[4] != 1 {
            return Answer::err(d, AqRc::Einval);
        }
        let a = AddedTxq::read(&buf[..]);
        let qgl = (self.cfg.sched_layers - 2) as u8;
        let Some(p) = self.sched.get(&a.parent).copied() else {
            return Answer::err(d, AqRc::Enoent);
        };
        if p.layer != qgl || a.txq_id >= self.cfg.queues || self.txqs.contains_key(&a.txq_id) {
            return Answer::err(d, AqRc::Einval);
        }
        if self.sched.values().filter(|c| c.parent == a.parent).count()
            >= usize::from(self.cfg.qgrp_fanout)
        {
            return Answer::err(d, AqRc::Enospc);
        }
        if !self.vsis.contains_key(&a.ctx.src_vsi) || a.ctx.qlen < 8 {
            return Answer::err(d, AqRc::Einval);
        }
        let teid = self.alloc_teid();
        self.sched.insert(
            teid,
            SchedNode {
                parent: a.parent,
                layer: qgl + 1,
                kind: elem_type::LEAF,
            },
        );
        self.txqs.insert(
            a.txq_id,
            TxQ {
                ctx: a.ctx,
                head: 0,
                teid,
                parent: a.parent,
            },
        );
        buf[ice::wire::txq::Q_TEID_OFFSET..ice::wire::txq::Q_TEID_OFFSET + 4]
            .copy_from_slice(&teid.to_le_bytes());
        Answer::data(d, buf)
    }

    fn download(&mut self, d: Desc, buf: Vec<u8>) -> Answer {
        if self.glbl != Lock::Ours {
            return Answer::err(d, AqRc::Eperm);
        }
        if buf.len() != ddp::BUF_SIZE || !ddp::buf_valid(&buf) || ddp::is_metadata(&buf) {
            let mut resp = vec![0u8; buf.len()];
            resp[0..4].copy_from_slice(&0x40u32.to_le_bytes());
            resp[4..8].copy_from_slice(&0xBADu32.to_le_bytes());
            return Answer {
                desc: Desc {
                    retval: u16::from(AqRc::Einval.code()),
                    ..d
                },
                data: Some(resp),
            };
        }
        if self.pkg_sig_refusals > 0 {
            self.pkg_sig_refusals -= 1;
            return Answer::err(d, AqRc::Ebadsig);
        }
        self.downloaded.push(buf);
        if d.p8(0) & 1 != 0 {
            // the last buffer: the package becomes active
            let tbl: Vec<u8> = self.downloaded.concat();
            self.active_pkg = (0..self.downloaded.len())
                .find_map(|i| {
                    let b = &tbl[i * ddp::BUF_SIZE..(i + 1) * ddp::BUF_SIZE];
                    (0..b.u16_at(0)).find_map(|s| {
                        let (ty, off, size) = ddp::section(b, s)?;
                        (ty == ddp::SID_METADATA)
                            .then(|| Meta::read(&b[off..off + size]))
                            .flatten()
                    })
                })
                .or(self.active_pkg);
            // active now; the lock reads "done" once released
            self.pkg_complete = true;
        }
        let mut resp = vec![0u8; ddp::BUF_SIZE];
        resp[0..8].copy_from_slice(&[0; 8]);
        Answer::data(d, resp)
    }

    fn pkg_list(&self) -> Vec<u8> {
        let nvm = PkgInfo {
            ver: self.cfg.nvm_pkg,
            name: name28(pkg::DEFAULT_NAME),
            track_id: 0xC0DE,
            is_in_nvm: true,
            is_active: self.active_pkg.is_none(),
            is_active_at_boot: true,
            is_modified: false,
        };
        let mut b = Vec::new();
        let mut entries = vec![nvm];
        if let Some(m) = self.active_pkg {
            entries.push(PkgInfo {
                ver: m.ver,
                name: m.name,
                track_id: m.track_id,
                is_in_nvm: false,
                is_active: true,
                is_active_at_boot: false,
                is_modified: false,
            });
        }
        b.extend_from_slice(&(entries.len() as u32).to_le_bytes());
        for e in entries {
            b.extend_from_slice(&e.encode());
        }
        b
    }

    // ------------------------------------------------------------------
    // Package sections, VLAN mode, recipes
    // ------------------------------------------------------------------

    /// The first section of type `ty` among the buffers downloaded.
    fn pkg_section(&self, ty: u32) -> Option<Vec<u8>> {
        self.downloaded.iter().find_map(|b| {
            (0..b.u16_at(0)).find_map(|s| {
                let (t, off, size) = ddp::section(b, s)?;
                (t == ty).then(|| b[off..off + size].to_vec())
            })
        })
    }

    /// Does the downloaded package's metadata init table set the VLAN mode bit?
    fn pkg_dvm(&self) -> bool {
        self.pkg_section(vlan::SID_RXPARSER_METADATA_INIT)
            .is_some_and(|s| {
                let i = 4 + vlan::META_VLAN_MODE_BIT / 8;
                s.get(i)
                    .is_some_and(|b| b & (1 << (vlan::META_VLAN_MODE_BIT % 8)) != 0)
            })
    }

    /// The package's boost TCAM addresses.
    fn pkg_boost_addrs(&self) -> Vec<u16> {
        self.pkg_section(vlan::SID_RXPARSER_BOOST_TCAM)
            .map(|s| {
                let n = usize::from(s.u16_at(0));
                (0..n)
                    .filter_map(|i| {
                        let o = 4 + i * vlan::BOOST_ENTRY_SIZE;
                        (o + 2 <= s.len()).then(|| s.u16_at(o))
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The lock is ours and the package is in: what the post-download
    /// configuration (VLAN mode, recipes, package updates) needs.
    fn configuring(&self) -> bool {
        self.glbl == Lock::Ours && self.pkg_complete
    }

    /// Upload Section: fill each requested section from the active
    /// package's (meta init entries from the requested offset).
    fn upload_section(&mut self, d: Desc, mut buf: Vec<u8>) -> Answer {
        if !self.pkg_complete && self.active_pkg.is_none() {
            return Answer::err(d, AqRc::Enoent);
        }
        if buf.len() != ddp::BUF_SIZE || !ddp::buf_valid(&buf) {
            return Answer::err(d, AqRc::Einval);
        }
        for s in 0..buf.u16_at(0) {
            let Some((ty, off, size)) = ddp::section(&buf, s) else {
                return Answer::err(d, AqRc::Einval);
            };
            let Some(src) = self.pkg_section(ty) else {
                return Answer::err(d, AqRc::Enoent);
            };
            if ty != vlan::SID_RXPARSER_METADATA_INIT || size < 4 {
                return Answer::err(d, AqRc::Einval);
            }
            let count = usize::from(buf.u16_at(off));
            let first = usize::from(buf.u16_at(off + 2));
            let entry = vlan::META_INIT_SECTION_SIZE - 4;
            for k in 0..count {
                let from = 4 + (first + k) * entry;
                let to = off + 4 + k * entry;
                if from + entry > src.len() || to + entry > off + size {
                    return Answer::err(d, AqRc::Einval);
                }
                buf[to..to + entry].copy_from_slice(&src[from..from + entry]);
            }
        }
        Answer::data(d, buf)
    }

    /// Update Package: boost TCAM entries the package has, under the lock.
    fn update_pkg(&mut self, d: Desc, buf: &[u8]) -> Answer {
        if !self.configuring() {
            return Answer::err(d, AqRc::Eperm);
        }
        let mut full = buf.to_vec();
        full.resize(ddp::BUF_SIZE, 0);
        if !ddp::buf_valid(&full) {
            return Answer::err(d, AqRc::Einval);
        }
        let known = self.pkg_boost_addrs();
        for s in 0..full.u16_at(0) {
            let Some((ty, off, _)) = ddp::section(&full, s) else {
                return Answer::err(d, AqRc::Einval);
            };
            if ty != vlan::SID_RXPARSER_BOOST_TCAM && ty != vlan::SID_TXPARSER_BOOST_TCAM {
                return Answer::err(d, AqRc::Einval);
            }
            for i in 0..usize::from(full.u16_at(off)) {
                let e = off + 4 + i * vlan::BOOST_ENTRY_SIZE;
                let addr = full.u16_at(e);
                if !known.contains(&addr) {
                    return Answer::err(d, AqRc::Einval);
                }
                if ty == vlan::SID_RXPARSER_BOOST_TCAM {
                    let k = e + vlan::BOOST_KEY_OFFSET;
                    self.boost
                        .insert(addr, [full[k], full[k + vlan::BOOST_KEY_SIZE / 2]]);
                }
            }
        }
        Answer::ok(d)
    }

    /// Get/Set VLAN Mode and Set Port Parameters.
    fn vlan_cmd(&mut self, d: Desc, buf: &[u8]) -> Answer {
        match d.opcode {
            opc::GET_VLAN_MODE | opc::SET_VLAN_MODE if !self.cfg.fw_dvm => {
                Answer::err(d, AqRc::Esrch)
            }
            opc::GET_VLAN_MODE => {
                let mut r = vec![0u8; vlan::VLAN_MODE_SIZE];
                if self.vlan_dvm {
                    r[0] = vlan::VLAN_MODE_DVM_ENA;
                    r[1] = vlan::prio_tag::OUTER_CTAG;
                } else {
                    r[1] = vlan::prio_tag::INNER_CTAG;
                }
                Answer::data(d, r)
            }
            opc::SET_VLAN_MODE => {
                // the VLAN mode is chosen once, right after the package download
                if !self.configuring() {
                    return Answer::err(d, AqRc::Eperm);
                }
                if buf.len() < vlan::VLAN_MODE_SIZE {
                    return Answer::err(d, AqRc::Einval);
                }
                let p = VlanModeParams::read(buf);
                if !p.is_valid() {
                    return Answer::err(d, AqRc::Einval);
                }
                let dvm = p == VlanModeParams::DVM;
                if dvm && !self.pkg_dvm() {
                    return Answer::err(d, AqRc::Einval);
                }
                self.vlan_dvm = dvm;
                Answer::ok(d)
            }
            _ => {
                if d.p8(6) & vlan::P_PARAMS_LOCAL_FWD_MODE_VALID == 0 {
                    return Answer::err(d, AqRc::Einval);
                }
                let dvm = d.p16(0) & vlan::P_PARAMS_DOUBLE_VLAN_ENA != 0;
                if dvm && !self.vlan_dvm {
                    return Answer::err(d, AqRc::Einval);
                }
                self.port_dvm = Some(dvm);
                Answer::ok(d)
            }
        }
    }

    /// Get Recipe (every recipe's buffer, the root's element back) and Add
    /// Recipe (under the configuration lock).
    fn recipe_cmd(&mut self, d: Desc, buf: &[u8]) -> Answer {
        if d.opcode == opc::GET_RECIPE {
            if buf.len() != vlan::GET_RECIPE_LEN {
                return Answer::err(d, AqRc::Einval);
            }
            let Ok(rid) = u8::try_from(d.p16(2)) else {
                return Answer::err(d, AqRc::Einval);
            };
            let Some(e) = self.recipes.get(&rid) else {
                return Answer::err(d, AqRc::Enoent);
            };
            let mut r = vec![0u8; vlan::GET_RECIPE_LEN];
            r[..vlan::RECIPE_ELEM_SIZE].copy_from_slice(e);
            return Answer::data(d.with_p16(0, 1), r);
        }
        if !self.configuring() {
            return Answer::err(d, AqRc::Eperm);
        }
        let n = usize::from(d.p16(0));
        if n == 0 || buf.len() != n * vlan::RECIPE_ELEM_SIZE {
            return Answer::err(d, AqRc::Einval);
        }
        for e in buf.chunks(vlan::RECIPE_ELEM_SIZE) {
            self.recipes.insert(e[0], e.to_vec());
        }
        Answer::ok(d)
    }

    // ------------------------------------------------------------------
    // RSS
    // ------------------------------------------------------------------

    fn rss_cmd(&mut self, d: Desc, buf: Vec<u8>) -> Answer {
        let Some(vsi) = rss::vsi_of(&d) else {
            return Answer::err(d, AqRc::Einval);
        };
        let Some(v) = self.vsis.get(&vsi).copied() else {
            return Answer::err(d, AqRc::Enoent);
        };
        match d.opcode {
            opc::SET_RSS_LUT | opc::GET_RSS_LUT => {
                let Some(ty) = LutType::from_flags(d.p16(2)) else {
                    return Answer::err(d, AqRc::Einval);
                };
                // a PF table for a VSI whose context selects the PF table
                let want = match ty {
                    LutType::Vsi => 0,
                    LutType::Pf => vsi::RSS_LUT_PF,
                    LutType::Global(_) => 3,
                };
                let size = usize::from(ty.size());
                if v.props.q_opt_rss & 3 != want || usize::from(d.datalen) != size {
                    return Answer::err(d, AqRc::Einval);
                }
                if d.opcode == opc::GET_RSS_LUT {
                    let lut = self.rss_luts.get(&vsi).cloned().unwrap_or(vec![0; size]);
                    return Answer::data(d, lut);
                }
                if buf.iter().any(|q| u16::from(*q) >= v.props.q_count) {
                    return Answer::err(d, AqRc::Einval);
                }
                self.rss_luts.insert(vsi, buf);
                Answer::ok(d)
            }
            opc::SET_RSS_KEY => {
                if buf.len() != rss::KEY_SIZE {
                    return Answer::err(d, AqRc::Einval);
                }
                self.rss_keys.insert(vsi, buf);
                Answer::ok(d)
            }
            _ => {
                let key = self
                    .rss_keys
                    .get(&vsi)
                    .cloned()
                    .unwrap_or(vec![0; rss::KEY_SIZE]);
                Answer::data(d, key)
            }
        }
    }

    // ------------------------------------------------------------------
    // The PHY
    // ------------------------------------------------------------------

    /// The port's capabilities (topology): its PHY types, pause, auto FEC.
    fn topo_caps(&self, media: bool) -> PhyCaps {
        let (lo, hi) = if media {
            self.cfg.port_phy_types()
        } else {
            (0, 0)
        };
        PhyCaps {
            phy_type_low: lo,
            phy_type_high: hi,
            caps: phy::caps::TX_PAUSE
                | phy::caps::RX_PAUSE
                | phy::caps::AUTO_FEC
                | phy::caps::AN_MODE,
            link_fec_options: self.cfg.fec_options,
            ..PhyCaps::default()
        }
    }

    fn phy_caps(&self, d: Desc) -> Answer {
        if d.p8(0) != self.cfg.pf_id {
            return Answer::err(d, AqRc::Einval);
        }
        let v = self.cfg.version();
        let dflt_ok = phy::api_at_least(
            (v.api_major, v.api_minor, v.api_patch),
            phy::API_REPORT_DFLT_CFG,
        );
        let caps = match ReportMode::from_bits(d.p16(2)) {
            None => return Answer::err(d, AqRc::Einval),
            Some(ReportMode::DefaultCfg) if !dflt_ok => return Answer::err(d, AqRc::Einval),
            Some(ReportMode::TopoNoMedia) => self.topo_caps(true),
            Some(ReportMode::TopoMedia) => self.topo_caps(self.cfg.media),
            Some(ReportMode::DefaultCfg) => {
                let mut c = self.topo_caps(true);
                c.caps |= phy::caps::EN_LINK;
                c
            }
            Some(ReportMode::ActiveCfg) => {
                let mut c = match self.phy_cfg {
                    Some(cfg) => PhyCaps {
                        phy_type_low: cfg.phy_type_low,
                        phy_type_high: cfg.phy_type_high,
                        caps: cfg.caps & !phy::ena::AUTO_LINK_UPDT,
                        low_power_ctrl_an: cfg.low_power_ctrl_an,
                        eee_cap: cfg.eee_cap,
                        eeer_value: cfg.eeer_value,
                        link_fec_options: cfg.link_fec_opt,
                        module_compliance_enforcement: cfg.module_compliance_enforcement,
                        ..PhyCaps::default()
                    },
                    None => self.topo_caps(true),
                };
                c.caps = (c.caps & !phy::caps::EN_LINK)
                    | if self.link_enabled {
                        phy::caps::EN_LINK
                    } else {
                        0
                    };
                c
            }
        };
        let mut r = caps.encode().to_vec();
        r.resize(phy::CAPS_SIZE, 0);
        Answer::data(d, r)
    }

    /// Enable or disable the link; enabling restarts it (down, then up
    /// after the link latency if the partner is there).
    fn apply_link(&mut self, cx: &mut Ctx, on: bool) {
        self.link_enabled = on;
        if on {
            self.link_at = cx.now() + self.cfg.link_latency;
        }
        self.advance(cx);
    }

    fn phy_cmd(&mut self, cx: &mut Ctx, d: Desc, buf: &[u8]) -> Answer {
        if d.p8(0) != self.cfg.pf_id {
            return Answer::err(d, AqRc::Einval);
        }
        if d.opcode == opc::RESTART_AN {
            let f = d.p8(2);
            if f & phy::RESTART_AN_LINK_RESTART == 0 {
                return Answer::err(d, AqRc::Einval);
            }
            let ena = f & phy::RESTART_AN_LINK_ENABLE != 0;
            // nothing to bring up without a configuration (or an NVM default)
            if ena && self.phy_cfg.is_none() && !self.cfg.link_enabled_at_boot {
                return Answer::err(d, AqRc::Einval);
            }
            self.apply_link(cx, ena);
            return Answer::ok(d);
        }
        if buf.len() < phy::CFG_SIZE {
            return Answer::err(d, AqRc::Einval);
        }
        let c = PhyCfg::read(buf);
        let (lo, hi) = self.cfg.port_phy_types();
        if c.caps & !phy::ena::VALID_MASK != 0
            || (c.phy_type_low == 0 && c.phy_type_high == 0)
            || c.phy_type_low & !lo != 0
            || c.phy_type_high & !hi != 0
            || c.link_fec_opt & !self.cfg.fec_options != 0
        {
            return Answer::err(d, AqRc::Einval);
        }
        self.phy_cfg = Some(c);
        self.phy_cfgs += 1;
        if c.caps & phy::ena::AUTO_LINK_UPDT != 0 {
            self.apply_link(cx, c.link_enabled());
        }
        Answer::ok(d)
    }

    // ------------------------------------------------------------------
    // LAN queues
    // ------------------------------------------------------------------

    fn process_tx(&mut self, cx: &mut Ctx, q: u16, tail: u32) {
        let Some(mut t) = self.txqs.get(&q).cloned() else {
            return;
        };
        let len = u32::from(t.ctx.qlen);
        let base = t.ctx.base << ice::wire::ctx::BASE_SHIFT;
        let mut frame: Vec<u8> = Vec::new();
        let mut ctx: Option<TxCtx> = None;
        let mut first_cmd = None;
        while t.head != tail && tail < len {
            let at = BusAddr(base + u64::from(t.head) * 16);
            let mut raw = [0u8; 16];
            cx.read(at, &mut raw);
            let next = (t.head + 1) % len;
            match desc::tx_dtype(&raw) {
                desc::DTYPE_CTX => {
                    ctx = Some(TxCtx::decode(&raw));
                    t.head = next;
                    continue;
                }
                desc::DTYPE_DATA => {}
                _ => break,
            }
            let dd = TxData::decode(&raw);
            let mut piece = vec![0u8; usize::from(dd.size)];
            cx.read(BusAddr(dd.addr), &mut piece);
            frame.extend_from_slice(&piece);
            let cmd = *first_cmd.get_or_insert(dd.cmd);
            if dd.cmd.is_set(TxCmd::EOP) {
                if cmd.is_set(TxCmd::IL2TAG1) && frame.len() >= 12 {
                    let tag = dd.l2tag1.to_be_bytes();
                    frame.splice(12..12, [0x81, 0x00, tag[0], tag[1]]);
                }
                let c = ctx.take().unwrap_or_default();
                if let Some(v) = c.l2tag2
                    && frame.len() >= 12
                {
                    // the VSI's outer tag type (0x8100), outside any inner tag
                    let tag = v.to_be_bytes();
                    frame.splice(12..12, [0x81, 0x00, tag[0], tag[1]]);
                }
                let f = TxFrame {
                    queue: q,
                    bytes: std::mem::take(&mut frame),
                    tso: c.tso,
                    outer_vlan: c.l2tag2,
                    cmd,
                };
                if self.cfg.loopback {
                    let bytes = f.bytes.clone();
                    self.inject_frame(cx, &bytes);
                }
                self.transmitted.push_back(f);
                first_cmd = None;
            }
            if dd.cmd.is_set(TxCmd::RS) {
                raw[8] = (raw[8] & 0xF0) | desc::DTYPE_DESC_DONE as u8;
                cx.write(at, &raw);
            }
            t.head = next;
        }
        self.txqs.insert(q, t);
        self.raise_cause(regs::qint_tqctl(usize::from(q)).offset);
    }

    fn rx_ctx(&self, q: u16) -> RxqCtx {
        let mut d = [0u32; 8];
        for (i, w) in d.iter_mut().enumerate() {
            *w = self.get(regs::qrx_context(i, usize::from(q)).offset);
        }
        RxqCtx::from_dwords(&d)
    }

    /// A frame arrives from the wire: switch it to a VSI by its MAC rules,
    /// write it into that VSI's first Rx queue. `false` if it was dropped
    /// (no rule, queue off, no buffer, too long).
    pub fn inject_frame(&mut self, cx: &mut Ctx, frame: &[u8]) -> bool {
        if !self.bus.is_present() || frame.len() < 14 {
            return false;
        }
        let dst: [u8; 6] = frame[0..6].try_into().unwrap_or([0; 6]);
        let Some(vsi) = self.rules.iter().find(|r| r.dst == dst).map(Rule::vsi) else {
            self.rx_missed += 1;
            return false;
        };
        let Some(v) = self.vsis.get(&vsi) else {
            self.rx_missed += 1;
            return false;
        };
        let q = v.props.q_first;
        let ctl = regs::QrxCtrl(self.get(regs::qrx_ctrl(usize::from(q)).offset));
        if !ctl.is_set(regs::QrxCtrl::QENA_STAT) {
            self.rx_missed += 1;
            return false;
        }
        let ctx = self.rx_ctx(q);
        let len = u32::from(ctx.qlen);
        let bufsz = usize::from(ctx.dbuf) << ice::wire::ctx::DBUF_SHIFT;
        if len < 8 || bufsz == 0 || frame.len() > usize::from(ctx.rxmax) {
            self.rx_missed += 1;
            return false;
        }
        let tail = self.get(regs::qrx_tail(usize::from(q)).offset) & !7;
        let mut r = self.rxqs.get(&q).copied().unwrap_or_default();
        let need = frame.len().div_ceil(bufsz) as u32;
        let avail = (tail + len - r.head) % len;
        if avail < need {
            self.rx_missed += 1;
            return false;
        }
        let base = ctx.base << ice::wire::ctx::BASE_SHIFT;
        let mut off = 0;
        let l3l4 = frame.len() >= 34 && frame[12..14] == [0x08, 0x00];
        while off < frame.len() {
            let at = BusAddr(base + u64::from(r.head) * 32);
            let mut raw = [0u8; 32];
            cx.read(at, &mut raw);
            let pkt = u64::from_le_bytes(raw[0..8].try_into().unwrap_or([0; 8]));
            let n = (frame.len() - off).min(bufsz);
            cx.write(BusAddr(pkt), &frame[off..off + n]);
            off += n;
            let mut s = RxStatus0(0).with(RxStatus0::DD, 1);
            if off == frame.len() {
                s = s.with(RxStatus0::EOF, 1);
                if l3l4 {
                    s = s.with(RxStatus0::L3L4P, 1);
                }
            }
            let wb = RxWriteback {
                rxdid: desc::RXDID_FLEX_NIC,
                ptype: if l3l4 { 23 } else { 1 },
                pkt_len: n as u16,
                status0: s,
                l2tag1: 0,
                rss_hash: 0,
            };
            cx.write(at, &wb.encode());
            r.head = (r.head + 1) % len;
        }
        self.rxqs.insert(q, r);
        self.raise_cause(regs::qint_rqctl(usize::from(q)).offset);
        true
    }

    // ------------------------------------------------------------------
    // Registers
    // ------------------------------------------------------------------

    fn read_reg(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        let now = cx.now();
        if off == regs::PFGEN_CTRL.offset {
            let busy = self.has(|f| matches!(f, Fault::PfResetStuck))
                || self.pf_reset_until.is_some_and(|u| now < u);
            return u32::from(busy);
        }
        if off == regs::GLGEN_RSTAT.offset {
            let busy = self.devstate_until.is_some_and(|u| now < u);
            return u32::from(busy) | (self.get(off) & 0xC);
        }
        if off == regs::GLNVM_ULD.offset && self.devstate_until.is_some_and(|u| now < u) {
            return 0;
        }
        if off == regs::GL_MNG_FWSM.offset {
            return if now < self.epoch + self.cfg.phy_fw_load {
                regs::MngFwsm::FW_LOADING.mask()
            } else {
                0
            };
        }
        if off == ADMINQ.atqlen.offset && self.has(|f| matches!(f, Fault::AqCritical)) {
            return self.get(off) | CqLen::CRIT.mask();
        }
        if off == regs::PFINT_OICR.offset {
            let v = self.get(off);
            self.set(off, 0);
            return v;
        }
        self.get(off)
    }

    fn write_reg(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let now = cx.now();
        match off {
            o if o == regs::PFGEN_CTRL.offset => {
                if v & 1 != 0 {
                    self.pf_reset_until = Some(now + self.cfg.reset_latency);
                    let keep_link = self.link_up;
                    let epoch = self.epoch;
                    self.power_on(epoch);
                    self.link_up = keep_link;
                }
            }
            o if o == regs::GLGEN_RTRIG.offset => {
                if v & 3 != 0 && self.grst_at.is_none() {
                    // the warning first (PFINT_OICR.GRST), the reset a moment later
                    let kind = if v & 2 != 0 { 2 } else { 1 };
                    let at = now + GRST_WARNING;
                    self.set(regs::GLGEN_RSTAT.offset, kind << 2);
                    self.raise_oicr(regs::Oicr::GRST.mask());
                    self.grst_at = Some((at, kind));
                    self.devstate_until = Some(at + self.cfg.global_reset_latency);
                }
            }
            o if o == ADMINQ.atqt.offset => {
                self.set(o, v);
                self.process_queue(cx, ADMINQ);
            }
            o if o == MAILBOXQ.atqt.offset => {
                self.set(o, v);
                self.process_queue(cx, MAILBOXQ);
            }
            o if o == ADMINQ.atqlen.offset
                || o == ADMINQ.arqlen.offset
                || o == MAILBOXQ.atqlen.offset
                || o == MAILBOXQ.arqlen.offset =>
            {
                // critical stays once firmware set it (AqCritical)
                let crit = self.get(o) & CqLen::CRIT.mask();
                self.set(
                    o,
                    v | if v & CqLen::ENABLE.mask() != 0 {
                        crit
                    } else {
                        0
                    },
                );
            }
            o if o == ADMINQ.atqh.offset
                || o == ADMINQ.arqh.offset
                || o == MAILBOXQ.atqh.offset
                || o == MAILBOXQ.arqh.offset =>
            {
                self.set(o, v & HEAD_MASK);
            }
            o if (regs::QTX_COMM_DBELL.offset
                ..regs::QTX_COMM_DBELL.offset + 4 * regs::MAX_TX_QUEUES)
                .contains(&o) =>
            {
                self.set(o, v);
                self.process_tx(cx, ((o - regs::QTX_COMM_DBELL.offset) / 4) as u16, v);
            }
            o if (regs::QRX_CTRL.offset..regs::QRX_CTRL.offset + 4 * regs::MAX_RX_QUEUES)
                .contains(&o) =>
            {
                let q = ((o - regs::QRX_CTRL.offset) / 4) as u16;
                let req = v & 1 != 0;
                let stuck = self.has(|f| matches!(f, Fault::RxQueueStuck));
                let stat = if stuck {
                    self.get(o) & 4
                } else if req {
                    4
                } else {
                    0
                };
                if req && stat != 0 && self.get(o) & 4 == 0 {
                    self.rxqs.insert(q, RxQ { head: 0 });
                }
                self.set(o, (v & 1) | stat);
            }
            o if (regs::GLINT_DYN_CTL.offset
                ..regs::GLINT_DYN_CTL.offset + 4 * regs::MAX_VECTORS)
                .contains(&o) =>
            {
                let vec = ((o - regs::GLINT_DYN_CTL.offset) / 4) as u16;
                let d = regs::DynCtl(v);
                let mut cur = regs::DynCtl(self.get(o));
                if !d.is_set(regs::DynCtl::INTENA_MSK) {
                    cur = cur.with(regs::DynCtl::INTENA, d.get(regs::DynCtl::INTENA));
                }
                if d.is_set(regs::DynCtl::CLEARPBA) {
                    self.pending.remove(&vec);
                }
                if d.is_set(regs::DynCtl::SWINT_TRIG) {
                    self.pending.insert(vec);
                }
                self.set(o, cur.0);
            }
            _ => self.set(off, v),
        }
    }
}

/// A name in a 28-byte field.
#[must_use]
pub fn name28(s: &[u8]) -> [u8; 28] {
    let mut n = [0u8; 28];
    let k = s.len().min(28);
    n[..k].copy_from_slice(&s[..k]);
    n
}

impl DwordRegs for IceModel {
    fn read_dword(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        self.read_reg(cx, offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write_reg(cx, offset, value);
    }
}

impl Device for IceModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        self.advance(cx);
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        self.advance(cx);
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if self.bus.is_present() {
            self.advance(cx);
        }
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        !self.asserted_vectors().is_empty()
    }

    /// Vectors with a pending cause and `GLINT_DYN_CTL.INTENA`.
    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.bus.is_present() {
            return Vec::new();
        }
        self.pending
            .iter()
            .copied()
            .filter(|v| {
                regs::DynCtl(self.get(regs::glint_dyn_ctl(usize::from(*v)).offset))
                    .is_set(regs::DynCtl::INTENA)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_topology_has_every_layer() {
        let m = IceModel::new(ModelConfig::default());
        let nodes = m.sched_nodes();
        assert_eq!(nodes.len(), 9);
        assert_eq!(nodes.iter().filter(|n| n.3 == elem_type::LEAF).count(), 1);
        let e = IceModel::new(ModelConfig::e823());
        assert_eq!(e.sched_nodes().len(), 5);
    }

    #[test]
    fn packages_parse_under_the_drivers_codec() {
        let p = pkg::default_package();
        let parsed = ddp::Package::parse(&p).unwrap();
        let (_, meta) = parsed.info(ddp::seg_type::ICE_E810).unwrap();
        assert_eq!(meta.ver, pkg::DEFAULT_VERSION);
        assert_eq!(
            parsed
                .plan(ddp::seg_type::ICE_E810, ddp::sign_type::RSA2K)
                .unwrap()
                .count(),
            4
        );
        let s = pkg::signed(pkg::DEFAULT_VERSION, 3);
        let parsed = ddp::Package::parse(&s).unwrap();
        let hunks: Vec<_> = parsed
            .plan(ddp::seg_type::ICE_E810, ddp::sign_type::RSA2K)
            .unwrap()
            .collect();
        assert_eq!(hunks.iter().filter(|h| h.last).count(), 1);
        assert_eq!(hunks.len(), 2 + 4);
    }
}
