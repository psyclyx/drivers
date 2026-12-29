//! # halos-i40e-model
//!
//! A software Intel XL710 (or X722) PF implementing [`sim::Device`], with
//! a minimal firmware behind the Admin Queue. Written from the register
//! and Admin Queue definitions (Linux `i40e_register.h`,
//! `i40e_adminq_cmd.h`, `libie/adminq.h`) independently of the driver's
//! behaviour; it shares only the driver's register names and the pure
//! codecs in `i40e::wire`:
//!
//! * reset: `GLGEN_RSTAT` (a global reset in progress for
//!   [`ModelConfig::global_reset`] after power-on), `GLNVM_ULD` done,
//!   `PFGEN_CTRL.PFSWR` self-clearing after [`ModelConfig::pf_reset_latency`]
//!   and resetting the PF's queues, interrupts, Admin Queue and HMC;
//!   `GL_FWSTS`, the PF number, the queue and vector allocations;
//! * the shadow RAM through `GLNVM_SRCTL`/`GLNVM_SRDATA`, over an image
//!   whose checksum the model computes;
//! * the Admin Queue: firmware takes a command when `PF_ATQT` moves (after
//!   [`ModelConfig::fw_latency`]), answers `get_version`, the NVM resource,
//!   `list_func_capabilities` (with `ENOMEM` for a short buffer),
//!   `mac_address_read`, `clear_pxe_mode`, `get_switch_config` (one VSI
//!   after a reset), `set_switch_config`, `get/update_vsi_parameters`,
//!   `get_link_status` (link status events on/off), `set_phy_int_mask`,
//!   `nvm_read` and `queue_shutdown`, writes back the descriptor and the
//!   indirect buffer and moves `PF_ATQH`; anything else is `ESRCH`;
//! * filters: the main VSI's MAC/VLAN table (the NVM's any-VLAN filter
//!   for the station address after a reset; [`ModelConfig::filter_capacity`]
//!   entries), `add_macvlan` per-element `MM_ERR_NO_RES` when full (or for
//!   multicast without `USE_SHARED_MAC`, or broadcast), `remove_macvlan`
//!   per-element error codes and `ENOENT` for an absent entry,
//!   `set_vsi_promiscuous_modes` (per VLAN too, `RX_ONLY` from API 1.5);
//!   received frames pass the filters or the promiscuous bits;
//! * RSS: `PFQF_HENA`, `PFQF_CTL_0`, and on XL710 `PFQF_HKEY`/`PFQF_HLUT`
//!   (through the registers, or `rx_ctl_reg_read`/`write` on API 1.5+);
//!   on X722 `set_rss_key`/`set_rss_lut` (refused on XL710, whose
//!   registers X722's hash ignores); IPv4 frames of an enabled type are
//!   steered by the Toeplitz hash through the table and carry the hash;
//! * the receive queue: link events posted into the driver's buffers when
//!   the link changes, status events are on and not masked (status events
//!   then turn off, as firmware's do), `ICR0.ADMINQ`;
//! * the HMC: direct segment descriptors (`PFHMC_SD*`), the FPM bases;
//!   a queue enable reads its context from host memory through them;
//! * LAN queues: Tx walks data and context descriptors on `QTX_TAIL`,
//!   records frames and writes the head back; Rx is fed by
//!   [`I40eModel::inject_frame`] (filters, RSS or a stand-in spread over the
//!   main VSI's queues, multi-buffer frames); queue causes go to
//!   `ICR0.QUEUE_0` or their MSI-X vector;
//! * fault injection ([`Fault`]) and [`I40eModel::vanish`].

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::time::Duration;

use hw::{BusAddr, Instant, PciId};
use i40e::quirks::{self, MacType, dev_id};
use i40e::regs::{self, Qena, Qint, Srctl};
use i40e::wire::aq::opc;
use i40e::wire::cmd::{
    self, ElementType, FwVersion, LinkSpeed, LinkStatus, SwitchElement, VsiCompletion,
    VsiProperties,
};
use i40e::wire::filter::{
    self as wfilter, AddElem, ELEM_SIZE, MM_ERR_NO_RES, MacVlan, MacvlanCompletion, PromiscModes,
    RemoveElem, promisc,
};
use i40e::wire::hmc::{RxqContext, TxqContext};
use i40e::wire::rss::{self as wrss, HKEY_ARRAY_SIZE, pctype};
use i40e::wire::rx::{FLTSTAT_RSS_HASH, RxStatus, RxWriteback};
use i40e::wire::tx::{DTYPE_CONTEXT, DTYPE_DATA, TxContext, TxData, cmd as txcmd, dtype};
use libie::caps::{Elem as CapElem, id as caps};
use libie::desc::{AqFlags, AqRc, DESC_SIZE, Desc};
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// The BAR the model decodes.
pub const BAR0_SIZE: usize = regs::BAR0_SIZE;
/// The default station address.
pub const DEFAULT_MAC: [u8; 6] = [0x52, 0x54, 0x00, 0x40, 0x0e, 0x01];
/// The port address firmware reports.
pub const PORT_MAC: [u8; 6] = [0x52, 0x54, 0x00, 0x40, 0x0e, 0x00];
/// The main VSI's SEID after a reset.
pub const MAIN_VSI_SEID: u16 = 390;
/// The MAC's SEID (the main VSI's uplink).
pub const MAC_SEID: u16 = 160;
/// The PF RSS table firmware reports (`rss_table_size`).
pub const RSS_TABLE_SIZE: usize = 512;
/// The main VSI's number.
pub const MAIN_VSI_NUMBER: u16 = 3;
/// The TC0 queue set handle firmware gives the main VSI.
pub const QS_HANDLE: u16 = 0x0021;

/// The PCI id for `device`.
#[must_use]
pub const fn pci_id(device: u16) -> PciId {
    quirks::pci_id(device)
}

/// Faults only the device can express.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Firmware never completes a command (`PF_ATQH` stays).
    AdminStall,
    /// Firmware never completes a command and sets `ATQLEN.ATQCRIT`.
    AdminCritical,
    /// Firmware answers `opcode` with `rc` (once per command).
    AdminError {
        /// The opcode.
        opcode: u16,
        /// The return code.
        rc: AqRc,
    },
    /// The first `n` NVM resource requests answer `EBUSY` with a time left.
    NvmBusy {
        /// How many.
        n: u32,
    },
    /// `list_func_capabilities` wants more than 40 records' room once.
    CapsEnomem,
    /// The switch reports no VSI.
    NoMainVsi,
    /// The shadow RAM checksum word is wrong.
    BadChecksum,
    /// `QENA_STAT` never follows `QENA_REQ` on queue 0.
    QueueStuck,
    /// `PFGEN_CTRL.PFSWR` never clears.
    PfResetStuck,
    /// Firmware does not answer the first `n` commands (each a timeout).
    FirmwareSlow {
        /// How many.
        n: u32,
    },
}

/// Static model properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI device id (selects XL710 or X722).
    pub device: u16,
    /// Station address.
    pub mac: [u8; 6],
    /// PF number (`PF_FUNC_RID`).
    pub pf_id: u8,
    /// Port (`PFGEN_PORTNUM`).
    pub port: u8,
    /// Firmware and API versions.
    pub fw: FwVersion,
    /// Queue pairs the function gets.
    pub queues: u16,
    /// The function's first absolute queue.
    pub base_queue: u16,
    /// MSI-X vectors.
    pub msix: u16,
    /// A link partner (or module) is present.
    pub partner: bool,
    /// The speed the link comes up at.
    pub speed: LinkSpeed,
    /// From link status events being enabled to the link coming up.
    pub link_latency: Duration,
    /// From `PF_ATQT` moving to firmware's write-back.
    pub fw_latency: Duration,
    /// From `PFSWR` to its self-clear.
    pub pf_reset_latency: Duration,
    /// A global reset in progress for this long after power-on.
    pub global_reset: Duration,
    /// `GLGEN_RSTCTL.GRSTDEL` (100 ms units).
    pub grstdel: u32,
    /// `GLNVM_GENS.SR_SIZE`: the shadow RAM is `2^n` KiB of words × 512.
    pub sr_size_exp: u32,
    /// `GL_FWSTS.FWS1B`.
    pub fws1b: u32,
    /// Blank NVM programming mode (`GLNVM_FLA.LOCKED` clear).
    pub blank_nvm: bool,
    /// Perfect MAC/VLAN filters firmware has room for on the main VSI.
    pub filter_capacity: usize,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            device: dev_id::SFP_XL710,
            mac: DEFAULT_MAC,
            pf_id: 0,
            port: 0,
            fw: FwVersion {
                rom_ver: 0,
                fw_build: 52_809,
                fw_major: 8,
                fw_minor: 15,
                api_major: 1,
                api_minor: 9,
            },
            queues: 64,
            base_queue: 0,
            msix: 129,
            partner: true,
            speed: LinkSpeed::G40,
            link_latency: Duration::from_millis(30),
            fw_latency: Duration::from_micros(100),
            pf_reset_latency: Duration::from_millis(3),
            global_reset: Duration::ZERO,
            grstdel: 2,
            sr_size_exp: 2,
            fws1b: 0,
            blank_nvm: false,
            filter_capacity: 64,
        }
    }
}

impl ModelConfig {
    /// An X722 (NVM through the Admin Queue).
    #[must_use]
    pub fn x722() -> Self {
        Self {
            device: dev_id::SFP_X722,
            fw: FwVersion {
                rom_ver: 0,
                fw_build: 63_000,
                fw_major: 6,
                fw_minor: 0,
                api_major: 1,
                api_minor: 8,
            },
            speed: LinkSpeed::G10,
            ..Self::default()
        }
    }
    /// The MAC the device id selects.
    #[must_use]
    pub fn mac_type(&self) -> MacType {
        quirks::board_for(hw::PciKey::new(pci_id(self.device))).map_or(MacType::Xl710, |b| b.mac)
    }
    /// Shadow RAM words.
    #[must_use]
    pub const fn sr_words(&self) -> usize {
        (1 << self.sr_size_exp) * 512
    }
}

/// A frame the model transmitted, with what the descriptors asked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxFrame {
    /// The PF queue.
    pub queue: u16,
    /// The bytes gathered from the data descriptors.
    pub bytes: Vec<u8>,
    /// The first data descriptor's command bits.
    pub cmd: u16,
    /// Its `OFFSET` field.
    pub offset: u32,
    /// `L2TAG1` when `IL2TAG1`.
    pub vlan: Option<u16>,
    /// The context descriptor, if one preceded.
    pub context: Option<TxContext>,
}

#[derive(Debug, Clone, Copy, Default)]
struct TxQ {
    enabled: bool,
    ctx: TxqContext,
    head: u32,
    tail: u32,
}

#[derive(Debug, Clone, Copy, Default)]
struct RxQ {
    enabled: bool,
    ctx: RxqContext,
    head: u32,
    tail: u32,
}

/// The model.
#[derive(Debug)]
pub struct I40eModel {
    cfg: ModelConfig,
    regs: BTreeMap<usize, u32>,
    nvm: Vec<u16>,
    faults: Vec<Fault>,
    bus: Presence,
    now: Instant,
    grst_until: Instant,
    pfr_done_at: Option<Instant>,
    aq_due: Option<Instant>,
    asq_ntc: u32,
    arq_head: u32,
    link_up: bool,
    link_up_at: Option<Instant>,
    pending_link_event: bool,
    lse: bool,
    phy_int_mask: u16,
    nvm_owned: bool,
    vsi: VsiProperties,
    vsi_present: bool,
    sds: BTreeMap<u32, u64>,
    tx: Vec<TxQ>,
    rx: Vec<RxQ>,
    icr0: u32,
    vec_pending: BTreeSet<u16>,
    transmitted: VecDeque<TxFrame>,
    /// Admin Queue commands answered, by opcode.
    pub commands: BTreeMap<u16, u32>,
    /// ARQ events posted.
    pub events_posted: u32,
    /// Events firmware could not post (no free ARQ buffer).
    pub arq_overflows: u32,
    /// Frames the filters or the rings refused.
    pub rx_dropped: u64,
    /// Frames delivered.
    pub rx_delivered: u64,
    /// Descriptors the model could not interpret.
    pub bad_descriptors: u64,
    /// `set_switch_config` flags last written.
    pub switch_flags: Option<u16>,
    filters: Vec<MacVlan>,
    promisc: u16,
    vlan_promisc: BTreeMap<u16, u16>,
    rss_key_aq: Option<[u8; HKEY_ARRAY_SIZE]>,
    rss_lut_aq: Option<Vec<u8>>,
    /// Frames RSS steered to a queue the main VSI does not have.
    pub rss_misrouted: u64,
}

impl I40eModel {
    /// A PF as after power-on.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let nvm = nvm_image(&cfg);
        let q = usize::from(cfg.queues);
        let mut m = Self {
            regs: BTreeMap::new(),
            nvm,
            faults: Vec::new(),
            bus: Presence::new(BAR0_SIZE),
            now: Instant::ZERO,
            grst_until: Instant::ZERO + cfg.global_reset,
            pfr_done_at: None,
            aq_due: None,
            asq_ntc: 0,
            arq_head: 0,
            link_up: false,
            link_up_at: None,
            pending_link_event: false,
            lse: false,
            phy_int_mask: 0,
            nvm_owned: false,
            vsi: VsiProperties::default(),
            vsi_present: true,
            sds: BTreeMap::new(),
            tx: vec![TxQ::default(); q],
            rx: vec![RxQ::default(); q],
            icr0: 0,
            vec_pending: BTreeSet::new(),
            transmitted: VecDeque::new(),
            commands: BTreeMap::new(),
            events_posted: 0,
            arq_overflows: 0,
            rx_dropped: 0,
            rx_delivered: 0,
            bad_descriptors: 0,
            switch_flags: None,
            filters: Vec::new(),
            promisc: 0,
            vlan_promisc: BTreeMap::new(),
            rss_key_aq: None,
            rss_lut_aq: None,
            rss_misrouted: 0,
            cfg,
        };
        m.power_on();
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
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }

    fn power_on(&mut self) {
        let c = self.cfg.clone();
        self.set(regs::GLGEN_RSTCTL.offset, c.grstdel);
        self.set(regs::GLNVM_ULD.offset, (1 << 3) | (1 << 4));
        self.set(regs::GL_FWSTS.offset, c.fws1b << 16);
        self.set(regs::PFGEN_PORTNUM.offset, u32::from(c.port));
        self.set(regs::PF_FUNC_RID.offset, u32::from(c.pf_id));
        self.set(regs::GLNVM_GENS.offset, c.sr_size_exp << 5);
        self.set(regs::GLNVM_FLA.offset, if c.blank_nvm { 0 } else { 1 << 6 });
        self.set(regs::GLNVM_SRCTL.offset, 1 << 31);
        self.set(regs::GLPCI_CNF2.offset, u32::from(c.msix) << 2);
        let first = u32::from(c.base_queue);
        let last = first + u32::from(c.queues) - 1;
        self.set(regs::PFLAN_QALLOC.offset, first | (last << 16) | (1 << 31));
        self.set(regs::GLHMC_LANQMAX.offset, 1536);
        self.set(regs::GLHMC_LANTXOBJSZ.offset, 7);
        self.set(regs::GLHMC_LANRXOBJSZ.offset, 5);
        self.set(regs::GLHMC_FCOEDDPOBJSZ.offset, 6);
        self.set(regs::GLHMC_FCOEFOBJSZ.offset, 6);
        self.set(regs::REG_MSS.offset, 0x80 << 16);
        self.pf_reset_state();
    }

    /// What a PF reset clears.
    fn pf_reset_state(&mut self) {
        for r in [
            regs::PF_ATQBAL,
            regs::PF_ATQBAH,
            regs::PF_ATQH,
            regs::PF_ATQT,
            regs::PF_ARQBAL,
            regs::PF_ARQBAH,
            regs::PF_ARQH,
            regs::PF_ARQT,
        ] {
            self.set(r.offset, 0);
        }
        self.set(regs::PF_ATQLEN.offset, 0);
        self.set(regs::PF_ARQLEN.offset, 0);
        self.set(regs::PFINT_ICR0_ENA.offset, 0);
        self.set(regs::PFINT_DYN_CTL0.offset, 0);
        self.asq_ntc = 0;
        self.arq_head = 0;
        self.aq_due = None;
        self.lse = false;
        self.nvm_owned = false;
        self.sds.clear();
        self.icr0 = 0;
        self.vec_pending.clear();
        for t in &mut self.tx {
            *t = TxQ::default();
        }
        for r in &mut self.rx {
            *r = RxQ::default();
        }
        let q = self.cfg.queues as usize;
        for i in 0..q {
            self.set(regs::qtx_ena(i).offset, 0);
            self.set(regs::qrx_ena(i).offset, 0);
        }
        // The main VSI is back to firmware's defaults: TC0, one queue.
        self.vsi = VsiProperties {
            mapping_flags: cmd::VSI_QUE_MAP_CONTIG,
            tc_mapping: [0; 8],
            qs_handle: [
                QS_HANDLE, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
            ],
            stat_counter_idx: 3,
            port_vlan_flags: 0,
            ..VsiProperties::default()
        };
        self.vsi.queue_mapping[0] = self.cfg.base_queue;
        // The NVM's default filter for the station address, on any VLAN
        // (Linux's i40e_rm_default_mac_filter() removes it); no promiscuous
        // mode, not even broadcast.
        self.filters = vec![MacVlan::any_vlan(eth::MacAddr(self.cfg.mac))];
        self.promisc = 0;
        self.vlan_promisc.clear();
    }

    /// Inject a fault (it stays until [`clear_faults`](Self::clear_faults)).
    pub fn inject(&mut self, f: Fault) {
        if f == Fault::BadChecksum {
            self.nvm[i40e::nvm::SR_SW_CHECKSUM_WORD as usize] ^= 0x5A5A;
        }
        if f == Fault::NoMainVsi {
            self.vsi_present = false;
        }
        self.faults.push(f);
    }
    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        if self.has(Fault::BadChecksum) {
            self.nvm[i40e::nvm::SR_SW_CHECKSUM_WORD as usize] ^= 0x5A5A;
        }
        self.vsi_present = true;
        self.faults.clear();
    }
    /// The device leaves the bus.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }
    /// Connect or disconnect the partner.
    pub fn set_partner(&mut self, cx: &mut Ctx, on: bool) {
        self.advance(cx);
        self.cfg.partner = on;
        if on {
            self.link_up_at = Some(self.now + self.cfg.link_latency);
            cx.wake_at(self.now + self.cfg.link_latency);
        } else {
            self.link_up_at = None;
            self.set_link(false);
            self.flush_link_event(cx);
        }
    }
    /// Is the link up?
    #[must_use]
    pub fn link_up(&self) -> bool {
        self.link_up
    }
    /// A register without side effects.
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        self.get(off)
    }
    /// The shadow RAM.
    pub fn nvm_mut(&mut self) -> &mut Vec<u16> {
        &mut self.nvm
    }
    /// The main VSI's properties as firmware holds them.
    #[must_use]
    pub fn vsi(&self) -> VsiProperties {
        self.vsi
    }
    /// The Tx context queue `q` was enabled with.
    #[must_use]
    pub fn tx_context(&self, q: usize) -> Option<TxqContext> {
        self.tx.get(q).filter(|t| t.enabled).map(|t| t.ctx)
    }
    /// The Rx context queue `q` was enabled with.
    #[must_use]
    pub fn rx_context(&self, q: usize) -> Option<RxqContext> {
        self.rx.get(q).filter(|r| r.enabled).map(|r| r.ctx)
    }
    /// The next transmitted frame.
    pub fn take_transmitted(&mut self) -> Option<TxFrame> {
        self.transmitted.pop_front()
    }
    /// Link status events are on.
    #[must_use]
    pub fn lse(&self) -> bool {
        self.lse
    }
    /// The main VSI's MAC/VLAN filter table as firmware holds it.
    #[must_use]
    pub fn filters(&self) -> &[MacVlan] {
        &self.filters
    }
    /// The main VSI's promiscuous flags (`I40E_AQC_SET_VSI_*`).
    #[must_use]
    pub fn promisc(&self) -> u16 {
        self.promisc
    }
    /// The main VSI's promiscuous flags for frames tagged `vid`.
    #[must_use]
    pub fn vlan_promisc(&self, vid: u16) -> u16 {
        self.vlan_promisc.get(&vid).copied().unwrap_or(0)
    }
    /// The hash enables (`PFQF_HENA`).
    #[must_use]
    pub fn hena(&self) -> u64 {
        u64::from(self.get(regs::pfqf_hena(0).offset))
            | (u64::from(self.get(regs::pfqf_hena(1).offset)) << 32)
    }
    /// The RSS key the hash uses: the `PFQF_HKEY` registers on XL710, the
    /// `set_rss_key` buffer on X722 (whose registers the model ignores).
    #[must_use]
    pub fn rss_key(&self) -> Option<Vec<u8>> {
        if self.cfg.mac_type() == MacType::X722 {
            return self.rss_key_aq.map(|k| k.to_vec());
        }
        let k: Vec<u8> = (0..wrss::HKEY_DWORDS)
            .flat_map(|i| self.get(regs::pfqf_hkey(i).offset).to_le_bytes())
            .collect();
        k.iter().any(|b| *b != 0).then_some(k)
    }
    /// The RSS lookup table the hash uses: `PFQF_HLUT` (128 or, with
    /// `PFQF_CTL_0.HASHLUTSIZE`, 512 entries) on XL710, the `set_rss_lut`
    /// buffer on X722.
    #[must_use]
    pub fn rss_lut(&self) -> Option<Vec<u8>> {
        if self.cfg.mac_type() == MacType::X722 {
            return self.rss_lut_aq.clone();
        }
        let big = self.get(regs::PFQF_CTL_0.offset) & (1 << 16) != 0;
        let n = if big {
            wrss::HLUT_DWORDS
        } else {
            wrss::HLUT_DWORDS / 4
        };
        Some(
            (0..n)
                .flat_map(|i| self.get(regs::pfqf_hlut(i).offset).to_le_bytes())
                .collect(),
        )
    }

    // -------------------------------------------------------------
    // Time
    // -------------------------------------------------------------

    fn advance(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        self.now = now;
        if let Some(t) = self.pfr_done_at
            && now >= t
        {
            self.pfr_done_at = None;
            self.pf_reset_state();
            let c = self.get(regs::PFGEN_CTRL.offset) & !1;
            self.set(regs::PFGEN_CTRL.offset, c);
        }
        if let Some(t) = self.link_up_at
            && now >= t
        {
            self.link_up_at = None;
            if self.cfg.partner {
                self.set_link(true);
                self.flush_link_event(cx);
            }
        }
        if let Some(t) = self.aq_due
            && now >= t
        {
            self.aq_due = None;
            self.run_firmware(cx);
        }
    }

    fn next_wake(&self) -> Option<Instant> {
        [self.pfr_done_at, self.link_up_at, self.aq_due]
            .into_iter()
            .flatten()
            .min()
    }

    // -------------------------------------------------------------
    // Registers
    // -------------------------------------------------------------

    fn read_reg(&mut self, off: usize) -> u32 {
        match off {
            o if o == regs::GLGEN_RSTAT.offset => u32::from(self.now < self.grst_until),
            o if o == regs::PFINT_ICR0.offset => {
                let v = self.icr0;
                self.icr0 = 0;
                v
            }
            o if o == regs::PF_ATQH.offset => self.asq_ntc,
            o if o == regs::PF_ARQH.offset => self.arq_head,
            _ => self.get(off),
        }
    }

    fn write_reg(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let q = usize::from(self.cfg.queues);
        match off {
            o if o == regs::PFGEN_CTRL.offset => {
                self.set(off, v);
                if v & 1 != 0 && !self.has(Fault::PfResetStuck) {
                    self.pfr_done_at = Some(self.now + self.cfg.pf_reset_latency);
                }
            }
            o if o == regs::GLNVM_SRCTL.offset => {
                if v & (1 << 30) != 0 {
                    let addr = Srctl(v).get(Srctl::ADDR) as usize;
                    let w = self.nvm.get(addr).copied().unwrap_or(0xFFFF);
                    self.set(regs::GLNVM_SRDATA.offset, u32::from(w) << 16);
                }
                self.set(off, 1 << 31);
            }
            o if o == regs::PF_ATQT.offset => {
                self.set(off, v);
                if self.aq_due.is_none() {
                    self.aq_due = Some(self.now + self.cfg.fw_latency);
                    if self.cfg.fw_latency.is_zero() {
                        self.aq_due = None;
                        self.run_firmware(cx);
                    }
                }
            }
            o if o == regs::PF_ATQH.offset => self.asq_ntc = v & 0x3FF,
            o if o == regs::PF_ARQH.offset => self.arq_head = v & 0x3FF,
            o if o == regs::PF_ARQT.offset => {
                self.set(off, v & 0x3FF);
                self.flush_link_event(cx);
            }
            o if o == regs::PFHMC_SDCMD.offset => {
                let idx = v & 0xFFF;
                if v & (1 << 31) != 0 {
                    let lo = self.get(regs::PFHMC_SDDATALOW.offset);
                    let hi = self.get(regs::PFHMC_SDDATAHIGH.offset);
                    if lo & 1 != 0 && lo & 2 != 0 {
                        let pa = (u64::from(hi) << 32) | u64::from(lo & 0xFFFF_F000);
                        self.sds.insert(idx, pa);
                    } else {
                        self.sds.remove(&idx);
                    }
                }
                self.set(off, v);
            }
            o if (regs::QTX_ENA.offset..regs::QTX_ENA.offset + 4 * q).contains(&o) => {
                self.tx_enable(cx, (o - regs::QTX_ENA.offset) / 4, v);
            }
            o if (regs::QRX_ENA.offset..regs::QRX_ENA.offset + 4 * q).contains(&o) => {
                self.rx_enable(cx, (o - regs::QRX_ENA.offset) / 4, v);
            }
            o if (regs::QTX_TAIL.offset..regs::QTX_TAIL.offset + 4 * q).contains(&o) => {
                let i = (o - regs::QTX_TAIL.offset) / 4;
                self.tx[i].tail = v;
                self.set(off, v);
                self.process_tx(cx, i);
            }
            o if (regs::QTX_HEAD.offset..regs::QTX_HEAD.offset + 4 * q).contains(&o) => {
                let i = (o - regs::QTX_HEAD.offset) / 4;
                self.tx[i].head = v;
                self.set(off, v);
            }
            o if (regs::QRX_TAIL.offset..regs::QRX_TAIL.offset + 4 * q).contains(&o) => {
                let i = (o - regs::QRX_TAIL.offset) / 4;
                self.rx[i].tail = v;
                self.set(off, v);
            }
            _ => self.set(off, v),
        }
    }

    // -------------------------------------------------------------
    // HMC and queues
    // -------------------------------------------------------------

    fn fpm_addr(&self, fpm: u64) -> Option<BusAddr> {
        let sd = (fpm / i40e::hmc::DIRECT_BP_SIZE) as u32;
        let pa = self.sds.get(&sd)?;
        Some(BusAddr(pa + fpm % i40e::hmc::DIRECT_BP_SIZE))
    }

    fn context_addr(&self, tx: bool, q: usize) -> Option<BusAddr> {
        let f = usize::from(self.cfg.pf_id);
        let (base, cnt, size) = if tx {
            (
                regs::glhmc(regs::GLHMC_LANTXBASE, f),
                regs::glhmc(regs::GLHMC_LANTXCNT, f),
                128u64,
            )
        } else {
            (
                regs::glhmc(regs::GLHMC_LANRXBASE, f),
                regs::glhmc(regs::GLHMC_LANRXCNT, f),
                32u64,
            )
        };
        if q as u32 >= self.get(cnt.offset) {
            return None;
        }
        let fpm = u64::from(self.get(base.offset)) * 512 + size * q as u64;
        self.fpm_addr(fpm)
    }

    #[allow(clippy::many_single_char_names)]
    fn tx_enable(&mut self, cx: &mut Ctx, i: usize, v: u32) {
        let off = regs::qtx_ena(i).offset;
        let stuck = i == 0 && self.has(Fault::QueueStuck);
        let req = v & 1 != 0;
        if req && !self.tx[i].enabled && !stuck {
            let Some(a) = self.context_addr(true, i) else {
                self.bad_descriptors += 1;
                self.set(off, Qena(v).0);
                return;
            };
            let mut b = [0u8; 128];
            cx.read(a, &mut b);
            let ctx = TxqContext::decode(&b);
            let t = &mut self.tx[i];
            t.ctx = ctx;
            t.enabled = true;
            t.tail = 0;
            self.set(
                off,
                Qena(0).with(Qena::QENA_REQ, 1).with(Qena::QENA_STAT, 1).0,
            );
        } else if !req && !stuck {
            self.tx[i].enabled = false;
            self.set(off, 0);
        } else {
            self.set(off, (self.get(off) & !1) | (v & 1));
        }
    }

    #[allow(clippy::many_single_char_names)]
    fn rx_enable(&mut self, cx: &mut Ctx, i: usize, v: u32) {
        let off = regs::qrx_ena(i).offset;
        let req = v & 1 != 0;
        if req && !self.rx[i].enabled {
            let Some(a) = self.context_addr(false, i) else {
                self.bad_descriptors += 1;
                self.set(off, v);
                return;
            };
            let mut b = [0u8; 32];
            cx.read(a, &mut b);
            let r = &mut self.rx[i];
            r.ctx = RxqContext::decode(&b);
            r.enabled = true;
            r.head = 0;
            self.set(
                off,
                Qena(0).with(Qena::QENA_REQ, 1).with(Qena::QENA_STAT, 1).0,
            );
        } else if !req {
            self.rx[i].enabled = false;
            self.set(off, 0);
        }
    }

    fn queue_cause(&mut self, rx: bool, q: usize) {
        let reg = if rx {
            regs::qint_rqctl(q)
        } else {
            regs::qint_tqctl(q)
        };
        let c = Qint(self.get(reg.offset));
        if !c.is_set(Qint::CAUSE_ENA) {
            return;
        }
        let v = c.get(Qint::MSIX_INDX) as u16;
        if v == 0 {
            self.icr0 |= 1 | (1 << 1);
        } else {
            self.vec_pending.insert(v);
        }
    }

    fn process_tx(&mut self, cx: &mut Ctx, i: usize) {
        if !self.tx[i].enabled {
            return;
        }
        let t = self.tx[i];
        let count = u32::from(t.ctx.qlen);
        if count == 0 {
            return;
        }
        let base = t.ctx.base * 128;
        let mut head = t.head;
        let mut bytes = Vec::new();
        let mut first: Option<TxData> = None;
        let mut context = None;
        let mut sent = false;
        while head != t.tail % count {
            let mut raw = [0u8; 16];
            cx.read(BusAddr(base + u64::from(head) * 16), &mut raw);
            head = (head + 1) % count;
            match dtype(&raw) {
                DTYPE_CONTEXT => context = TxContext::decode(&raw),
                DTYPE_DATA => {
                    let Some(d) = TxData::decode(&raw) else {
                        continue;
                    };
                    let mut buf = vec![0u8; usize::from(d.size)];
                    cx.read(BusAddr(d.addr), &mut buf);
                    bytes.extend_from_slice(&buf);
                    if first.is_none() {
                        first = Some(d);
                    }
                    if d.cmd & txcmd::EOP != 0 {
                        let f = first.take().unwrap_or(d);
                        self.transmitted.push_back(TxFrame {
                            queue: i as u16,
                            bytes: std::mem::take(&mut bytes),
                            cmd: f.cmd,
                            offset: f.offset,
                            vlan: (f.cmd & txcmd::IL2TAG1 != 0).then_some(f.l2tag1),
                            context: context.take(),
                        });
                        sent = true;
                    }
                }
                _ => self.bad_descriptors += 1,
            }
        }
        self.tx[i].head = head;
        if t.ctx.head_wb_ena {
            cx.write_u32_le(BusAddr(t.ctx.head_wb_addr), head);
        }
        if sent {
            self.queue_cause(false, i);
        }
    }

    /// Offer a frame from the wire: filtered on the station address
    /// (and broadcast/multicast), steered over the main VSI's TC0 queues by
    /// a stand-in hash, written into posted buffers. `false` if refused.
    pub fn inject_frame(&mut self, cx: &mut Ctx, frame: &[u8]) -> bool {
        if frame.len() < 14 || !self.link_up {
            self.rx_dropped += 1;
            return false;
        }
        let mut dst = [0u8; 6];
        dst.copy_from_slice(&frame[0..6]);
        let tagged = u16::from_be_bytes([frame[12], frame[13]]) == 0x8100 && frame.len() >= 18;
        let (vid, l2) = if tagged {
            (u16::from_be_bytes([frame[14], frame[15]]) & 0x0FFF, 18)
        } else {
            (0, 14)
        };
        if !self.accepts(eth::MacAddr(dst), vid, tagged) {
            self.rx_dropped += 1;
            return false;
        }
        let (off, n) = cmd::tc_qmap_decode(self.vsi.tc_mapping[0]);
        let rss = self.rss(frame, l2);
        let q = if let Some((_, entry)) = rss {
            if u16::from(entry) >= n {
                self.rss_misrouted += 1;
                self.rx_dropped += 1;
                return false;
            }
            usize::from(off) + usize::from(entry)
        } else {
            // A stand-in spread for frames RSS does not hash.
            let h = frame
                .iter()
                .fold(0u32, |h, b| h.wrapping_mul(31).wrapping_add(u32::from(*b)));
            usize::from(off) + (h % u32::from(n)) as usize
        };
        let Some(r) = self.rx.get(q).copied() else {
            self.rx_dropped += 1;
            return false;
        };
        let count = u32::from(r.ctx.qlen);
        let buf_len = usize::from(r.ctx.dbuff) * 128;
        if !r.enabled || count == 0 || buf_len == 0 {
            self.rx_dropped += 1;
            return false;
        }
        let pieces = frame.len().div_ceil(buf_len) as u32;
        let avail = (r.tail + count - r.head) % count;
        if avail < pieces {
            self.rx_dropped += 1;
            return false;
        }
        let base = r.ctx.base * 128;
        let mut head = r.head;
        for (k, chunk) in frame.chunks(buf_len).enumerate() {
            let da = BusAddr(base + u64::from(head) * 16);
            let pkt = cx.read_u64_le(da);
            cx.write(BusAddr(pkt), chunk);
            let last = k as u32 + 1 == pieces;
            let mut st = RxStatus(0).with(RxStatus::DD, 1);
            if rss.is_some() {
                st = st.with(RxStatus::FLTSTAT, FLTSTAT_RSS_HASH);
            }
            if last {
                st = st.with(RxStatus::EOF, 1);
            }
            let w = RxWriteback {
                status: st,
                length: chunk.len() as u16,
                rss: rss.map_or(0, |(h, _)| h),
                ..RxWriteback::default()
            };
            cx.write(da, &w.encode());
            head = (head + 1) % count;
        }
        self.rx[q].head = head;
        self.rx_delivered += 1;
        self.queue_cause(true, q);
        true
    }

    // -------------------------------------------------------------
    // Link and the receive queue
    // -------------------------------------------------------------

    fn set_link(&mut self, up: bool) {
        if self.link_up != up {
            self.link_up = up;
            self.pending_link_event = true;
        }
    }

    fn link_status(&self) -> LinkStatus {
        LinkStatus {
            phy_type: 0x16,
            link_speed: if self.link_up {
                self.cfg.speed.to_aq()
            } else {
                0
            },
            link_info: if self.link_up { cmd::LINK_UP } else { 0 }
                | if self.cfg.partner {
                    cmd::MEDIA_AVAILABLE
                } else {
                    0
                },
            an_info: cmd::AN_COMPLETED | cmd::QUALIFIED_MODULE,
            ext_info: 0,
            loopback: 0,
            max_frame_size: 9728,
            config: cmd::CONFIG_CRC_ENA,
            lse_enable: self.lse,
        }
    }

    /// Post the pending link event, if status events are on and the link
    /// event is not masked.
    fn flush_link_event(&mut self, cx: &mut Ctx) {
        if !self.pending_link_event || !self.lse || self.phy_int_mask & cmd::EVENT_LINK_UPDOWN != 0
        {
            return;
        }
        let d = self
            .link_status()
            .encode(Desc::direct(opc::GET_LINK_STATUS));
        if self.post_event(cx, d, &[]) {
            self.pending_link_event = false;
            // Firmware turns status events off after one; the driver's
            // next get_link_status turns them on again.
            self.lse = false;
        }
    }

    fn post_event(&mut self, cx: &mut Ctx, mut d: Desc, data: &[u8]) -> bool {
        let len = self.get(regs::PF_ARQLEN.offset);
        if len & (1 << 31) == 0 {
            return false;
        }
        let n = len & 0x3FF;
        if n == 0 {
            return false;
        }
        let tail = self.get(regs::PF_ARQT.offset) % n;
        if self.arq_head == tail {
            self.arq_overflows += 1;
            return false;
        }
        let base = (u64::from(self.get(regs::PF_ARQBAH.offset)) << 32)
            | u64::from(self.get(regs::PF_ARQBAL.offset));
        let da = BusAddr(base + u64::from(self.arq_head) * DESC_SIZE as u64);
        let mut raw = [0u8; DESC_SIZE];
        cx.read(da, &mut raw);
        let posted = Desc::decode(&raw);
        let take = data.len().min(usize::from(posted.datalen));
        if take > 0 {
            cx.write(BusAddr(posted.addr()), &data[..take]);
        }
        d.flags = AqFlags(0).with(AqFlags::DD, 1).with(AqFlags::CMP, 1);
        d.datalen = take as u16;
        cx.write(da, &d.encode());
        self.arq_head = (self.arq_head + 1) % n;
        self.events_posted += 1;
        self.icr0 |= 1 | (1 << 30);
        true
    }

    // -------------------------------------------------------------
    // Firmware
    // -------------------------------------------------------------

    fn run_firmware(&mut self, cx: &mut Ctx) {
        let len = self.get(regs::PF_ATQLEN.offset);
        if len & (1 << 31) == 0 {
            return;
        }
        let n = len & 0x3FF;
        if n == 0 {
            return;
        }
        if self.has(Fault::AdminStall) {
            return;
        }
        if self.has(Fault::AdminCritical) {
            self.set(regs::PF_ATQLEN.offset, len | (1 << 30));
            return;
        }
        let base = (u64::from(self.get(regs::PF_ATQBAH.offset)) << 32)
            | u64::from(self.get(regs::PF_ATQBAL.offset));
        let tail = self.get(regs::PF_ATQT.offset) % n;
        while self.asq_ntc != tail {
            if let Some(Fault::FirmwareSlow { n }) = self
                .faults
                .iter()
                .copied()
                .find(|f| matches!(f, Fault::FirmwareSlow { .. }))
            {
                // Swallow the command: its write-back never comes.
                self.faults
                    .retain(|f| !matches!(f, Fault::FirmwareSlow { .. }));
                if n > 1 {
                    self.faults.push(Fault::FirmwareSlow { n: n - 1 });
                }
                return;
            }
            let da = BusAddr(base + u64::from(self.asq_ntc) * DESC_SIZE as u64);
            let mut raw = [0u8; DESC_SIZE];
            cx.read(da, &mut raw);
            let d = Desc::decode(&raw);
            let mut buf = vec![0u8; usize::from(d.datalen)];
            let has_buf = d.flags.is_set(AqFlags::BUF) && d.datalen != 0;
            if has_buf {
                cx.read(BusAddr(d.addr()), &mut buf);
            }
            let (mut w, rc) = self.execute(d, &mut buf);
            if let Some(i) = self
                .faults
                .iter()
                .position(|f| matches!(f, Fault::AdminError { opcode, .. } if *opcode == d.opcode))
                && let Fault::AdminError { rc, .. } = self.faults[i]
            {
                w.retval = u16::from(rc.code());
                w.flags = w.flags.with(AqFlags::ERR, 1);
            } else {
                w.retval = u16::from(rc.code());
                if rc != AqRc::Ok {
                    w.flags = w.flags.with(AqFlags::ERR, 1);
                }
            }
            w.flags = w.flags.with(AqFlags::DD, 1).with(AqFlags::CMP, 1);
            if has_buf {
                let take = buf.len().min(usize::from(d.datalen));
                cx.write(BusAddr(d.addr()), &buf[..take]);
            }
            cx.write(da, &w.encode());
            *self.commands.entry(d.opcode).or_insert(0) += 1;
            self.asq_ntc = (self.asq_ntc + 1) % n;
        }
        self.flush_link_event(cx);
    }

    /// One command: the write-back descriptor and the return code; `buf`
    /// is the indirect buffer, rewritten in place.
    #[allow(clippy::many_single_char_names)]
    fn execute(&mut self, d: Desc, buf: &mut [u8]) -> (Desc, AqRc) {
        let mut w = d;
        match d.opcode {
            libie::opc::GET_VER => (self.cfg.fw.encode(w), AqRc::Ok),
            libie::opc::Q_SHUTDOWN | opc::CLEAR_PXE_MODE => (w, AqRc::Ok),
            libie::opc::REQ_RES => {
                if let Some(i) = self
                    .faults
                    .iter()
                    .position(|f| matches!(f, Fault::NvmBusy { n } if *n > 0))
                {
                    if let Fault::NvmBusy { n } = self.faults[i] {
                        self.faults[i] = Fault::NvmBusy { n: n - 1 };
                    }
                    return (w.with_p32(4, 100), AqRc::Ebusy);
                }
                self.nvm_owned = true;
                (w.with_p32(4, 3000), AqRc::Ok)
            }
            libie::opc::RELEASE_RES => {
                self.nvm_owned = false;
                (w, AqRc::Ok)
            }
            libie::opc::LIST_FUNC_CAPS => {
                let recs = self.capabilities();
                let need = recs.len() * libie::caps::ELEM_SIZE;
                let short =
                    self.has(Fault::CapsEnomem) && buf.len() <= usize::from(cmd::CAPS_BUF_LEN);
                if buf.len() < need || short {
                    self.faults.retain(|f| *f != Fault::CapsEnomem);
                    w.datalen = (need.max(buf.len() + libie::caps::ELEM_SIZE)) as u16;
                    return (w, AqRc::Enomem);
                }
                for (i, r) in recs.iter().enumerate() {
                    buf[i * libie::caps::ELEM_SIZE..(i + 1) * libie::caps::ELEM_SIZE]
                        .copy_from_slice(&r.encode());
                }
                w.datalen = need as u16;
                (w.with_p32(4, recs.len() as u32), AqRc::Ok)
            }
            opc::MAC_ADDRESS_READ => {
                if buf.len() < 24 {
                    return (w, AqRc::Einval);
                }
                buf[0..6].copy_from_slice(&self.cfg.mac);
                buf[12..18].copy_from_slice(&PORT_MAC);
                (
                    w.with_p16(0, cmd::LAN_ADDR_VALID | cmd::PORT_ADDR_VALID),
                    AqRc::Ok,
                )
            }
            opc::GET_SWITCH_CONFIG => {
                buf.fill(0);
                let mut n = 0u16;
                if self.vsi_present && buf.len() >= 32 {
                    let e = SwitchElement {
                        kind: ElementType::Vsi,
                        seid: MAIN_VSI_SEID,
                        uplink_seid: MAC_SEID,
                        downlink_seid: 16,
                        connection_type: 1,
                    };
                    buf[16..32].copy_from_slice(&e.encode());
                    n = 1;
                }
                if buf.len() >= 4 {
                    buf[0..2].copy_from_slice(&n.to_le_bytes());
                    buf[2..4].copy_from_slice(&n.to_le_bytes());
                }
                (w.with_p16(0, 0), AqRc::Ok)
            }
            opc::SET_SWITCH_CONFIG => {
                self.switch_flags = Some(d.p16(0));
                (w, AqRc::Ok)
            }
            opc::GET_VSI_PARAMETERS => {
                if d.p16(0) != MAIN_VSI_SEID || !self.vsi_present {
                    return (w, AqRc::Enoent);
                }
                let b = self.vsi.encode();
                let k = buf.len().min(b.len());
                buf[..k].copy_from_slice(&b[..k]);
                let c = VsiCompletion {
                    seid: MAIN_VSI_SEID,
                    vsi_number: MAIN_VSI_NUMBER,
                    vsi_used: 1,
                    vsi_free: 383,
                };
                (c.encode(w), AqRc::Ok)
            }
            opc::UPDATE_VSI_PARAMETERS => {
                if d.p16(0) != MAIN_VSI_SEID || buf.len() < 128 {
                    return (w, AqRc::Enoent);
                }
                let p = VsiProperties::read(&buf[..]);
                let s = p.valid_sections;
                if s & cmd::VSI_PROP_QUEUE_MAP_VALID != 0 {
                    self.vsi.mapping_flags = p.mapping_flags;
                    self.vsi.queue_mapping = p.queue_mapping;
                    self.vsi.tc_mapping = p.tc_mapping;
                }
                if s & cmd::VSI_PROP_VLAN_VALID != 0 {
                    self.vsi.pvid = p.pvid;
                    self.vsi.port_vlan_flags = p.port_vlan_flags;
                }
                if s & cmd::VSI_PROP_SWITCH_VALID != 0 {
                    self.vsi.switch_id = p.switch_id;
                }
                if s & cmd::VSI_PROP_SCHED_VALID != 0 {
                    self.vsi.up_enable_bits = p.up_enable_bits;
                }
                (w, AqRc::Ok)
            }
            opc::GET_LINK_STATUS => {
                match d.p16(0) {
                    cmd::LSE_ENABLE => {
                        self.lse = true;
                        if self.cfg.partner && !self.link_up && self.link_up_at.is_none() {
                            self.link_up_at = Some(self.now + self.cfg.link_latency);
                        }
                    }
                    cmd::LSE_DISABLE => self.lse = false,
                    _ => {}
                }
                (self.link_status().encode(w), AqRc::Ok)
            }
            opc::SET_PHY_INT_MASK => {
                self.phy_int_mask = d.p16(8);
                (w, AqRc::Ok)
            }
            opc::NVM_READ => {
                let (module, len, off) = (d.p8(1), usize::from(d.p16(2)), d.p32(4) as usize);
                let lock = self.cfg.fw.api_ge(1, 5);
                if module != 0 || (lock && !self.nvm_owned) {
                    return (w, AqRc::Eacces);
                }
                if off % 2 != 0
                    || len % 2 != 0
                    || off / 2 + len / 2 > self.nvm.len()
                    || len > buf.len()
                {
                    return (w, AqRc::Einval);
                }
                for k in 0..len / 2 {
                    let v = self.nvm[off / 2 + k];
                    buf[2 * k..2 * k + 2].copy_from_slice(&v.to_le_bytes());
                }
                (w, AqRc::Ok)
            }
            opc::ADD_MACVLAN => self.add_macvlan(d, buf),
            opc::REMOVE_MACVLAN => self.remove_macvlan(d, buf),
            opc::SET_VSI_PROMISCUOUS_MODES => {
                let p = PromiscModes::decode(&d);
                if p.seid != MAIN_VSI_SEID || !self.vsi_present {
                    return (w, AqRc::Einval);
                }
                // RX_ONLY exists from API 1.5.
                if p.valid & promisc::RX_ONLY != 0 && !self.cfg.fw.api_ge(1, 5) {
                    return (w, AqRc::Einval);
                }
                match p.vlan {
                    Some(v) => {
                        let cur = self.vlan_promisc(v);
                        self.vlan_promisc.insert(v, p.apply(cur));
                    }
                    None => self.promisc = p.apply(self.promisc),
                }
                (w, AqRc::Ok)
            }
            // X722 firmware owns the RSS key and table; XL710 firmware has
            // no such commands (its PF has the registers).
            opc::SET_RSS_KEY | opc::SET_RSS_LUT if self.cfg.mac_type() != MacType::X722 => {
                (w, AqRc::Esrch)
            }
            opc::SET_RSS_KEY => {
                if wrss::rss_vsi(&d) != Some(MAIN_VSI_NUMBER) || buf.len() != HKEY_ARRAY_SIZE {
                    return (w, AqRc::Einval);
                }
                let mut k = [0u8; HKEY_ARRAY_SIZE];
                k.copy_from_slice(buf);
                self.rss_key_aq = Some(k);
                (w, AqRc::Ok)
            }
            opc::SET_RSS_LUT => {
                if wrss::rss_vsi(&d) != Some(MAIN_VSI_NUMBER)
                    || !wrss::lut_is_pf(&d)
                    || buf.len() != RSS_TABLE_SIZE
                {
                    return (w, AqRc::Einval);
                }
                self.rss_lut_aq = Some(buf.to_vec());
                (w, AqRc::Ok)
            }
            // Firmware's Rx-control register access: API 1.5+, not X722
            // (Linux never sends it there).
            opc::RX_CTL_REG_READ | opc::RX_CTL_REG_WRITE
                if self.cfg.mac_type() == MacType::X722 || !self.cfg.fw.api_ge(1, 5) =>
            {
                (w, AqRc::Esrch)
            }
            opc::RX_CTL_REG_READ | opc::RX_CTL_REG_WRITE => {
                let a = wrss::rx_ctl_addr(&d) as usize;
                let rx_ctl = a == regs::PFQF_CTL_0.offset
                    || a == regs::pfqf_hena(0).offset
                    || a == regs::pfqf_hena(1).offset;
                if !rx_ctl {
                    return (w, AqRc::Einval);
                }
                if d.opcode == opc::RX_CTL_REG_WRITE {
                    self.set(a, wrss::rx_ctl_value(&d));
                    (w, AqRc::Ok)
                } else {
                    (w.with_p32(12, self.get(a)), AqRc::Ok)
                }
            }
            _ => (w, AqRc::Esrch),
        }
    }

    /// `add_macvlan`: each element taken into the main VSI's table (a
    /// filter already there is taken again) or refused with
    /// `MM_ERR_NO_RES` when the table is full; multicast without
    /// `USE_SHARED_MAC`, and broadcast (firmware's broadcast is a
    /// promiscuous bit), are refused too.
    fn add_macvlan(&mut self, d: Desc, buf: &mut [u8]) -> (Desc, AqRc) {
        let (n, seid) = wfilter::macvlan_target(&d);
        let n = usize::from(n);
        if seid != Some(MAIN_VSI_SEID) || !self.vsi_present || n == 0 || buf.len() < n * ELEM_SIZE {
            return (d, AqRc::Einval);
        }
        let mut refused = false;
        for k in 0..n {
            let raw: &mut [u8; ELEM_SIZE] = (&mut buf[k * ELEM_SIZE..(k + 1) * ELEM_SIZE])
                .try_into()
                .expect("element");
            let mut e = AddElem::decode(raw);
            let f = e.filter();
            let shared_ok =
                !f.addr.is_multicast() || e.flags & wfilter::MACVLAN_ADD_USE_SHARED_MAC != 0;
            let perfect = e.flags & wfilter::MACVLAN_ADD_PERFECT_MATCH != 0;
            e.match_method = if !perfect || !shared_ok || f.addr.is_broadcast() {
                MM_ERR_NO_RES
            } else if self.filters.contains(&f) {
                1
            } else if self.filters.len() >= self.cfg.filter_capacity {
                MM_ERR_NO_RES
            } else {
                self.filters.push(f);
                1
            };
            refused |= e.match_method == MM_ERR_NO_RES;
            *raw = e.encode();
        }
        (
            self.macvlan_completion(d),
            if refused { AqRc::Enospc } else { AqRc::Ok },
        )
    }

    /// `remove_macvlan`: each element's filter taken out of the table; one
    /// that is not there gets a non-zero `error_code` and the command
    /// `ENOENT`.
    fn remove_macvlan(&mut self, d: Desc, buf: &mut [u8]) -> (Desc, AqRc) {
        let (n, seid) = wfilter::macvlan_target(&d);
        let n = usize::from(n);
        if seid != Some(MAIN_VSI_SEID) || !self.vsi_present || n == 0 || buf.len() < n * ELEM_SIZE {
            return (d, AqRc::Einval);
        }
        let mut missing = false;
        for k in 0..n {
            let raw: &mut [u8; ELEM_SIZE] = (&mut buf[k * ELEM_SIZE..(k + 1) * ELEM_SIZE])
                .try_into()
                .expect("element");
            let mut e = RemoveElem::decode(raw);
            let f = e.filter();
            let at = (e.flags & wfilter::MACVLAN_DEL_PERFECT_MATCH != 0)
                .then(|| self.filters.iter().position(|x| *x == f))
                .flatten();
            e.error_code = if let Some(i) = at {
                self.filters.remove(i);
                0
            } else {
                missing = true;
                AqRc::Enoent.code()
            };
            *raw = e.encode();
        }
        (
            self.macvlan_completion(d),
            if missing { AqRc::Enoent } else { AqRc::Ok },
        )
    }

    fn macvlan_completion(&self, d: Desc) -> Desc {
        let used = self.filters.len();
        MacvlanCompletion {
            perfect_mac_used: used as u16,
            perfect_mac_free: self.cfg.filter_capacity.saturating_sub(used) as u16,
            unicast_hash_free: 0,
            multicast_hash_free: 0,
        }
        .encode(d)
    }

    /// Does the main VSI take a frame for `dst` on VLAN `vid` (0
    /// untagged)? Its filters (an any-VLAN filter, or one on `vid`; any
    /// VLAN under VLAN promiscuous), then its promiscuous bits (the
    /// per-VLAN ones for a tagged frame): broadcast only by its bit,
    /// unmatched unicast by unicast promiscuous, unmatched multicast by
    /// multicast promiscuous; the default VSI takes everything.
    fn accepts(&self, dst: eth::MacAddr, vid: u16, tagged: bool) -> bool {
        let p = self.promisc | if tagged { self.vlan_promisc(vid) } else { 0 };
        if p & promisc::DEFAULT != 0 {
            return true;
        }
        if dst.is_broadcast() {
            return p & promisc::BROADCAST != 0;
        }
        let vlan_any = p & promisc::VLAN != 0;
        let matched = self
            .filters
            .iter()
            .any(|f| f.addr == dst && (f.vlan.is_none() || f.vlan == Some(vid) || vlan_any));
        if matched {
            return true;
        }
        if dst.is_multicast() {
            p & promisc::MULTICAST != 0
        } else {
            p & promisc::UNICAST != 0
        }
    }

    /// The RSS hash of an IPv4 frame whose packet type is enabled in
    /// `PFQF_HENA` (TCP and UDP over addresses and ports, anything else
    /// over the addresses: the Toeplitz hash under the programmed key) and
    /// its lookup-table entry. `None` without RSS or for other frames.
    fn rss(&self, frame: &[u8], l2: usize) -> Option<(u32, u8)> {
        if frame.len() < l2 + 20 || u16::from_be_bytes([frame[l2 - 2], frame[l2 - 1]]) != 0x0800 {
            return None;
        }
        let ip = &frame[l2..];
        let ihl = usize::from(ip[0] & 0xF) * 4;
        let proto = ip[9];
        let ports = (proto == 6 || proto == 17) && ip.len() >= ihl + 4;
        let pt = match proto {
            6 => pctype::NONF_IPV4_TCP,
            17 => pctype::NONF_IPV4_UDP,
            _ => pctype::NONF_IPV4_OTHER,
        };
        if self.hena() & (1 << pt) == 0 {
            return None;
        }
        let key = self.rss_key()?;
        let lut = self.rss_lut()?;
        if lut.is_empty() {
            return None;
        }
        let mut input = ip[12..20].to_vec();
        if ports {
            input.extend_from_slice(&ip[ihl..ihl + 4]);
        }
        let h = eth::rss::toeplitz(&key, &input);
        Some((h, lut[h as usize % lut.len()]))
    }

    fn capabilities(&self) -> Vec<CapElem> {
        let c = &self.cfg;
        let e = |cap, number, logical_id, phys_id| CapElem {
            cap,
            major_ver: 1,
            minor_ver: 0,
            number,
            logical_id,
            phys_id,
        };
        vec![
            e(caps::SWITCH_MODE, 0, 0, 0),
            e(caps::MNG_MODE, 0, 0, 0),
            e(caps::VALID_FUNCTIONS, 1, 0, 0),
            e(caps::VSI, 384, 0, 0),
            e(caps::RSS, RSS_TABLE_SIZE as u32, 7, 0),
            e(caps::RXQS, u32::from(c.queues), 0, u32::from(c.base_queue)),
            e(caps::TXQS, u32::from(c.queues), 0, u32::from(c.base_queue)),
            e(caps::MSIX, u32::from(c.msix), 0, 0),
            e(caps::VF, 0, 0, 0),
            e(caps::FD, 512, 7680, 0),
        ]
    }

    fn msix(&self) -> bool {
        // MSI-X is in use once a queue cause names a vector other than 0.
        (0..usize::from(self.cfg.queues)).any(|q| {
            let c = Qint(self.get(regs::qint_rqctl(q).offset));
            c.is_set(Qint::CAUSE_ENA) && c.get(Qint::MSIX_INDX) != 0
        })
    }
}

impl DwordRegs for I40eModel {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.read_reg(offset)
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        self.write_reg(cx, offset, value);
    }
}

impl Device for I40eModel {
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
        if !self.bus.is_present() {
            return None;
        }
        self.advance(cx);
        self.next_wake()
    }

    /// Vector 0: an enabled `ICR0` cause or queue pair 0's cause.
    fn irq_asserted(&self) -> bool {
        !self.asserted_vectors().is_empty()
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        if !self.bus.is_present() {
            return Vec::new();
        }
        let ena = self.get(regs::PFINT_ICR0_ENA.offset) | 0b11;
        let mut v = Vec::new();
        if self.icr0 & ena & !1 != 0 && self.get(regs::PFINT_DYN_CTL0.offset) & 1 != 0 {
            v.push(0);
        }
        if self.msix() {
            for p in &self.vec_pending {
                let ctl = self.get(regs::pfint_dyn_ctln(usize::from(*p - 1)).offset);
                if ctl & 1 != 0 {
                    v.push(*p);
                }
            }
        }
        v
    }
}

/// The shadow RAM image: version words, the VPD and PCIe alternate
/// module pointers past the end (no modules), the checksum.
#[must_use]
pub fn nvm_image(cfg: &ModelConfig) -> Vec<u16> {
    let n = cfg.sr_words();
    let mut w: Vec<u16> = (0..n)
        .map(|i| (i as u16).wrapping_mul(0x9E37) ^ 0x5A5A)
        .collect();
    w[i40e::nvm::SR_NVM_DEV_STARTER_VERSION as usize] = 0x0815;
    w[i40e::nvm::SR_NVM_EETRACK_LO as usize] = 0x2345;
    w[i40e::nvm::SR_NVM_EETRACK_HI as usize] = 0x8000;
    w[i40e::nvm::SR_BOOT_CONFIG_PTR as usize] = 0x100;
    w[0x100 + i40e::nvm::NVM_OEM_VER_OFF as usize] = 0x0102;
    w[0x100 + i40e::nvm::NVM_OEM_VER_OFF as usize + 1] = 0x0304;
    w[i40e::nvm::SR_VPD_PTR as usize] = 0x7FFF;
    w[i40e::nvm::SR_PCIE_ALT_AUTO_LOAD_PTR as usize] = 0x7FFF;
    let c = i40e::nvm::checksum_of_image(&w);
    w[i40e::nvm::SR_SW_CHECKSUM_WORD as usize] = c;
    w
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_image_checks_out() {
        let w = nvm_image(&ModelConfig::default());
        assert_eq!(
            i40e::nvm::checksum_of_image(&w),
            w[i40e::nvm::SR_SW_CHECKSUM_WORD as usize]
        );
        assert_eq!(w.len(), 2048);
    }

    #[test]
    fn mac_types() {
        assert_eq!(ModelConfig::default().mac_type(), MacType::Xl710);
        assert_eq!(ModelConfig::x722().mac_type(), MacType::X722);
    }
}
