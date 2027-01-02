//! The op mode at work: [`Mvm`] owns a [`Controller`] and its TX queues
//! and brings the device from a firmware file to a link, in the order
//! Linux does (`mvm/fw.c`, `mvm/mac80211.c`, `mvm/sta.c`).
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Mvm::start`] | `iwl_mvm_start_get_nvm()`, `iwl_run_init_mvm_ucode()`, `iwl_mvm_load_rt_fw()`, `iwl_mvm_up()` |
//! | [`Mvm::add_interface`] | `iwl_mvm_mac_add_interface()` |
//! | [`Mvm::scan`], [`Mvm::abort_scan`] | `iwl_mvm_reg_scan_start()`, `iwl_mvm_scan_stop()` |
//! | [`Mvm::join`] | `iwl_mvm_add_chanctx()`, `iwl_mvm_assign_vif_chanctx()`, `iwl_mvm_sta_state_notexist_to_none()`, `iwl_mvm_mac_mgd_prepare_tx()` |
//! | [`Mvm::associate`] | `iwl_mvm_sta_state_auth_to_assoc()`, `iwl_mvm_sta_alloc_queue()` |
//! | [`Mvm::up`] | `iwl_mvm_bss_info_changed_station()` with `BSS_CHANGED_ASSOC` |
//! | [`Mvm::set_key`] | `iwl_mvm_set_sta_key()`, `iwl_mvm_send_sta_igtk()` |
//! | [`Mvm::authorize`] | `iwl_mvm_sta_state_assoc_to_authorized()` |
//! | [`Mvm::power_save`] | `iwl_mvm_power_update_mac()` |
//! | [`Mvm::leave`] | `iwl_mvm_rm_sta()`, `iwl_mvm_unassign_vif_chanctx()`, `iwl_mvm_remove_chanctx()` |
//! | [`Mvm::poll`] | `iwl_mvm_rx_common()` and the handlers of `iwl_mvm_rx_handlers[]` |
//!
//! There is one interface, a station, with one link: every context has
//! id 0. Frames the access point sends in a block-ack session are handed
//! up as they come ([`reorder`](super::reorder) puts them in order).
//!
//! [`Mvm::poll`], [`Mvm::send`], [`Mvm::send_management`] and
//! [`Mvm::block`] never wait. What the firmware has to be told because of
//! something heard in `poll` is queued there and not waited for, as Linux
//! does for the rate table (`CMD_ASYNC`).

// The one-letter names are the same everywhere: `b` bytes, `c` a command,
// `i` [`Inner`], `l` the link, `n` a length, `q` a queue, `t` the terms.
#![allow(clippy::many_single_char_names)]

use core::time::Duration;

use hw::{Barrier, Bound, DmaBuffer, Fence, Hal, Instant, Mmio, Segment, wait};

use super::cmd::{
    self, ACTION_ADD, ACTION_MODIFY, ACTION_REMOVE, Access, AddSta, Ba, BeaconTime, Fifo,
    MacContext, MacPower, Mcc, MissedBeacons, StaKey, StaKind, TimeEvent, id, op, word,
};
use super::nvm::{self, CHANNELS, ChannelFlags, Chunk, Nvm};
use super::phy_db::PhyDb;
use super::rate::{self, Coex, LinkQuality, Peer, Scaler};
use super::rx::{self, Beacon, BtNotice, Flaw, Frame, Phy};
use super::scan::{self, Complete, Probe};
use super::tx::{self, Front, Link, TxKey, access_category};
use crate::ctrl::{Controller, Inbound, IrqAction, State};
use crate::error::{Error, Fault, Invalid, Unsupported, Wait};
use crate::family::Family;
use crate::irq::Irq;
use crate::queue::txq::{TxError, TxQueue};
use crate::wire::cmd::{CmdId, group};
use crate::wire::tlv::{FwFile, FwInfo, UcodeType};
use crate::wire::txq::{SCD_CFG_ENABLE_QUEUE, ScdTxqCfg};

type Result<T> = core::result::Result<T, Error>;

/// How often a wait looks.
const POLL: Duration = Duration::from_micros(100);
/// `MVM_UCODE_CALIB_TIMEOUT`.
const CALIBRATION: Bound = Bound::new(Duration::from_secs(2), POLL);
/// `iwl_trans_wait_tx_queues_empty()`: `IWL_FLUSH_WAIT_MS`.
const FLUSH: Bound = Bound::new(Duration::from_secs(2), POLL);

/// `IWL_MVM_DQA_AUX_QUEUE`: the scan's own queue.
pub const AUX_QUEUE: u16 = 1;
/// `IWL_MVM_DQA_MIN_MGMT_QUEUE`.
pub const MANAGEMENT_QUEUE: u16 = 5;
/// The hardware queue of traffic id `tid`: `IWL_MVM_DQA_BSS_CLIENT_QUEUE`
/// for best effort, else one of the data queues
/// (`IWL_MVM_DQA_MIN_DATA_QUEUE` and after).
#[must_use]
pub const fn data_queue(tid: u8) -> u16 {
    match tid & 7 {
        0 => 4,
        t => 9 + t as u16,
    }
}

/// The access point's station, and the scan's.
const STA_LINK: u8 = 0;
const STA_AUX: u8 = 1;
/// `IWL_MVM_TX_FIFO_MCAST`, `IWL_MVM_TX_FIFO_VO`.
const FIFO_MCAST: u8 = 5;
const FIFO_VO: u8 = 3;
/// `IWL_MVM_TE_SESSION_PROTECTION_MAX_TIME_MS`, `_MIN_TIME_MS`, and the
/// longest delay before it begins, in TU.
const SESSION: u32 = 600;
const SESSION_LEFT: u32 = 400;
const SESSION_DELAY: u32 = 500;
/// A TU.
const TU: Duration = Duration::from_micros(1024);
/// `listen_interval` of `ieee80211_hw.conf`.
const LISTEN_INTERVAL: u16 = 10;

/// How far the start came.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// The initialization firmware runs.
    InitAlive,
    /// The device's memory is read.
    NvmRead,
    /// The radio is calibrated; so many results are kept.
    Calibrated(usize),
    /// The runtime firmware runs.
    Alive,
    /// It is set up, the scan included.
    Ready,
}

/// What [`Mvm`] tells of.
#[derive(Debug)]
pub enum News<'a> {
    /// The start came this far.
    Step(Step),
    /// A frame came.
    Frame(Frame<'a>),
    /// A frame came that is of no use.
    Dropped(Flaw),
    /// The frame sent at place `index` of `queue` is done: its memory is
    /// the caller's again.
    Sent {
        /// The hardware queue.
        queue: u16,
        /// The place in it.
        index: u8,
        /// It was acknowledged.
        good: bool,
    },
    /// A scan ended.
    Scanned {
        /// Its id.
        uid: u32,
        /// Before it was through.
        aborted: bool,
    },
    /// Beacons are missing.
    Missed(MissedBeacons),
    /// The access point was not heard at all since we are associated
    /// (`iwl_mvm_te_check_disconnect()`).
    Silent,
    /// The firmware changed country: [`Mvm::channels`] may differ.
    Country([u8; 2]),
    /// The firmware refused a command (`REPLY_ERROR`).
    Refused {
        /// Its opcode.
        opcode: u8,
        /// `error_type`.
        error: u32,
    },
    /// The chip got too hot and stopped (`CT_KILL_NOTIFICATION`), C.
    TooHot(u16),
}

/// The firmware's words for what it has (`enum iwl_ucode_tlv_api`,
/// `enum iwl_ucode_tlv_capa`), where the commands differ by it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Caps {
    lar: bool,
    sta_type: bool,
    quota_low_latency: bool,
    filter_v4: bool,
    ss_params: bool,
    mic_keys: bool,
    fifo_offload: bool,
    mplut: bool,
    power_insertion: bool,
    thresholds: bool,
    ctdp: bool,
    scan_channels: usize,
    ebs: bool,
}

impl Caps {
    /// Read them, refusing firmware whose commands look different from
    /// what this op mode writes.
    ///
    /// # Errors
    ///
    /// [`Unsupported::Layout`] names the first bit that is missing or too
    /// many.
    pub fn of(f: &FwInfo) -> core::result::Result<Self, Unsupported> {
        // IWL_UCODE_TLV_API_WIFI_MCC_UPDATE, _ADAPTIVE_DWELL
        const API_NEEDED: [u32; 2] = [9, 32];
        // _ADAPTIVE_DWELL_V2, _REDUCED_SCAN_CONFIG, _ADWELL_HB_DEF_N_AP,
        // _SCAN_EXT_CHAN_VER
        const API_UNKNOWN: [u32; 4] = [42, 56, 57, 58];
        // IWL_UCODE_TLV_CAPA_UMAC_SCAN, _DQA_SUPPORT
        const CAPA_NEEDED: [u32; 2] = [2, 12];
        // _BINDING_CDB_SUPPORT, _CDB_SUPPORT, _MCC_UPDATE_11AX_SUPPORT,
        // _SESSION_PROT_CMD, _SET_LTR_GEN2
        const CAPA_UNKNOWN: [u32; 5] = [39, 40, 89, 54, 50];
        /// `IWL_UCODE_TLV_FLAGS_EBS_SUPPORT`
        const EBS_SUPPORT: u32 = 1 << 25;
        for bit in API_NEEDED {
            if !f.has_api(bit) {
                return Err(Unsupported::Layout { api: true, bit });
            }
        }
        for bit in API_UNKNOWN {
            if f.has_api(bit) {
                return Err(Unsupported::Layout { api: true, bit });
            }
        }
        for bit in CAPA_NEEDED {
            if !f.has_capa(bit) {
                return Err(Unsupported::Layout { api: false, bit });
            }
        }
        for bit in CAPA_UNKNOWN {
            if f.has_capa(bit) {
                return Err(Unsupported::Layout { api: false, bit });
            }
        }
        Ok(Self {
            lar: f.has_capa(1),
            sta_type: f.has_api(30),
            quota_low_latency: f.has_api(38),
            filter_v4: f.has_api(47),
            ss_params: f.has_api(18),
            mic_keys: f.has_api(29),
            fifo_offload: f.has_api(68),
            mplut: f.has_capa(67),
            power_insertion: f.has_capa(8),
            thresholds: f.has_capa(75),
            ctdp: f.has_capa(76),
            // IWL_DEFAULT_SCAN_CHANNELS
            scan_channels: f.n_scan_channels.unwrap_or(40).min(64) as usize,
            ebs: f.flags & EBS_SUPPORT != 0,
        })
    }
}

/// An access point to join, as its beacons describe it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Join {
    /// Its address.
    pub bssid: [u8; 6],
    /// Its channel (20 MHz).
    pub channel: u8,
    /// Its beacon interval, TU.
    pub interval: u16,
    /// Its basic rates, as [`rate::legacy_mask`] gives them.
    pub basic: u16,
    /// All its legacy rates.
    pub legacy: u16,
}

/// What an access point can of HT (its capabilities element).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ht {
    /// The rates it receives, a byte a stream.
    pub mcs: [u8; 2],
    /// It receives the short guard interval on 20 MHz.
    pub sgi: bool,
    /// It receives LDPC.
    pub ldpc: bool,
    /// It receives STBC.
    pub stbc: bool,
    /// `ampdu_factor`.
    pub factor: u8,
    /// `ampdu_density`.
    pub density: u8,
}

/// The terms of an association.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Associate {
    /// Our number there.
    pub aid: u16,
    /// Its legacy rates.
    pub legacy: u16,
    /// It knows access categories.
    pub qos: bool,
    /// What it can of HT.
    pub ht: Option<Ht>,
    /// Frames need protection for 802.11b stations.
    pub cts_protection: bool,
    /// Frames need protection for stations without HT.
    pub ht_protection: bool,
    /// Short preambles are allowed.
    pub short_preamble: bool,
    /// Short slots are used.
    pub short_slot: bool,
    /// The traffic ids to open queues for, a bit each.
    pub tids: u8,
}

/// What a key is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KeyUse {
    /// Frames between the two of us.
    Pairwise,
    /// The access point's frames to all.
    Group,
    /// The sum of its management frames to all (BIP).
    Management,
}

/// A CCMP or BIP key.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Key {
    /// What for.
    pub usage: KeyUse,
    /// Its id.
    pub id: u8,
    /// It.
    pub key: [u8; 16],
    /// The last packet number the access point used with it.
    pub pn: u64,
    /// Management frames are protected on this link.
    pub mfp: bool,
}

impl core::fmt::Debug for Key {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Key")
            .field("usage", &self.usage)
            .field("id", &self.id)
            .finish_non_exhaustive()
    }
}

/// An Ethernet frame to send over the link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet {
    /// To whom.
    pub to: [u8; 6],
    /// From whom.
    pub from: [u8; 6],
    /// Its type.
    pub ethertype: [u8; 2],
    /// What follows the type. It stays the caller's to leave alone until
    /// [`News::Sent`].
    pub body: Segment,
    /// The traffic id.
    pub tid: u8,
    /// It is part of the key exchange (`IEEE80211_TX_CTRL_PORT_CTRL_PROTO`).
    pub port: bool,
}

/// What the firmware has to be told, one bit each.
mod todo {
    /// The rate table.
    pub(super) const RATES: u8 = 1 << 0;
    /// The interface's context: the access point's time is known.
    pub(super) const CONTEXT: u8 = 1 << 1;
    /// The protected time is not needed any longer.
    pub(super) const SESSION: u8 = 1 << 2;
    /// The smart FIFO may save power.
    pub(super) const FIFO: u8 = 1 << 3;
    /// Beacons need not wake the host.
    pub(super) const FILTER: u8 = 1 << 4;
    /// Power saving.
    pub(super) const POWER: u8 = 1 << 5;
    /// The access point names another country.
    pub(super) const COUNTRY: u8 = 1 << 6;
    /// What a first beacon changes.
    pub(super) const BEACON: u8 = CONTEXT | SESSION | FIFO | FILTER | POWER;
}

/// A protected time (`struct iwl_mvm_time_event_data`).
#[derive(Debug, Clone, Copy)]
struct Session {
    uid: u32,
    /// When it ends, once it has begun.
    end: Option<Instant>,
}

/// The link to one access point.
#[derive(Debug)]
struct Ap {
    bssid: [u8; 6],
    channel: u8,
    interval: u16,
    basic: u16,
    legacy: u16,
    time: Option<(BeaconTime, u8)>,
    terms: Option<Associate>,
    associated: bool,
    authorized: bool,
    filtered: bool,
    session: Option<Session>,
    scaler: Scaler,
    signal: [Option<i8>; 2],
    /// The speed of its beacons, 100 kbit/s.
    beacons: u32,
    key: Option<TxKey>,
    /// Hardware key slots in use: id, for the group.
    keys: [Option<(u8, bool)>; 5],
    /// Management group keys in use, ids 4 and 5.
    igtk: [bool; 2],
    sn: [u16; 8],
    /// `tfd_queue_msk`.
    queues: u32,
    /// The last sequence control by TID, 8 for none
    /// (`ieee80211_rx_h_check_dup()`).
    last: [Option<u16>; 9],
}

#[derive(Debug)]
struct Queues<M, D> {
    aux: Option<TxQueue<M, D>>,
    management: Option<TxQueue<M, D>>,
    data: [Option<TxQueue<M, D>>; 8],
}

impl<M: Mmio, D: DmaBuffer> Queues<M, D> {
    fn all(&mut self) -> impl Iterator<Item = &mut TxQueue<M, D>> {
        self.aux
            .iter_mut()
            .chain(self.management.iter_mut())
            .chain(self.data.iter_mut().flatten())
    }
    fn by_id(&mut self, qid: u16) -> Option<&mut TxQueue<M, D>> {
        self.all().find(|q| q.qid() == Some(qid))
    }
}

/// Everything the handler of incoming packets needs.
#[derive(Debug)]
struct Inner<M, D> {
    queues: Queues<M, D>,
    phy_db: PhyDb<D>,
    caps: Caps,
    nvm: Nvm,
    mac: [u8; 6],
    antennas: (u8, u8),
    /// What the country allows, by [`CHANNELS`].
    allowed: Option<[ChannelFlags; CHANNELS.len()]>,
    country: [u8; 2],
    /// The firmware's last hint of a country.
    hint: [u8; 3],
    initialized: bool,
    refused: bool,
    phy: Phy,
    bt: BtNotice,
    access: [Access; 4],
    link: Option<Ap>,
    /// An antenna for frames outside the table (`mgmt_last_antenna_idx`).
    antenna: u8,
    scanning: Option<u32>,
    last_ebs: bool,
    save: bool,
    /// Every beacon is wanted.
    every: bool,
    todo: u8,
    room: [u8; 4096],
}

/// The op mode of an 8000-family device, and the transport under it.
pub struct Mvm<M, D> {
    /// The transport.
    pub ctrl: Controller<M, D>,
    inner: Inner<M, D>,
    scan_mem: D,
    scan_for: Option<bool>,
    interface: bool,
    answer: [u8; 2064],
}

/// `ieee80211_wmm_default()`: the parameters before the access point
/// names its own.
const ACCESS: [Access; 4] = [
    // Background, best effort, video, voice.
    Access {
        cw_min: 15,
        cw_max: 1023,
        aifsn: 7,
        txop: 0,
    },
    Access {
        cw_min: 15,
        cw_max: 1023,
        aifsn: 3,
        txop: 0,
    },
    Access {
        cw_min: 7,
        cw_max: 15,
        aifsn: 2,
        txop: 94,
    },
    Access {
        cw_min: 3,
        cw_max: 7,
        aifsn: 2,
        txop: 47,
    },
];

impl<M: Mmio, D: DmaBuffer> Inner<M, D> {
    fn coex(&self) -> Coex {
        let low = self.link.as_ref().is_some_and(|l| l.channel <= 14);
        self.bt.coex(low)
    }

    /// `iwl_mvm_mac_ctxt_cmd_sta()`.
    fn context(&self) -> MacContext {
        let l = self.link.as_ref();
        let t = l.and_then(|l| l.terms);
        let basic = l.map_or(0, |l| l.basic);
        let time = l
            .filter(|l| l.associated)
            .and_then(|l| l.time)
            .map(|(t, _)| t);
        MacContext {
            mac: self.mac,
            // No access point: everybody (`eth_broadcast_addr()`).
            bssid: l.map_or([0xff; 6], |l| l.bssid),
            cck: (basic & 0xf) as u8,
            ofdm: (basic >> 4) as u8,
            cts_protection: t.is_some_and(|t| t.cts_protection),
            ht_protection: t.is_some_and(|t| t.ht_protection),
            short_preamble: t.is_some_and(|t| t.short_preamble),
            short_slot: t.is_some_and(|t| t.short_slot),
            qos: t.is_some_and(|t| t.qos),
            ht: t.is_some_and(|t| t.ht.is_some()),
            access: self.access,
            time,
            interval: l.map_or(0, |l| l.interval),
            dtim: l.and_then(|l| l.time).map_or(0, |(_, p)| p),
            listen: LISTEN_INTERVAL,
            aid: t.map_or(0, |t| t.aid),
        }
    }

    /// `iwl_mvm_power_build_cmd()`.
    fn power(&self) -> MacPower {
        let l = self.link.as_ref().filter(|l| l.associated);
        let (interval, dtim) = l.map_or((0, 0), |l| (l.interval, l.time.map_or(0, |(_, p)| p)));
        MacPower {
            device: self.save,
            // Only once the period of its group frames is known
            // (ieee80211_recalc_ps()).
            sleep: self.save && dtim != 0,
            interval,
            dtim,
            // beacon_rate->bitrate
            slow_beacons: l.is_some_and(|l| matches!(l.beacons, 10 | 60)),
        }
    }

    fn fifo(&self) -> Fifo {
        match self.link.as_ref() {
            Some(l) if l.associated && l.time.is_some() => Fifo::FullOn {
                streams: match l.terms.and_then(|t| t.ht) {
                    Some(h) if h.mcs[1] != 0 => 2,
                    Some(_) => 1,
                    None => 0,
                },
            },
            _ => Fifo::Off,
        }
    }

    /// The rate scaling's view of the access point.
    fn peer(&self, l: &Ap) -> Peer {
        let ht = l.terms.and_then(|t| t.ht).unwrap_or_default();
        Peer {
            high_band: l.channel > 14,
            legacy: l.legacy,
            mcs: ht.mcs,
            sgi: ht.sgi,
            ldpc: ht.ldpc,
            stbc: ht.stbc,
            antennas: self.antennas.0,
            ss_params: self.caps.ss_params,
        }
    }

    /// `rs_drv_rate_init()` with the antenna the access point was heard
    /// best on (`rs_get_initial_rate()`).
    fn rates(&mut self) {
        let coex = self.coex();
        let Some(l) = &self.link else { return };
        let best = match l.signal {
            [Some(a), Some(b)] if b > a => Some(rate::ANT_B),
            [Some(_), _] => Some(rate::ANT_A),
            [None, Some(_)] => Some(rate::ANT_B),
            _ => None,
        };
        let s = Scaler::new(self.peer(l), best, coex);
        if let Some(l) = &mut self.link {
            l.scaler = s;
        }
    }

    /// The other antenna for what is sent outside the table
    /// (`iwl_mvm_toggle_tx_ant()`, `iwl_mvm_next_antenna()`).
    fn toggle(&mut self) {
        let other = self.antenna ^ 3;
        if other & self.antennas.0 != 0 {
            self.antenna = other;
        }
    }

    /// The rate of frames outside the table: the lowest basic one
    /// (`iwl_mvm_mac_ctxt_get_lowest_rate()`) on
    /// `iwl_mvm_get_tx_ant()`'s antenna.
    fn slow_rate(&self, l: &Ap) -> u32 {
        let low = l.channel <= 14;
        let basic = if low { l.basic } else { l.basic & 0xff0 };
        let index = match basic.trailing_zeros() {
            16 if low => 0,
            16 => rate::FIRST_OFDM,
            i => i as u8,
        };
        let ant = if self.coex().antennas == rate::ANT_A && self.antennas.0 & rate::ANT_A != 0 {
            rate::ANT_A
        } else {
            self.antenna
        };
        rate::legacy(index, ant)
    }

    fn tx_link(&self, l: &Ap) -> Link {
        Link {
            mac: self.mac,
            bssid: l.bssid,
            sta: STA_LINK,
            low_band: l.channel <= 14,
            mplut: self.caps.mplut,
            qos: l.terms.is_some_and(|t| t.qos),
            table: l.authorized,
            rate: self.slow_rate(l),
            power_insertion: self.caps.power_insertion,
        }
    }

    /// `iwl_mvm_update_mcc()`'s answer: the country and its channels.
    fn regulate(&mut self, b: &[u8], out: &mut impl FnMut(News<'_>)) {
        // enum iwl_mcc_update_status: the new or current profile, or "same".
        let Some(m) = Mcc::decode(b) else { return };
        let mut list = [ChannelFlags::default(); CHANNELS.len()];
        let n = (m.channels as usize).min(list.len());
        for (i, c) in list.iter_mut().enumerate().take(n) {
            let Some(f) = nvm::mcc_flags(b, i) else {
                return;
            };
            *c = f;
        }
        let new = self.country != m.alpha2;
        self.allowed = Some(list);
        self.country = m.alpha2;
        if new {
            out(News::Country(m.alpha2));
        }
    }

    /// A frame is done (`iwl_mvm_rx_tx_cmd_single()`).
    fn sent<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        queue: u16,
        n: usize,
        out: &mut impl FnMut(News<'_>),
    ) {
        let Some(r) = self.room.get(..n).and_then(tx::Response::decode) else {
            return;
        };
        let Some(q) = self.queues.by_id(queue) else {
            return;
        };
        let size = q.size();
        let Some((first, count)) = q.reclaim(hal, r.ssn) else {
            return;
        };
        for k in 0..count {
            // "mark all the frames but the first one as acked, since they
            // were acknowledged before".
            out(News::Sent {
                queue,
                index: ((first + k) % size) as u8,
                good: k != 0 || r.good(),
            });
        }
        if count == 0 {
            return;
        }
        if queue == MANAGEMENT_QUEUE {
            if r.status != 1 {
                self.toggle();
            }
            return;
        }
        let coex = self.coex();
        if let Some(l) = self.link.as_mut().filter(|l| l.authorized) {
            let s = rate::Sent {
                good: r.good(),
                retries: r.retries,
                color: r.color,
                rate: r.rate,
            };
            if l.scaler.sent(hal.now(), s, coex) {
                self.todo |= todo::RATES;
            }
        }
    }

    /// A frame came (`iwl_mvm_rx_rx_mpdu()`).
    fn frame(&mut self, n: usize, out: &mut impl FnMut(News<'_>)) {
        const RETRY: u16 = 0x0800;
        const GROUP_ADDRESSED: u8 = 1;
        let Some(b) = self.room.get_mut(..n) else {
            return;
        };
        let f = match rx::open(b, self.phy) {
            Ok(f) => f,
            Err(e) => return out(News::Dropped(e)),
        };
        let b = f.bytes;
        let fc = u16::from_le_bytes([b[0], b[1]]);
        let group = b[4] & GROUP_ADDRESSED != 0;
        if let Some(l) = self.link.as_mut()
            && b.get(10..16) == Some(&l.bssid[..])
        {
            l.signal = f.phy.signal;
            if let Some(t) = Beacon::of(b, &l.bssid) {
                l.beacons = rate::speed(f.phy.rate);
                let first = l.time.is_none();
                l.time = Some((
                    BeaconTime {
                        tsf: t.tsf,
                        device: f.phy.device,
                        dtim_count: t.dtim_count,
                    },
                    t.dtim_period,
                ));
                if first && l.associated {
                    l.filtered = !self.every;
                    self.todo |= todo::BEACON;
                }
            }
            // "Don't even try to decrypt a MCAST frame that was received
            // before the managed vif is authorized".
            if group && f.cipher.is_some() && !l.authorized {
                return out(News::Dropped(Flaw::NoKey));
            }
            // ieee80211_rx_h_check_dup()
            if !group && f.header >= 24 {
                let tid = if fc & 0x8c == 0x88 {
                    usize::from(b[f.header - if fc & 0x8000 != 0 { 6 } else { 2 }] & 7)
                } else {
                    8
                };
                let sc = u16::from_le_bytes([b[22], b[23]]);
                if fc & RETRY != 0 && l.last[tid] == Some(sc) {
                    return;
                }
                l.last[tid] = Some(sc);
            }
        }
        out(News::Frame(f));
    }

    /// A packet came (`iwl_mvm_rx_common()`).
    fn hear<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        ib: Inbound<'_, D>,
        out: &mut impl FnMut(News<'_>),
    ) {
        use crate::wire::cmd::op::{REPLY_RX_MPDU_CMD, TX_CMD};
        let (p, asked) = match ib {
            Inbound::Response { packet, .. } => (packet, true),
            Inbound::Notification(p) => (p, false),
        };
        let n = p.copy_payload(&mut self.room);
        let b = self.room.get(..n).unwrap_or(&[]);
        if p.hdr.group == group::PHY_OPS {
            if p.hdr.opcode == id::CT_KILL_NOTIFICATION
                && let Some(t) = cmd::half(b, 0)
            {
                out(News::TooHot(t));
            }
            return;
        }
        match p.hdr.opcode {
            TX_CMD if !asked => self.sent(hal, u16::from(p.hdr.seq.queue()), n, out),
            op::REPLY_RX_PHY_CMD => {
                if let Some(p) = Phy::decode(b) {
                    self.phy = p;
                }
            }
            REPLY_RX_MPDU_CMD => self.frame(n, out),
            op::INIT_COMPLETE_NOTIF => self.initialized = true,
            op::CALIB_RES_NOTIF_PHY_DB => {
                self.refused |= self.phy_db.set(b).is_err();
            }
            op::SCAN_COMPLETE_UMAC => {
                if let Some(c) = Complete::decode(b) {
                    // "last_ebs_successful"
                    self.last_ebs = !c.ebs_failed;
                    if self.scanning.take_if(|u| *u == c.uid).is_some() {
                        out(News::Scanned {
                            uid: c.uid,
                            aborted: c.aborted,
                        });
                    }
                }
            }
            op::TIME_EVENT_NOTIFICATION => {
                if let Some(t) = TimeEvent::decode(b) {
                    self.session(hal.now(), t, out);
                }
            }
            op::MISSED_BEACONS_NOTIFICATION => {
                if let Some(m) = MissedBeacons::decode(b) {
                    out(News::Missed(m));
                }
            }
            op::BT_PROFILE_NOTIFICATION => {
                if let Some(t) = BtNotice::decode(b) {
                    self.bt = t;
                }
            }
            op::MCC_CHUB_UPDATE_CMD => {
                // struct iwl_mcc_chub_notif: mcc, source_id.
                if let [lo, hi, source, ..] = b
                    && self.allowed.is_some()
                {
                    self.hint = [*hi, *lo, *source];
                    self.todo |= todo::COUNTRY;
                }
            }
            op::MCC_UPDATE_CMD if asked => {
                let mut a = [0u8; Mcc::CHANNELS + 4 * CHANNELS.len()];
                let k = n.min(a.len());
                a[..k].copy_from_slice(&b[..k]);
                self.regulate(&a[..k], out);
            }
            op::REPLY_ERROR => {
                if let (Some(error), Some(c)) = (word(b, 0), b.get(4)) {
                    out(News::Refused { opcode: *c, error });
                }
            }
            _ => {}
        }
    }

    /// `iwl_mvm_te_handle_notif()`.
    fn session(&mut self, now: Instant, t: TimeEvent, out: &mut impl FnMut(News<'_>)) {
        const HOST_EVENT_START: u32 = 1 << 0;
        let Some(l) = &mut self.link else { return };
        let Some(s) = l.session.as_mut().filter(|s| s.uid == t.unique_id) else {
            return;
        };
        if t.action & HOST_EVENT_START != 0 && t.status != 0 {
            s.end = Some(now + TU * SESSION);
            return;
        }
        // It ended, or it could not begin.
        l.session = None;
        if l.associated && l.time.is_none() {
            out(News::Silent);
        }
    }
}

impl<M: Mmio, D: DmaBuffer> Mvm<M, D> {
    /// Bytes of DMA memory the scan request needs.
    pub const SCAN_BYTES: usize = scan::REQUEST;
    /// Bytes of DMA memory for the calibration results.
    pub const PHY_DB_BYTES: usize = PhyDb::<D>::BYTES;

    /// The op mode over `ctrl`, with memory for the calibration results
    /// and the scan request. The queues follow with
    /// [`give`](Self::give).
    ///
    /// # Errors
    ///
    /// [`Invalid::BufferTooSmall`].
    pub fn new(ctrl: Controller<M, D>, phy_db: D, scan_mem: D) -> Result<Self> {
        for (need, have) in [
            (Self::PHY_DB_BYTES, phy_db.len()),
            (Self::SCAN_BYTES, scan_mem.len()),
        ] {
            if have < need {
                return Err(Invalid::BufferTooSmall { need, have }.into());
            }
        }
        Ok(Self {
            ctrl,
            inner: Inner {
                queues: Queues {
                    aux: None,
                    management: None,
                    data: [const { None }; 8],
                },
                phy_db: PhyDb::new(phy_db),
                caps: Caps::default(),
                nvm: Nvm::new(),
                mac: [0; 6],
                antennas: (0, 0),
                allowed: None,
                country: *b"00",
                hint: [0; 3],
                initialized: false,
                refused: false,
                phy: Phy::default(),
                bt: BtNotice::default(),
                access: ACCESS,
                link: None,
                antenna: rate::ANT_A,
                scanning: None,
                last_ebs: true,
                save: false,
                every: false,
                todo: 0,
                room: [0; 4096],
            },
            scan_mem,
            scan_for: None,
            interface: false,
            answer: [0; 2064],
        })
    }

    /// Hand over the TX queue for hardware queue `qid`: [`AUX_QUEUE`],
    /// [`MANAGEMENT_QUEUE`] or a [`data_queue`]. Its byte-count table is
    /// that queue's slice ([`scd_bc_offset`](crate::queue::txq::scd_bc_offset)).
    ///
    /// # Errors
    ///
    /// [`Invalid::TxQueue`] for another number.
    pub fn give(&mut self, qid: u16, q: TxQueue<M, D>) -> Result<()> {
        let place = match qid {
            AUX_QUEUE => &mut self.inner.queues.aux,
            MANAGEMENT_QUEUE => &mut self.inner.queues.management,
            _ => (0..8)
                .find(|t| data_queue(*t) == qid)
                .and_then(|t| self.inner.queues.data.get_mut(usize::from(t)))
                .ok_or(Invalid::TxQueue(qid))?,
        };
        *place = Some(q);
        Ok(())
    }

    /// Our address, once the device's memory is read.
    #[must_use]
    pub const fn mac(&self) -> [u8; 6] {
        self.inner.mac
    }
    /// What the device's memory says.
    #[must_use]
    pub const fn nvm(&self) -> &Nvm {
        &self.inner.nvm
    }
    /// The antennas to send and receive with, a bit each.
    #[must_use]
    pub const fn antennas(&self) -> (u8, u8) {
        self.inner.antennas
    }
    /// The country the firmware goes by, `00` for none.
    #[must_use]
    pub const fn country(&self) -> [u8; 2] {
        self.inner.country
    }
    /// The running scan.
    #[must_use]
    pub const fn scanning(&self) -> Option<u32> {
        self.inner.scanning
    }
    /// The rate the next frame is sent at, 100 kbit/s.
    #[must_use]
    pub fn speed(&self) -> Option<u32> {
        let l = self.inner.link.as_ref()?;
        Some(l.scaler.speed())
    }
    /// What Bluetooth does next to us.
    #[must_use]
    pub const fn bluetooth(&self) -> BtNotice {
        self.inner.bt
    }
    /// An access point is joined; its address.
    #[must_use]
    pub fn joined(&self) -> Option<[u8; 6]> {
        self.inner.link.as_ref().map(|l| l.bssid)
    }
    /// Frames sent and not yet answered.
    #[must_use]
    pub fn in_flight(&self) -> u32 {
        let q = &self.inner.queues;
        q.management
            .iter()
            .chain(q.data.iter().flatten())
            .map(TxQueue::in_flight)
            .sum()
    }

    /// The channels that may be used (`iwl_parse_nvm_mcc_info()`, or the
    /// device's own list where the firmware does not follow the country).
    pub fn channels(&self) -> impl Iterator<Item = (u8, ChannelFlags)> + '_ {
        let n = &self.inner.nvm;
        let own = n.channels();
        let list = self.inner.allowed.as_ref();
        let country = list
            .into_iter()
            .flat_map(|l| CHANNELS.into_iter().zip(l.iter().copied()))
            .filter(|(c, f)| f.valid() && if *c <= 14 { n.band_2() } else { n.band_5() });
        own.filter(move |_| list.is_none()).chain(country)
    }

    /// A command and its answer, which is left in `self.answer`.
    async fn ask<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        id: CmdId,
        payload: &[u8],
        extra: &[Segment],
        out: &mut impl FnMut(News<'_>),
    ) -> Result<usize> {
        let Self {
            ctrl,
            inner,
            answer,
            ..
        } = self;
        let r = ctrl
            .send_cmd_with(hal, id, payload, extra, answer, |ib| {
                inner.hear(hal, ib, out);
            })
            .await?;
        // REPLY_ERROR takes the answer's place for a command the firmware
        // does not take.
        if r.hdr.opcode == op::REPLY_ERROR {
            return Err(Fault::Refused { opcode: id.opcode }.into());
        }
        Ok(r.len)
    }

    /// A command whose answer says nothing.
    async fn tell<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        opcode: u8,
        payload: &[u8],
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        self.ask(hal, CmdId::legacy(opcode), payload, &[], out)
            .await
            .map(|_| ())
    }

    /// A command whose answer is a status that has to be `good`
    /// (`iwl_mvm_send_cmd_pdu_status()`).
    async fn expect<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        opcode: u8,
        payload: &[u8],
        good: u32,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let n = self
            .ask(hal, CmdId::legacy(opcode), payload, &[], out)
            .await?;
        let status = self.answer.get(..n).and_then(|a| word(a, 0));
        match status {
            Some(s) if s & AddSta::STATUS == good => Ok(()),
            s => Err(Fault::Status {
                opcode,
                status: s.unwrap_or(cmd::INVALID),
            }
            .into()),
        }
    }

    // -----------------------------------------------------------------
    // Start
    // -----------------------------------------------------------------

    /// Bytes of DMA memory [`start`](Self::start) needs for `fw`.
    #[must_use]
    pub fn firmware_bytes(&self, fw: &FwFile<'_>) -> Option<usize> {
        let a = self.ctrl.fw_dram_bytes(fw, UcodeType::Init)?;
        let b = self.ctrl.fw_dram_bytes(fw, UcodeType::Regular)?;
        Some(a.max(b))
    }

    /// Bring the device up: run the initialization firmware, read the
    /// device's memory, let the radio calibrate itself, then run and set
    /// up the runtime firmware. `dram` stays the firmware's until
    /// [`stop`](Self::stop). Also starts again after a failure.
    ///
    /// # Errors
    ///
    /// Whatever the transport reports; [`Unsupported`] for another family
    /// or a firmware with other commands; [`Fault::RfKill`];
    /// [`Fault::Nvm`]; [`Fault::Status`] and [`Fault::Refused`] for a
    /// command the firmware does not take.
    pub async fn start<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        dram: &mut D2,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let family = self.ctrl.config().mac.family;
        if family != Family::F8000 {
            return Err(Unsupported::Family(family).into());
        }
        let i = &mut self.inner;
        i.caps = Caps::of(&fw.info)?;
        i.nvm = Nvm::new();
        i.phy_db.clear();
        i.allowed = None;
        i.country = *b"00";
        i.initialized = false;
        i.refused = false;
        i.bt = BtNotice::default();
        i.access = ACCESS;
        i.link = None;
        i.scanning = None;
        i.last_ebs = true;
        i.save = false;
        i.todo = 0;
        for q in i.queues.all() {
            q.reset();
        }
        hal.fence(Fence::DmaWrite);
        self.scan_for = None;
        self.interface = false;
        if !matches!(self.ctrl.state(), State::New | State::Stopped) {
            self.ctrl.stop_device(hal).await?;
        }
        self.initialize(hal, fw, dram, out).await?;
        self.ctrl.stop_device(hal).await?;
        self.run(hal, fw, dram, out).await
    }

    async fn load<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        dram: &mut D2,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        self.ctrl.start_hw(hal).await?;
        let inner = &mut self.inner;
        self.ctrl
            .start_fw(hal, fw, ty, dram, |ib| inner.hear(hal, ib, out))
            .await
            .map(|_| ())
    }

    /// `iwl_run_init_mvm_ucode()`.
    async fn initialize<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        dram: &mut D2,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        self.load(hal, fw, UcodeType::Init, dram, out).await?;
        out(News::Step(Step::InitAlive));
        self.read_nvm(hal, out).await?;
        // "No point in running calibrations without the radio".
        if self.ctrl.rfkill() {
            return Err(Fault::RfKill.into());
        }
        // iwl_mvm_get_valid_tx_ant(): what the firmware's radio
        // configuration and the device have in common.
        let phy = fw.info.phy_config.unwrap_or(0);
        let (tx, rx) = (((phy >> 16) & 0xf) as u8, ((phy >> 20) & 0xf) as u8);
        let (ntx, nrx) = self.inner.nvm.antennas();
        let both = |a: u8, b: u8| if b != 0 { a & b } else { a };
        self.inner.antennas = (both(tx, ntx), both(rx, nrx));
        self.inner.antenna = rate::first_antenna(self.inner.antennas.0);
        out(News::Step(Step::NvmRead));
        self.configure_phy(hal, fw, UcodeType::Init, out).await?;
        let Self { ctrl, inner, .. } = self;
        wait::until(hal, Wait::Calibration, CALIBRATION, || {
            if let Err(e) = ctrl.poll(hal, |ib| inner.hear(hal, ib, &mut *out)) {
                return Some(Err(e));
            }
            inner.initialized.then_some(Ok(()))
        })
        .await??;
        if self.inner.refused {
            return Err(Fault::Calibration.into());
        }
        out(News::Step(Step::Calibrated(self.inner.phy_db.len())));
        Ok(())
    }

    /// `iwl_send_tx_ant_cfg()` and `iwl_send_phy_cfg_cmd()`.
    async fn configure_phy<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        ty: UcodeType,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let (tx, rx) = self.inner.antennas;
        let mut phy = fw.info.phy_config.unwrap_or(0) & !(0xff << 16);
        phy |= (u32::from(tx) << 16) | (u32::from(rx) << 20);
        let ant = u32::from(tx).to_le_bytes();
        if ty == UcodeType::Init {
            self.tell(hal, op::TX_ANT_CONFIGURATION_CMD, &ant, out)
                .await?;
        }
        let calib = fw.info.default_calib[ty as usize];
        let c = cmd::phy_configuration(phy, calib);
        self.tell(hal, op::PHY_CONFIGURATION_CMD, &c, out).await
    }

    /// `iwl_nvm_init()`, `iwl_nvm_read_section()`, `iwl_get_nvm()`.
    async fn read_nvm<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        for section in 0..nvm::SECTIONS {
            let mut offset = 0u16;
            loop {
                let c = nvm::access(section, offset);
                let n = self
                    .ask(hal, CmdId::legacy(op::NVM_ACCESS_CMD), &c, &[], out)
                    .await?;
                let a = self.answer.get(..n).unwrap_or(&[]);
                let Some(h) = Chunk::decode(a) else {
                    return Err(Fault::Nvm("no answer").into());
                };
                if h.status != 0 {
                    // "iwl_nvm_read_chunk(): meaning of NOT_VALID_ADDRESS:
                    // driver try to read chunk from address that is
                    // multiple of 2K and got an error since empty address".
                    // At the start: no such section.
                    if offset != 0 && h.status != nvm::NOT_VALID_ADDRESS {
                        return Err(Fault::Nvm("read failed").into());
                    }
                    break;
                }
                if h.offset != offset {
                    return Err(Fault::Nvm("another offset").into());
                }
                let d = a.get(Chunk::DATA..Chunk::DATA + usize::from(h.length));
                let Some(d) = d else {
                    return Err(Fault::Nvm("short answer").into());
                };
                self.inner.nvm.feed(section, offset, d);
                // "Read the NVM until exhausted (reading less than requested)".
                let Some(next) = offset
                    .checked_add(h.length)
                    .filter(|_| h.length == nvm::CHUNK)
                else {
                    break;
                };
                offset = next;
            }
        }
        if let Some(s) = self.inner.nvm.missing() {
            return Err(Fault::Nvm(s).into());
        }
        // iwl_get_mac_addr_8000()
        let fuses = [
            self.ctrl.read_periphery(hal, nvm::WFMP_MAC_ADDR[0]).await?,
            self.ctrl.read_periphery(hal, nvm::WFMP_MAC_ADDR[1]).await?,
        ];
        let Some(mac) = self.inner.nvm.address(fuses) else {
            return Err(Fault::Nvm("no address").into());
        };
        self.inner.mac = mac;
        Ok(())
    }

    /// `iwl_mvm_up()`.
    async fn run<H: Hal + ?Sized, D2: DmaBuffer>(
        &mut self,
        hal: &H,
        fw: &FwFile<'_>,
        dram: &mut D2,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        self.load(hal, fw, UcodeType::Regular, dram, out).await?;
        out(News::Step(Step::Alive));
        let caps = self.inner.caps;
        // iwl_get_shared_mem_conf(): only dumps of the device use it.
        self.ask(hal, id::SHARED_MEM_CFG, &[], &[], out).await?;
        self.update_fifo(hal, out).await?;
        let tx = u32::from(self.inner.antennas.0).to_le_bytes();
        self.tell(hal, op::TX_ANT_CONFIGURATION_CMD, &tx, out)
            .await?;
        // iwl_send_phy_db_data()
        let mut at = 0;
        while let Some((c, next)) = self.inner.phy_db.command(at) {
            let rest = c.rest;
            self.ask(
                hal,
                CmdId::legacy(op::PHY_DB_CMD),
                &c.head[..c.head_len],
                rest.as_slice(),
                out,
            )
            .await?;
            at = next;
        }
        self.configure_phy(hal, fw, UcodeType::Regular, out).await?;
        self.tell(hal, op::BT_CONFIG, &cmd::bt_config(caps.mplut), out)
            .await?;
        self.ask(hal, id::DQA_ENABLE, &[0; 4], &[], out).await?;
        // iwl_mvm_add_aux_sta()
        self.open_queue(hal, AUX_QUEUE, FIFO_MCAST, STA_AUX, tx::TID_MANAGEMENT, out)
            .await?;
        let aux = AddSta {
            modify: false,
            mac_id: cmd::MAC_INDEX_AUX,
            addr: [0; 6],
            sta: STA_AUX,
            mask: 0,
            flags: 0,
            flags_mask: 0,
            ba: Ba::Keep,
            kind: StaKind::Aux,
            typed: caps.sta_type,
            aid: 0,
            queues: 1 << AUX_QUEUE,
        };
        self.station(hal, &aux, out).await?;
        if caps.thresholds {
            let t = cmd::temperature_thresholds();
            self.ask(hal, id::TEMP_REPORTING_THRESHOLDS, &t, &[], out)
                .await?;
        }
        if caps.ctdp {
            let c = cmd::ctdp_start(cmd::CTDP_MAX_BUDGET_MW);
            self.ask(hal, id::CTDP_CONFIG, &c, &[], out).await?;
        }
        // iwl_mvm_config_ltr()
        if self.ctrl.detected().ltr_enabled == Some(true) {
            self.tell(hal, op::LTR_CONFIG, &cmd::ltr_config(), out)
                .await?;
        }
        let save = self.inner.save;
        self.tell(hal, op::POWER_TABLE_CMD, &cmd::device_power(save), out)
            .await?;
        // iwl_mvm_init_mcc()
        if caps.lar && self.inner.nvm.lar() {
            let c = cmd::mcc_update(*b"ZZ", cmd::MCC_SOURCE_GET_CURRENT);
            let n = self
                .ask(hal, CmdId::legacy(op::MCC_UPDATE_CMD), &c, &[], out)
                .await?;
            let Self { inner, answer, .. } = self;
            inner.regulate(&answer[..n], out);
        }
        self.configure_scan(hal, out).await?;
        out(News::Step(Step::Ready));
        Ok(())
    }

    /// `iwl_mvm_stop_device()`.
    ///
    /// # Errors
    ///
    /// What the transport reports.
    pub async fn stop<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<()> {
        let i = &mut self.inner;
        i.link = None;
        i.scanning = None;
        i.todo = 0;
        for q in i.queues.all() {
            q.reset();
        }
        hal.fence(Fence::DmaWrite);
        self.interface = false;
        self.ctrl.stop_device(hal).await
    }

    /// `iwl_mvm_enable_txq()`: set a queue up; the sequence number it
    /// starts with.
    async fn open_queue<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        qid: u16,
        fifo: u8,
        sta: u8,
        tid: u8,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<u16> {
        // LINK_QUAL_AGG_FRAME_LIMIT_DEF and the frame limit of
        // iwl_mvm_sta_alloc_queue(): IWL_FRAME_LIMIT.
        const IWL_FRAME_LIMIT: u8 = 64;
        let data = tid != tx::TID_MANAGEMENT;
        let place = match qid {
            AUX_QUEUE => 8,
            MANAGEMENT_QUEUE => 9,
            _ => usize::from(tid & 7),
        };
        let q = &mut self.inner.queues;
        let slot = match place {
            8 => &mut q.aux,
            9 => &mut q.management,
            t => &mut q.data[t],
        };
        // Out of its place while the answer is waited for: what comes in
        // meanwhile is for the others.
        let mut own = slot.take().ok_or(Invalid::TxQueue(qid))?;
        let c = ScdTxqCfg {
            sta_id: sta,
            tid,
            scd_queue: qid as u8,
            action: SCD_CFG_ENABLE_QUEUE,
            aggregate: data,
            tx_fifo: fifo,
            window: IWL_FRAME_LIMIT,
            ssn: 0,
        };
        let inner = &mut self.inner;
        let r = self
            .ctrl
            .enable_txq(hal, &mut own, c, |ib| inner.hear(hal, ib, out))
            .await;
        let q = &mut self.inner.queues;
        match place {
            8 => q.aux = Some(own),
            9 => q.management = Some(own),
            t => q.data[t] = Some(own),
        }
        r
    }

    /// `iwl_mvm_disable_txq()`: what it still held is given back.
    async fn close_queue<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        management: bool,
        tid: u8,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let q = &mut self.inner.queues;
        let slot = if management {
            &mut q.management
        } else {
            &mut q.data[usize::from(tid & 7)]
        };
        let Some(mut own) = slot.take() else {
            return Ok(());
        };
        let held = own.state();
        let size = own.size();
        let inner = &mut self.inner;
        let tid = if management { tx::TID_MANAGEMENT } else { tid };
        let r = self
            .ctrl
            .disable_txq(hal, &mut own, STA_LINK, tid, |ib| {
                inner.hear(hal, ib, &mut *out);
            })
            .await;
        if let Some(queue) = held.qid {
            let mut at = held.read;
            while at != held.write {
                out(News::Sent {
                    queue,
                    index: (at % size) as u8,
                    good: false,
                });
                // The pointers run modulo the ring, TFD_QUEUE_SIZE_MAX.
                at = (at + 1) % crate::wire::tfd::TFD_QUEUE_SIZE_MAX;
            }
        }
        let q = &mut self.inner.queues;
        if management {
            q.management = Some(own);
        } else {
            q.data[usize::from(tid & 7)] = Some(own);
        }
        r
    }

    async fn station<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        s: &AddSta,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        self.expect(hal, op::ADD_STA, &s.encode(), AddSta::SUCCESS, out)
            .await
    }

    /// `iwl_mvm_sf_update()`.
    async fn update_fifo<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        if self.inner.caps.fifo_offload {
            return Ok(());
        }
        let c = cmd::smart_fifo(self.inner.fifo());
        self.tell(hal, op::REPLY_SF_CFG_CMD, &c, out).await
    }

    /// `iwl_mvm_config_scan()`: when the kind of scan changes.
    async fn configure_scan<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let i = &self.inner;
        let associated = i.link.as_ref().is_some_and(|l| l.associated);
        if self.scan_for == Some(associated) {
            return Ok(());
        }
        let mut list = [0u8; CHANNELS.len()];
        let mut n = 0;
        for (d, (c, _)) in list.iter_mut().zip(i.nvm.channels()) {
            *d = c;
            n += 1;
        }
        let (b, len) = scan::config(
            i.antennas.0,
            i.antennas.1,
            i.mac,
            STA_AUX,
            associated,
            &list[..n],
            i.caps.scan_channels,
        );
        self.ask(hal, id::SCAN_CFG, &b[..len], &[], out).await?;
        self.scan_for = Some(associated);
        Ok(())
    }

    // -----------------------------------------------------------------
    // Interface and scans
    // -----------------------------------------------------------------

    /// The station interface with address `mac`.
    ///
    /// # Errors
    ///
    /// As [`start`](Self::start).
    pub async fn add_interface<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        mac: [u8; 6],
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        if self.interface {
            return Ok(());
        }
        self.inner.mac = mac;
        let c = self.inner.context().encode(ACTION_ADD);
        self.tell(hal, op::MAC_CONTEXT_CMD, &c, out).await?;
        self.interface = true;
        self.update_power(hal, out).await?;
        self.filter(hal, false, out).await
    }

    /// Take the interface away again (`iwl_mvm_mac_remove_interface()`),
    /// leaving the access point first.
    ///
    /// # Errors
    ///
    /// As [`start`](Self::start).
    pub async fn remove_interface<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        self.leave(hal, out).await?;
        if !self.interface {
            return Ok(());
        }
        self.interface = false;
        let c = self.inner.context().encode(ACTION_REMOVE);
        self.tell(hal, op::MAC_CONTEXT_CMD, &c, out).await
    }

    async fn update_power<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let c = self.inner.power().encode();
        self.tell(hal, op::MAC_PM_POWER_TABLE, &c, out).await
    }

    /// `iwl_mvm_enable_beacon_filter()`, `iwl_mvm_disable_beacon_filter()`.
    async fn filter<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        on: bool,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let on = on && !self.inner.every;
        let (c, n) = cmd::beacon_filter(on, self.inner.power().sleep, self.inner.caps.filter_v4);
        self.tell(hal, op::REPLY_BEACON_FILTERING_CMD, &c[..n], out)
            .await?;
        if let Some(l) = &mut self.inner.link {
            l.filtered = on;
        }
        Ok(())
    }

    /// Whether every beacon of the access point comes as [`News::Frame`],
    /// or only those the firmware's filter lets through: the ones that
    /// differ from the last, and one now and then. The latter is how Linux
    /// has a station; an interface without `IEEE80211_VIF_BEACON_FILTER`
    /// gets them all. It holds until the access point is left.
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] without an access point; else as
    /// [`start`](Self::start).
    pub async fn every_beacon<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        every: bool,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let Some(l) = &self.inner.link else {
            return Err(Invalid::State.into());
        };
        // Before the first one comes there is no filter, see up().
        let filters = l.associated && l.time.is_some();
        self.inner.every = every;
        if !filters {
            return Ok(());
        }
        self.filter(hal, true, out).await
    }

    /// Look for networks on `channels`: for each name in `ssids` (an empty
    /// one asks everybody; none at all listens only). `extra` are elements
    /// for the probe request beyond the rates and HT. Every beacon and
    /// answer comes as [`News::Frame`], the end as [`News::Scanned`] with
    /// `uid`.
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] while another scan runs; [`Invalid::Scan`] for
    /// more than the firmware takes.
    pub async fn scan<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        uid: u32,
        channels: &[u8],
        ssids: &[&[u8]],
        extra: &[u8],
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        /// What of a request is copied into the command slot; the rest
        /// goes from the scan's own memory.
        const COPIED: usize = 64;
        if self.inner.scanning.is_some() || !self.interface {
            return Err(Invalid::State.into());
        }
        self.configure_scan(hal, out).await?;
        let i = &self.inner;
        let ht = scan::ht_capabilities(i.antennas.0, i.antennas.1);
        let probe = Probe::new(i.mac, i.nvm.ht().then_some(&ht), extra).ok_or(Invalid::Scan)?;
        let s = scan::Scan {
            uid,
            channels,
            ssids,
            probe: &probe,
            associated: i.link.as_ref().is_some_and(|l| l.associated),
            ebs: i.caps.ebs && i.last_ebs,
        };
        let mut b = [0u8; scan::REQUEST];
        let n = scan::request(&s, i.caps.scan_channels, &mut b).ok_or(Invalid::Scan)?;
        let rest = n - COPIED;
        self.scan_mem.write_bytes(0, &b[COPIED..n]);
        self.scan_mem.sync_for_device(0, rest);
        let extra = Segment::new(self.scan_mem.bus_addr(), rest as u32);
        self.inner.scanning = Some(uid);
        let r = self
            .ask(hal, id::SCAN_REQ, &b[..COPIED], &[extra], out)
            .await;
        if r.is_err() {
            self.inner.scanning = None;
        }
        r.map(|_| ())
    }

    /// End the running scan early. [`News::Scanned`] still comes, unless
    /// the firmware knows of no scan, which is then said here.
    ///
    /// # Errors
    ///
    /// As [`start`](Self::start).
    pub async fn abort_scan<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        // IWL_UMAC_SCAN_ABORT_STATUS_NOT_FOUND
        const NOT_FOUND: u32 = 2;
        let Some(uid) = self.inner.scanning else {
            return Ok(());
        };
        let n = self
            .ask(hal, id::SCAN_ABORT, &scan::abort(uid), &[], out)
            .await?;
        let status = self.answer.get(..n).and_then(|a| word(a, 0));
        if status == Some(NOT_FOUND) && self.inner.scanning.take_if(|u| *u == uid).is_some() {
            out(News::Scanned { uid, aborted: true });
        }
        Ok(())
    }

    // -----------------------------------------------------------------
    // The link
    // -----------------------------------------------------------------

    /// Go to an access point's channel, tell the firmware of it and keep
    /// the channel for the exchange that follows: authentication and
    /// association frames go out with
    /// [`send_management`](Self::send_management).
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] with an access point or no interface; else as
    /// [`start`](Self::start).
    pub async fn join<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        j: Join,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        if self.inner.link.is_some() || !self.interface {
            return Err(Invalid::State.into());
        }
        let i = &mut self.inner;
        // "reset the last EBS": iwl_mvm_mac_mgd_prepare_tx()'s caller,
        // iwl_mvm_mac_sta_state() for a new station.
        i.last_ebs = true;
        i.every = false;
        let peer = Peer {
            high_band: j.channel > 14,
            legacy: j.legacy,
            mcs: [0; 2],
            sgi: false,
            ldpc: false,
            stbc: false,
            antennas: i.antennas.0,
            ss_params: i.caps.ss_params,
        };
        i.link = Some(Ap {
            bssid: j.bssid,
            channel: j.channel,
            interval: j.interval,
            basic: j.basic,
            legacy: j.legacy,
            time: None,
            terms: None,
            associated: false,
            authorized: false,
            filtered: false,
            session: None,
            scaler: Scaler::new(peer, None, Coex::FREE),
            signal: [None; 2],
            beacons: 0,
            key: None,
            keys: [None; 5],
            igtk: [false; 2],
            sn: [0; 8],
            queues: 0,
            last: [None; 9],
        });
        self.inner.rates();
        let (tx, rx) = self.inner.antennas;
        let c = cmd::phy_context(ACTION_ADD, j.channel, tx, rx);
        self.tell(hal, op::PHY_CONTEXT_CMD, &c, out).await?;
        self.expect(
            hal,
            op::BINDING_CONTEXT_CMD,
            &cmd::binding(ACTION_ADD),
            0,
            out,
        )
        .await?;
        self.update_power(hal, out).await?;
        self.update_context(hal, out).await?;
        // iwl_mvm_add_sta()
        let s = self.access_point(false, 0);
        self.station(hal, &s, out).await?;
        self.open_queue(
            hal,
            MANAGEMENT_QUEUE,
            FIFO_VO,
            STA_LINK,
            tx::TID_MANAGEMENT,
            out,
        )
        .await?;
        self.attach(hal, MANAGEMENT_QUEUE, out).await?;
        self.send_rates(hal, out).await?;
        self.protect(hal, out).await
    }

    async fn update_context<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let c = self.inner.context().encode(ACTION_MODIFY);
        self.tell(hal, op::MAC_CONTEXT_CMD, &c, out).await
    }

    /// The access point's `ADD_STA` (`iwl_mvm_sta_send_to_fw()`).
    fn access_point(&self, modify: bool, mask: u8) -> AddSta {
        let i = &self.inner;
        let l = i.link.as_ref();
        let t = l.and_then(|l| l.terms);
        let (mut flags, mut flags_mask) = (
            0,
            cmd::STA_FLG_FAT_EN_MSK | cmd::STA_FLG_MIMO_EN.1 | cmd::STA_FLG_RTS_MIMO_PROT,
        );
        if let Some(h) = t.and_then(|t| t.ht) {
            if h.mcs[1] != 0 {
                flags |= cmd::STA_FLG_MIMO_EN.0;
            }
            let (pos, m) = cmd::STA_FLG_MAX_AGG_SIZE;
            flags |= u32::from(h.factor & 3) << pos;
            flags_mask |= m;
            let (pos, m) = cmd::STA_FLG_AGG_MPDU_DENS;
            flags |= u32::from(h.density & 7) << pos;
            flags_mask |= m;
        }
        let wme = t.is_some_and(|t| t.qos);
        AddSta {
            modify,
            mac_id: 0,
            addr: l.map_or([0; 6], |l| l.bssid),
            sta: STA_LINK,
            mask: mask | if wme { cmd::STA_MODIFY_UAPSD_ACS } else { 0 },
            flags,
            flags_mask,
            ba: Ba::Keep,
            kind: StaKind::Link,
            typed: i.caps.sta_type,
            aid: t.map_or(0, |t| t.aid),
            queues: l.map_or(0, |l| l.queues),
        }
    }

    /// A queue belongs to the access point now
    /// (`iwl_mvm_sta_alloc_queue()`'s `iwl_mvm_sta_send_to_fw()` with
    /// `STA_MODIFY_QUEUES`).
    async fn attach<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        qid: u16,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        if let Some(l) = &mut self.inner.link {
            l.queues |= 1 << qid;
        }
        let s = self.access_point(true, cmd::STA_MODIFY_QUEUES);
        self.station(hal, &s, out).await
    }

    async fn send_rates<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let Some(l) = &self.inner.link else {
            return Ok(());
        };
        let c = l.scaler.link_quality().encode(STA_LINK);
        self.tell(hal, op::LQ_CMD, &c, out).await
    }

    /// `iwl_mvm_protect_session()`: stay on the channel.
    async fn protect<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let now = hal.now();
        let s = self.inner.link.as_ref().and_then(|l| l.session);
        if let Some(s) = s {
            // "We have enough time in the current TE".
            if s.end.is_some_and(|e| e.since(now) > TU * SESSION_LEFT) {
                return Ok(());
            }
            self.unprotect(hal, out).await?;
        }
        let c = cmd::time_event_add(SESSION, SESSION_DELAY);
        let n = self
            .ask(hal, CmdId::legacy(op::TIME_EVENT_CMD), &c, &[], out)
            .await?;
        // struct iwl_time_event_resp: status, id, unique_id. Linux takes
        // the id from the answer before the first notification comes.
        let uid = self.answer.get(..n).and_then(|a| word(a, 8));
        if let (Some(uid), Some(l)) = (uid, &mut self.inner.link) {
            l.session = Some(Session { uid, end: None });
        }
        Ok(())
    }

    /// `iwl_mvm_stop_session_protection()`.
    async fn unprotect<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let s = self.inner.link.as_mut().and_then(|l| l.session.take());
        let Some(s) = s else { return Ok(()) };
        self.tell(hal, op::TIME_EVENT_CMD, &cmd::time_event_remove(s.uid), out)
            .await
    }

    /// The access point's access parameters, by
    /// [`access_category`].
    ///
    /// # Errors
    ///
    /// As [`start`](Self::start).
    pub async fn set_access<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        access: [Access; 4],
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        self.inner.access = access;
        if !self.interface {
            return Ok(());
        }
        self.update_context(hal, out).await
    }

    /// The access point took us in: tell the firmware what was agreed and
    /// open the data queues.
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] without [`join`](Self::join); else as
    /// [`start`](Self::start).
    pub async fn associate<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        a: Associate,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let i = &mut self.inner;
        let Some(l) = &mut i.link else {
            return Err(Invalid::State.into());
        };
        l.legacy = a.legacy;
        l.terms = Some(a);
        i.rates();
        self.update_context(hal, out).await?;
        self.send_rates(hal, out).await?;
        let s = self.access_point(true, 0);
        self.station(hal, &s, out).await?;
        // Without access categories everything is TID 0's.
        let tids = if a.qos { a.tids } else { 1 };
        for tid in (0..8).filter(|t| tids & (1 << t) != 0) {
            let qid = data_queue(tid);
            let open = self.inner.queues.data[usize::from(tid)]
                .as_ref()
                .is_some_and(|q| q.qid().is_some());
            if open {
                continue;
            }
            let ssn = self
                .open_queue(hal, qid, access_category(tid), STA_LINK, tid, out)
                .await?;
            if let Some(l) = &mut self.inner.link {
                l.sn[usize::from(tid)] = ssn;
            }
            self.attach(hal, qid, out).await?;
        }
        Ok(())
    }

    /// The link is up as far as 802.11 goes.
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] without [`associate`](Self::associate); else as
    /// [`start`](Self::start).
    pub async fn up<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        match &mut self.inner.link {
            Some(l) if l.terms.is_some() => l.associated = true,
            _ => return Err(Invalid::State.into()),
        }
        self.update_context(hal, out).await?;
        self.tell(hal, op::STATISTICS_CMD, &cmd::statistics(true), out)
            .await?;
        self.update_quota(hal, true, out).await?;
        // "If we're not restarting and still haven't heard a beacon (dtim
        // period unknown) then make sure we still have enough minimum time
        // remaining in the time event".
        let heard = self.inner.link.as_ref().is_some_and(|l| l.time.is_some());
        if heard {
            self.unprotect(hal, out).await?;
        } else {
            self.protect(hal, out).await?;
        }
        self.update_fifo(hal, out).await?;
        if heard {
            self.filter(hal, true, out).await?;
        }
        self.update_power(hal, out).await?;
        self.configure_scan(hal, out).await
    }

    async fn update_quota<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        bound: bool,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let (c, n) = cmd::time_quota(bound, self.inner.caps.quota_low_latency);
        self.expect(hal, op::TIME_QUOTA_CMD, &c[..n], 0, out).await
    }

    /// Install a key. The pairwise key is used for sending from here on.
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] without an access point; [`Fault::Status`] when
    /// the firmware does not take it.
    pub async fn set_key<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        k: Key,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        /// `ADD_STA_KEY`'s `ADD_STA_SUCCESS`.
        const ADDED: u32 = 1;
        if self.inner.link.is_none() {
            return Err(Invalid::State.into());
        }
        if k.usage == KeyUse::Management {
            let c = cmd::group_management_key(STA_LINK, k.id, Some((&k.key, k.pn)));
            self.expect(hal, op::MGMT_MCAST_KEY, &c, 0, out).await?;
            if let Some(l) = &mut self.inner.link
                && let Some(u) = l.igtk.get_mut(usize::from(k.id.wrapping_sub(4)))
            {
                *u = true;
            }
            return Ok(());
        }
        let group = k.usage == KeyUse::Group;
        // iwl_mvm_set_fw_key_idx(): a free slot; the pairwise key's is 0.
        let slot = if group { 1 + (k.id & 3) } else { 0 };
        let s = StaKey {
            sta: STA_LINK,
            slot,
            id: k.id,
            group,
            mfp: k.mfp,
            key: k.key,
            pn: k.pn,
        };
        let (c, n) = s.encode(self.inner.caps.mic_keys);
        self.expect(hal, op::ADD_STA_KEY, &c[..n], ADDED, out)
            .await?;
        if let Some(l) = &mut self.inner.link {
            l.keys[usize::from(slot)] = Some((k.id, group));
            if !group {
                l.key = Some(TxKey {
                    key: k.key,
                    id: k.id,
                    pn: 1,
                });
            }
        }
        Ok(())
    }

    /// The keys are in: everything may pass.
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] before [`up`](Self::up); else as
    /// [`start`](Self::start).
    pub async fn authorize<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        match &mut self.inner.link {
            Some(l) if l.associated => l.authorized = true,
            _ => return Err(Invalid::State.into()),
        }
        self.filter(hal, true, out).await?;
        self.update_context(hal, out).await?;
        let s = self.access_point(true, 0);
        self.station(hal, &s, out).await?;
        self.inner.rates();
        self.send_rates(hal, out).await
    }

    /// Let the radio sleep between beacons, or not.
    ///
    /// # Errors
    ///
    /// As [`start`](Self::start).
    pub async fn power_save<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        save: bool,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        if self.inner.save != save {
            self.inner.save = save;
            self.tell(hal, op::POWER_TABLE_CMD, &cmd::device_power(save), out)
                .await?;
        }
        if !self.interface {
            return Ok(());
        }
        self.update_power(hal, out).await?;
        // iwl_mvm_power_set_ba(): the filter's abort goes with it.
        if self.inner.link.as_ref().is_some_and(|l| l.filtered) {
            self.filter(hal, true, out).await?;
        }
        Ok(())
    }

    /// Leave the access point and its channel. Frames still on their way
    /// are dropped and told as [`News::Sent`].
    ///
    /// # Errors
    ///
    /// As [`start`](Self::start).
    pub async fn leave<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let Some(l) = &mut self.inner.link else {
            return Ok(());
        };
        let was = l.associated;
        let filtered = l.filtered;
        l.authorized = false;
        l.associated = false;
        l.time = None;
        self.inner.todo = 0;
        if filtered {
            self.filter(hal, false, out).await?;
        }
        if was {
            // iwl_mvm_bss_info_changed_station(), disassociated.
            self.update_context(hal, out).await?;
            self.update_fifo(hal, out).await?;
            self.update_quota(hal, false, out).await?;
        }
        self.remove_keys(hal, out).await?;
        // iwl_mvm_rm_sta()
        let mut s = self.access_point(true, 0);
        s.flags |= cmd::STA_FLG_DRAIN_FLOW;
        s.flags_mask |= cmd::STA_FLG_DRAIN_FLOW;
        self.station(hal, &s, out).await?;
        let queues = self.inner.link.as_ref().map_or(0, |l| l.queues);
        self.tell(hal, op::TXPATH_FLUSH, &cmd::flush_queues(queues), out)
            .await?;
        self.drain(hal, out).await?;
        s.flags &= !cmd::STA_FLG_DRAIN_FLOW;
        self.station(hal, &s, out).await?;
        self.close_queue(hal, true, 0, out).await?;
        for tid in 0..8 {
            self.close_queue(hal, false, tid, out).await?;
        }
        self.tell(hal, op::REMOVE_STA, &cmd::remove_sta(STA_LINK), out)
            .await?;
        self.unprotect(hal, out).await?;
        let channel = self.inner.link.take().map_or(1, |l| l.channel);
        // Without the access point's address.
        self.inner.access = ACCESS;
        self.update_context(hal, out).await?;
        self.expect(
            hal,
            op::BINDING_CONTEXT_CMD,
            &cmd::binding(ACTION_REMOVE),
            0,
            out,
        )
        .await?;
        self.update_power(hal, out).await?;
        let c = cmd::phy_context(ACTION_REMOVE, channel, 1, 1);
        self.tell(hal, op::PHY_CONTEXT_CMD, &c, out).await
    }

    /// `iwl_mvm_remove_sta_key()` for each.
    async fn remove_keys<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let Some(l) = &mut self.inner.link else {
            return Ok(());
        };
        l.key = None;
        let keys = core::mem::take(&mut l.keys);
        let igtk = core::mem::take(&mut l.igtk);
        let mic = self.inner.caps.mic_keys;
        for (slot, k) in keys.iter().enumerate() {
            let Some((id, group)) = k else { continue };
            let (c, n) = StaKey::remove(STA_LINK, slot as u8, *id, *group, mic);
            self.tell(hal, op::ADD_STA_KEY, &c[..n], out).await?;
        }
        for (id, used) in [4u8, 5].into_iter().zip(igtk) {
            if used {
                let c = cmd::group_management_key(STA_LINK, id, None);
                self.tell(hal, op::MGMT_MCAST_KEY, &c, out).await?;
            }
        }
        Ok(())
    }

    /// Wait until the flushed queues are empty. One that stays full is
    /// closed anyway ("fail to flush all tx fifo queues").
    async fn drain<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<()> {
        let r = wait::until(hal, Wait::TxEmpty, FLUSH, || {
            if let Err(e) = self
                .ctrl
                .poll(hal, |ib| self.inner.hear(hal, ib, &mut *out))
            {
                return Some(Err(e));
            }
            (self.in_flight() == 0).then_some(Ok(()))
        })
        .await;
        match r {
            Ok(r) => r,
            Err(_) => Ok(()),
        }
    }

    // -----------------------------------------------------------------
    // What never waits
    // -----------------------------------------------------------------

    /// The interrupt's causes ([`Controller::on_irq`]).
    pub fn on_irq<B: Barrier + ?Sized>(&mut self, b: &B, irq: Irq) -> IrqAction {
        self.ctrl.on_irq(b, irq)
    }

    /// Take in what the device sent, and queue what the firmware has to be
    /// told because of it. Answers whether packets came.
    ///
    /// # Errors
    ///
    /// What the transport reports.
    pub fn poll<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        out: &mut impl FnMut(News<'_>),
    ) -> Result<bool> {
        let Self { ctrl, inner, .. } = self;
        let p = ctrl.poll(hal, |ib| inner.hear(hal, ib, &mut *out))?;
        self.follow(hal)?;
        Ok(p.packets != 0)
    }

    /// Queue a command and do not wait. `false` when the command queue is
    /// full: the next [`poll`](Self::poll) tries again.
    fn queue<B: Barrier + ?Sized>(&mut self, b: &B, opcode: u8, payload: &[u8]) -> Result<bool> {
        match self.ctrl.submit_cmd(b, CmdId::legacy(opcode), payload, &[]) {
            Ok(_) => Ok(true),
            Err(Error::Device(Fault::CmdQueueFull)) => Ok(false),
            Err(e) => Err(e),
        }
    }

    fn follow<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<()> {
        for bit in (0..8).map(|i| 1u8 << i) {
            if self.inner.todo & bit == 0 {
                continue;
            }
            let i = &self.inner;
            let done = match (bit, &i.link) {
                (todo::RATES, Some(l)) => {
                    let c = l.scaler.link_quality().encode(STA_LINK);
                    self.queue(b, op::LQ_CMD, &c)?
                }
                (todo::CONTEXT, Some(_)) => {
                    let c = i.context().encode(ACTION_MODIFY);
                    self.queue(b, op::MAC_CONTEXT_CMD, &c)?
                }
                (todo::SESSION, Some(l)) => match l.session {
                    Some(s) => {
                        let c = cmd::time_event_remove(s.uid);
                        let done = self.queue(b, op::TIME_EVENT_CMD, &c)?;
                        if done && let Some(l) = &mut self.inner.link {
                            l.session = None;
                        }
                        done
                    }
                    None => true,
                },
                (todo::FIFO, Some(_)) if !i.caps.fifo_offload => {
                    let c = cmd::smart_fifo(i.fifo());
                    self.queue(b, op::REPLY_SF_CFG_CMD, &c)?
                }
                (todo::FILTER, Some(_)) => {
                    let (c, n) = cmd::beacon_filter(!i.every, i.power().sleep, i.caps.filter_v4);
                    self.queue(b, op::REPLY_BEACON_FILTERING_CMD, &c[..n])?
                }
                (todo::POWER, Some(_)) => {
                    let c = i.power().encode();
                    self.queue(b, op::MAC_PM_POWER_TABLE, &c)?
                }
                (todo::COUNTRY, _) => {
                    let [a, z, source] = i.hint;
                    let c = cmd::mcc_update([a, z], source);
                    self.queue(b, op::MCC_UPDATE_CMD, &c)?
                }
                _ => true,
            };
            if !done {
                return Ok(());
            }
            self.inner.todo &= !bit;
        }
        Ok(())
    }

    /// Send an Ethernet frame. Answers the hardware queue and the place in
    /// it, which [`News::Sent`] names when it is done.
    ///
    /// # Errors
    ///
    /// [`TxError::RingFull`]: try again after the next
    /// [`News::Sent`]; [`TxError::NotActive`] without an association.
    pub fn send<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        p: &Packet,
    ) -> core::result::Result<(u16, u8), TxError> {
        let Some(l) = self.inner.link.as_ref().filter(|l| l.associated) else {
            return Err(TxError::NotActive);
        };
        let link = self.inner.tx_link(l);
        let tid = if link.qos { p.tid & 7 } else { 0 };
        let key = l.key;
        let sn = l.sn[usize::from(tid)];
        let f = Front::data(
            &link,
            &p.to,
            &p.from,
            p.ethertype,
            p.body.len as usize,
            tid,
            sn,
            key.as_ref(),
            p.port,
        )
        .ok_or(Invalid::ByteCount {
            len: p.body.len.min(0xffff) as u16,
        })?;
        let Some(q) = &mut self.inner.queues.data[usize::from(tid)] else {
            return Err(TxError::NotActive);
        };
        let s = q.transmit(b, f.bytes(), f.frame, core::slice::from_ref(&p.body))?;
        let qid = q.qid().unwrap_or(0);
        if let Some(l) = &mut self.inner.link {
            l.sn[usize::from(tid)] = (sn + 1) & 0xfff;
            if let Some(k) = &mut l.key {
                k.pn += 1;
            }
        }
        Ok((qid, s.index as u8))
    }

    /// Send a management frame: its 24-byte `header`, and its `body`,
    /// which starts with `action` if it is an action frame. `protect`:
    /// under the pairwise key.
    ///
    /// # Errors
    ///
    /// As [`send`](Self::send); [`Invalid::State`] when it has to be
    /// protected and there is no key.
    pub fn send_management<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        header: &[u8; 24],
        action: [u8; 2],
        body: Segment,
        protect: bool,
    ) -> core::result::Result<(u16, u8), TxError> {
        let Some(l) = &self.inner.link else {
            return Err(TxError::NotActive);
        };
        let link = self.inner.tx_link(l);
        let key = if protect {
            Some(l.key.ok_or(Invalid::State)?)
        } else {
            None
        };
        let f = Front::management(&link, header, action, body.len as usize, key.as_ref()).ok_or(
            Invalid::ByteCount {
                len: body.len.min(0xffff) as u16,
            },
        )?;
        let Some(q) = &mut self.inner.queues.management else {
            return Err(TxError::NotActive);
        };
        let s = q.transmit(b, f.bytes(), f.frame, core::slice::from_ref(&body))?;
        if protect && let Some(k) = self.inner.link.as_mut().and_then(|l| l.key.as_mut()) {
            k.pn += 1;
        }
        Ok((MANAGEMENT_QUEUE, s.index as u8))
    }

    /// The access point starts a block-ack session on `tid`, or ends it
    /// (`iwl_mvm_sta_rx_agg()`). Not waited for; `false` when the command
    /// queue is full.
    ///
    /// # Errors
    ///
    /// [`Invalid::State`] without an association.
    pub fn block<B: Barrier + ?Sized>(&mut self, b: &B, tid: u8, ba: Ba) -> Result<bool> {
        if self.inner.link.as_ref().is_none_or(|l| !l.associated) || tid > 7 {
            return Err(Invalid::State.into());
        }
        let mut s = self.access_point(true, 0);
        s.mask = match ba {
            Ba::Keep => 0,
            Ba::Start { .. } => cmd::STA_MODIFY_ADD_BA_TID,
            Ba::Stop(_) => cmd::STA_MODIFY_REMOVE_BA_TID,
        };
        s.ba = ba;
        s.flags = 0;
        s.flags_mask = 0;
        self.queue(b, op::ADD_STA, &s.encode())
    }

    /// The rate table in use, for the curious.
    #[must_use]
    pub fn link_quality(&self) -> Option<&LinkQuality> {
        self.inner.link.as_ref().map(|l| l.scaler.link_quality())
    }
}
