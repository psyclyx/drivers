//! The commands the op mode sends and the small notifications it hears,
//! as the firmware of the 8000 family (`iwlwifi-8265-34`, `-36`) lays them
//! out: pure encoders into arrays, and decoders that answer `None` for a
//! packet too short for its structure.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`op`], [`id`] | `enum iwl_legacy_cmds`, `iwl_system_subcmd_ids`, `iwl_data_path_subcmd_ids`, `iwl_phy_ops_subcmd_ids` |
//! | [`phy_context`], [`binding`], [`time_quota`] | `fw/api/phy-ctxt.h`, `fw/api/binding.h`, `iwl_mvm_phy_ctxt_apply()`, `iwl_mvm_binding_cmd()`, `iwl_mvm_update_quotas()` |
//! | [`MacContext`] | `fw/api/mac.h`, `iwl_mvm_mac_ctxt_cmd_sta()` |
//! | [`AddSta`], [`remove_sta`], [`StaKey`], [`group_management_key`] | `fw/api/sta.h`, `iwl_mvm_sta_send_to_fw()`, `iwl_mvm_send_sta_key()`, `iwl_mvm_send_sta_igtk()` |
//! | [`time_event_add`], [`time_event_remove`], [`TimeEvent`] | `fw/api/time-event.h`, `iwl_mvm_protect_session()`, `iwl_mvm_te_handle_notif()` |
//! | [`MacPower`], [`device_power`], [`beacon_filter`] | `fw/api/power.h`, `mvm/power.c` |
//! | [`smart_fifo`] | `fw/api/sf.h`, `iwl_mvm_fill_sf_command()` |
//! | [`bt_config`], [`ltr_config`], [`ctdp_start`], [`temperature_thresholds`] | `mvm/coex.c`, `iwl_mvm_config_ltr()`, `mvm/tt.c` |
//! | [`mcc_update`], [`Mcc`] | `fw/api/nvm-reg.h`, `iwl_mvm_update_mcc()` |

use crate::wire::cmd::{CmdId, group};

/// The opcodes of the legacy group the op mode uses
/// (`enum iwl_legacy_cmds`).
pub mod op {
    /// `REPLY_ERROR`.
    pub const REPLY_ERROR: u8 = 0x2;
    /// `INIT_COMPLETE_NOTIF`.
    pub const INIT_COMPLETE_NOTIF: u8 = 0x4;
    /// `PHY_CONTEXT_CMD`.
    pub const PHY_CONTEXT_CMD: u8 = 0x8;
    /// `SCAN_CFG_CMD` (long group).
    pub const SCAN_CFG_CMD: u8 = 0xc;
    /// `SCAN_REQ_UMAC` (long group).
    pub const SCAN_REQ_UMAC: u8 = 0xd;
    /// `SCAN_ABORT_UMAC` (long group).
    pub const SCAN_ABORT_UMAC: u8 = 0xe;
    /// `SCAN_COMPLETE_UMAC`.
    pub const SCAN_COMPLETE_UMAC: u8 = 0xf;
    /// `ADD_STA_KEY`.
    pub const ADD_STA_KEY: u8 = 0x17;
    /// `ADD_STA`.
    pub const ADD_STA: u8 = 0x18;
    /// `REMOVE_STA`.
    pub const REMOVE_STA: u8 = 0x19;
    /// `TXPATH_FLUSH`.
    pub const TXPATH_FLUSH: u8 = 0x1e;
    /// `MGMT_MCAST_KEY`.
    pub const MGMT_MCAST_KEY: u8 = 0x1f;
    /// `MAC_CONTEXT_CMD`.
    pub const MAC_CONTEXT_CMD: u8 = 0x28;
    /// `TIME_EVENT_CMD`.
    pub const TIME_EVENT_CMD: u8 = 0x29;
    /// `TIME_EVENT_NOTIFICATION`.
    pub const TIME_EVENT_NOTIFICATION: u8 = 0x2a;
    /// `BINDING_CONTEXT_CMD`.
    pub const BINDING_CONTEXT_CMD: u8 = 0x2b;
    /// `TIME_QUOTA_CMD`.
    pub const TIME_QUOTA_CMD: u8 = 0x2c;
    /// `LQ_CMD`.
    pub const LQ_CMD: u8 = 0x4e;
    /// `PHY_CONFIGURATION_CMD`.
    pub const PHY_CONFIGURATION_CMD: u8 = 0x6a;
    /// `CALIB_RES_NOTIF_PHY_DB`.
    pub const CALIB_RES_NOTIF_PHY_DB: u8 = 0x6b;
    /// `PHY_DB_CMD`.
    pub const PHY_DB_CMD: u8 = 0x6c;
    /// `POWER_TABLE_CMD`.
    pub const POWER_TABLE_CMD: u8 = 0x77;
    /// `NVM_ACCESS_CMD`.
    pub const NVM_ACCESS_CMD: u8 = 0x88;
    /// `TX_ANT_CONFIGURATION_CMD`.
    pub const TX_ANT_CONFIGURATION_CMD: u8 = 0x98;
    /// `BT_CONFIG`.
    pub const BT_CONFIG: u8 = 0x9b;
    /// `STATISTICS_CMD`.
    pub const STATISTICS_CMD: u8 = 0x9c;
    /// `STATISTICS_NOTIFICATION`.
    pub const STATISTICS_NOTIFICATION: u8 = 0x9d;
    /// `MISSED_BEACONS_NOTIFICATION`.
    pub const MISSED_BEACONS_NOTIFICATION: u8 = 0xa2;
    /// `MAC_PM_POWER_TABLE`.
    pub const MAC_PM_POWER_TABLE: u8 = 0xa9;
    /// `REPLY_RX_PHY_CMD`.
    pub const REPLY_RX_PHY_CMD: u8 = 0xc0;
    /// `BA_NOTIF`.
    pub const BA_NOTIF: u8 = 0xc5;
    /// `MCC_UPDATE_CMD`.
    pub const MCC_UPDATE_CMD: u8 = 0xc8;
    /// `MCC_CHUB_UPDATE_CMD`.
    pub const MCC_CHUB_UPDATE_CMD: u8 = 0xc9;
    /// `BT_PROFILE_NOTIFICATION`.
    pub const BT_PROFILE_NOTIFICATION: u8 = 0xce;
    /// `REPLY_SF_CFG_CMD`.
    pub const REPLY_SF_CFG_CMD: u8 = 0xd1;
    /// `REPLY_BEACON_FILTERING_CMD`.
    pub const REPLY_BEACON_FILTERING_CMD: u8 = 0xd2;
    /// `LTR_CONFIG`.
    pub const LTR_CONFIG: u8 = 0xee;
}

/// The command ids outside the legacy group.
pub mod id {
    use super::{CmdId, group};
    /// `SYSTEM_GROUP.SHARED_MEM_CFG_CMD`.
    pub const SHARED_MEM_CFG: CmdId = CmdId::wide(group::SYSTEM, 0);
    /// `DATA_PATH_GROUP.DQA_ENABLE_CMD`.
    pub const DQA_ENABLE: CmdId = CmdId::wide(group::DATA_PATH, 0);
    /// `PHY_OPS_GROUP.CTDP_CONFIG_CMD`.
    pub const CTDP_CONFIG: CmdId = CmdId::wide(group::PHY_OPS, 3);
    /// `PHY_OPS_GROUP.TEMP_REPORTING_THRESHOLDS_CMD`.
    pub const TEMP_REPORTING_THRESHOLDS: CmdId = CmdId::wide(group::PHY_OPS, 4);
    /// `PHY_OPS_GROUP.CT_KILL_NOTIFICATION`.
    pub const CT_KILL_NOTIFICATION: u8 = 0xfe;
    /// `LONG_GROUP.SCAN_CFG_CMD`.
    pub const SCAN_CFG: CmdId = CmdId::wide(group::LONG, super::op::SCAN_CFG_CMD);
    /// `LONG_GROUP.SCAN_REQ_UMAC`.
    pub const SCAN_REQ: CmdId = CmdId::wide(group::LONG, super::op::SCAN_REQ_UMAC);
    /// `LONG_GROUP.SCAN_ABORT_UMAC`.
    pub const SCAN_ABORT: CmdId = CmdId::wide(group::LONG, super::op::SCAN_ABORT_UMAC);
}

/// `FW_CTXT_ACTION_ADD`.
pub const ACTION_ADD: u32 = 1;
/// `FW_CTXT_ACTION_MODIFY`.
pub const ACTION_MODIFY: u32 = 2;
/// `FW_CTXT_ACTION_REMOVE`.
pub const ACTION_REMOVE: u32 = 3;
/// `FW_CTXT_ID_INVALID` and the other unused ids of a list.
pub const INVALID: u32 = 0xffff_ffff;

/// A little-endian writer that fills an array front to back.
#[derive(Debug, Clone, Copy)]
pub struct Writer<const N: usize> {
    b: [u8; N],
    at: usize,
}

impl<const N: usize> Default for Writer<N> {
    fn default() -> Self {
        Self { b: [0; N], at: 0 }
    }
}

impl<const N: usize> Writer<N> {
    /// Append `v`; what does not fit is dropped (the layouts here are
    /// fixed, and [`done`](Self::done) checks in debug builds that they
    /// fill their array).
    #[must_use]
    pub fn bytes(mut self, v: &[u8]) -> Self {
        for (d, s) in self.b.iter_mut().skip(self.at).zip(v) {
            *d = *s;
        }
        self.at += v.len();
        self
    }
    /// Append a byte.
    #[must_use]
    pub fn u8(self, v: u8) -> Self {
        self.bytes(&[v])
    }
    /// Append a 16-bit word.
    #[must_use]
    pub fn u16(self, v: u16) -> Self {
        self.bytes(&v.to_le_bytes())
    }
    /// Append a 32-bit word.
    #[must_use]
    pub fn u32(self, v: u32) -> Self {
        self.bytes(&v.to_le_bytes())
    }
    /// Append a 64-bit word.
    #[must_use]
    pub fn u64(self, v: u64) -> Self {
        self.bytes(&v.to_le_bytes())
    }
    /// Leave `n` bytes zero.
    #[must_use]
    pub const fn zeros(mut self, n: usize) -> Self {
        self.at += n;
        self
    }
    /// The array.
    #[must_use]
    pub fn done(self) -> [u8; N] {
        debug_assert!(self.at == N, "a command of another size");
        self.b
    }
}

/// The 32-bit word at `o`, or `None` beyond the end.
#[must_use]
pub fn word(b: &[u8], o: usize) -> Option<u32> {
    let s = b.get(o..)?.get(..4)?;
    Some(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

/// The 16-bit word at `o`, or `None` beyond the end.
#[must_use]
pub fn half(b: &[u8], o: usize) -> Option<u16> {
    let s = b.get(o..)?.get(..2)?;
    Some(u16::from_le_bytes([s[0], s[1]]))
}

// ---------------------------------------------------------------------
// Start
// ---------------------------------------------------------------------

/// `struct iwl_phy_cfg_cmd_v1`: the radio configuration and the
/// calibrations to run.
#[must_use]
pub fn phy_configuration(phy_cfg: u32, calib: crate::wire::tlv::Calib) -> [u8; 12] {
    Writer::default()
        .u32(phy_cfg)
        .u32(calib.flow_trigger)
        .u32(calib.event_trigger)
        .done()
}

/// `struct iwl_bt_coex_cmd` in network mode (`iwl_mvm_send_bt_init_conf()`):
/// `BT_COEX_NW` with the modules the firmware has (`mplut` only with
/// `IWL_UCODE_TLV_CAPA_BT_MPLUT_SUPPORT`, as `iwl_mvm_is_mplut_supported()`).
#[must_use]
pub fn bt_config(mplut: bool) -> [u8; 8] {
    const NW: u32 = 1;
    const MPLUT_ENABLED: u32 = 1 << 0;
    const SYNC2SCO_ENABLED: u32 = 1 << 2;
    const HIGH_BAND_RET: u32 = 1 << 4;
    let m = if mplut { MPLUT_ENABLED } else { 0 };
    Writer::default()
        .u32(NW)
        .u32(SYNC2SCO_ENABLED | HIGH_BAND_RET | m)
        .done()
}

/// `struct iwl_ltr_config_cmd` with `LTR_CFG_FLAG_FEATURE_ENABLE`
/// (`iwl_mvm_config_ltr()`, when the PCIe link has LTR enabled).
#[must_use]
pub fn ltr_config() -> [u8; 32] {
    Writer::default().u32(1).zeros(28).done()
}

/// `struct temp_report_ths_cmd` with no thresholds
/// (`iwl_mvm_send_temp_report_ths_cmd()` at start).
#[must_use]
pub const fn temperature_thresholds() -> [u8; 20] {
    [0; 20]
}

/// `struct iwl_ctdp_cmd` with `CTDP_CMD_OPERATION_START` at cooling state
/// 0 (`iwl_mvm_ctdp_command()`), where the budget is `max_mw`, the
/// device's maximum (`iwl_mvm_ctdp_get_max_budget()`).
#[must_use]
pub fn ctdp_start(max_mw: u32) -> [u8; 12] {
    Writer::default().u32(1).u32(max_mw).u32(0).done()
}

/// `iwl_mvm_ctdp_get_max_budget()`'s default, for radios without an
/// `hw_rf_id` type of their own (7000, 8000).
pub const CTDP_MAX_BUDGET_MW: u32 = 5550;

/// `struct iwl_device_power_cmd` (`iwl_mvm_power_update_device()`):
/// `DEVICE_POWER_FLAGS_POWER_SAVE_ENA_MSK` unless the device stays awake.
#[must_use]
pub fn device_power(save: bool) -> [u8; 4] {
    Writer::default().u16(u16::from(save)).u16(0).done()
}

/// `struct iwl_mcc_update_cmd`: ask which country's rules apply
/// (`iwl_mvm_update_mcc()`).
#[must_use]
pub fn mcc_update(alpha2: [u8; 2], source: u8) -> [u8; 28] {
    Writer::default()
        .u8(alpha2[1])
        .u8(alpha2[0])
        .u8(source)
        .zeros(25)
        .done()
}
/// `MCC_SOURCE_OLD_FW`.
pub const MCC_SOURCE_OLD_FW: u8 = 0;
/// `MCC_SOURCE_GET_CURRENT`.
pub const MCC_SOURCE_GET_CURRENT: u8 = 0x10;

/// The answer to [`mcc_update`] (`struct iwl_mcc_update_resp_v3`): the
/// country and how many channel words follow at [`Mcc::CHANNELS`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mcc {
    /// `status` (`enum iwl_mcc_update_status`).
    pub status: u32,
    /// The country's letters; `00` when the firmware knows none.
    pub alpha2: [u8; 2],
    /// `n_channels`.
    pub channels: u32,
}

impl Mcc {
    /// Where the channel words start.
    pub const CHANNELS: usize = 20;

    /// Decode the head.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        let mcc = half(b, 4)?;
        let alpha2 = match mcc {
            0 => *b"00",
            m => m.to_be_bytes(),
        };
        Some(Self {
            status: word(b, 0)?,
            alpha2,
            channels: word(b, 16)?,
        })
    }
}

// ---------------------------------------------------------------------
// Smart FIFO
// ---------------------------------------------------------------------

/// Where the smart FIFO is (`enum iwl_sf_state`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fifo {
    /// `SF_INIT_OFF`: not associated.
    Off,
    /// `SF_FULL_ON` for an associated station whose access point sends up
    /// to `streams` streams (0: no HT).
    FullOn {
        /// The peer's receive streams.
        streams: u8,
    },
}

/// `struct iwl_sf_cfg_cmd` (`iwl_mvm_fill_sf_command()`): how long
/// received frames may wait in the device before they are sent up.
#[must_use]
pub fn smart_fifo(state: Fifo) -> [u8; 92] {
    const LONG_DELAY_AGING_TIMER: u32 = 1_000_000;
    const DEFAULT: [[u32; 2]; 5] = [[400, 160]; 5];
    // SF_SCENARIO_*: single unicast, aggregated unicast, multicast, block
    // ack, answers to what we sent (aging timer, idle timer; us).
    const FULL_ON: [[u32; 2]; 5] = [
        [2016, 320],
        [2016, 320],
        [10016, 2016],
        [2016, 320],
        [2016, 320],
    ];
    let (code, watermark, full) = match state {
        Fifo::Off => (3, 8192, DEFAULT),
        Fifo::FullOn { streams } => {
            let w = match streams {
                0 => 4096,
                1 => 6144,
                _ => 8192,
            };
            (1, w, FULL_ON)
        }
    };
    let mut c = Writer::<92>::default().u32(code).u32(4096).u32(watermark);
    for _ in 0..10 {
        c = c.u32(LONG_DELAY_AGING_TIMER);
    }
    for t in full {
        c = c.u32(t[0]).u32(t[1]);
    }
    c.done()
}

// ---------------------------------------------------------------------
// Contexts
// ---------------------------------------------------------------------

/// The band a channel is in, by the firmware's number (`PHY_BAND_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Band {
    /// `PHY_BAND_5`.
    G5,
    /// `PHY_BAND_24`.
    G2,
}

impl Band {
    /// The band of channel `n`.
    #[must_use]
    pub const fn of(n: u8) -> Self {
        if n <= 14 { Band::G2 } else { Band::G5 }
    }
    const fn code(self) -> u8 {
        match self {
            Band::G5 => 0,
            Band::G2 => 1,
        }
    }
}

/// `struct iwl_phy_context_cmd_v1` for PHY context 0 on 20 MHz channel
/// `channel` (`iwl_mvm_phy_ctxt_cmd_data()`): `tx` and `rx` are the valid
/// antennas; both receive chains listen, idle and active, where the radio
/// has them (`iwl_mvm_phy_ctxt_set_rxchain()`).
#[must_use]
pub fn phy_context(action: u32, channel: u8, tx: u8, rx: u8) -> [u8; 36] {
    let chains = rx.count_ones().clamp(1, 2);
    Writer::default()
        .u32(0)
        .u32(action)
        .zeros(8)
        .u8(Band::of(channel).code())
        .u8(channel)
        .u8(0)
        .u8(0)
        .u32(u32::from(tx))
        .u32((u32::from(rx) << 1) | (chains << 10) | (chains << 12))
        .zeros(8)
        .done()
}

/// `struct iwl_binding_cmd_v1`: MAC context 0 on PHY context 0
/// (`iwl_mvm_binding_cmd()`; an empty binding is removed with the MAC
/// still named). The answer is a 32-bit status, 0 on success.
#[must_use]
pub fn binding(action: u32) -> [u8; 24] {
    Writer::default()
        .u32(0)
        .u32(action)
        .u32(0)
        .u32(INVALID)
        .u32(INVALID)
        .u32(0)
        .done()
}

/// `struct iwl_time_quota_cmd` (or `_v1` without `low_latency`): binding 0
/// gets the whole time, or nobody does (`iwl_mvm_update_quotas()`).
/// Returns the bytes and how many of them the layout has.
#[must_use]
pub fn time_quota(bound: bool, low_latency: bool) -> ([u8; 64], usize) {
    const IWL_MVM_MAX_QUOTA: u32 = 128;
    let size = if low_latency { 16 } else { 12 };
    let mut b = [0u8; 64];
    for (i, e) in b.chunks_exact_mut(size).take(4).enumerate() {
        let (id, quota) = if i == 0 && bound {
            (0, IWL_MVM_MAX_QUOTA)
        } else {
            (INVALID, 0)
        };
        e[..4].copy_from_slice(&u32::to_le_bytes(id));
        e[4..8].copy_from_slice(&quota.to_le_bytes());
    }
    (b, size * 4)
}

/// One access category's contention parameters (`struct iwl_ac_qos`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Access {
    /// `cw_min`.
    pub cw_min: u16,
    /// `cw_max`.
    pub cw_max: u16,
    /// `aifsn`.
    pub aifsn: u8,
    /// The transmit opportunity in units of 32 us.
    pub txop: u16,
}

/// The beacon a MAC context's time base comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BeaconTime {
    /// The beacon's timestamp (`sync_tsf`).
    pub tsf: u64,
    /// The device's clock when it arrived (`sync_device_ts`).
    pub device: u32,
    /// Its DTIM count (`sync_dtim_count`).
    pub dtim_count: u8,
}

/// What `MAC_CONTEXT_CMD` says of the one station interface
/// (`iwl_mvm_mac_ctxt_cmd_common()`, `iwl_mvm_mac_ctxt_cmd_sta()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacContext {
    /// Our address.
    pub mac: [u8; 6],
    /// The network's, or broadcast.
    pub bssid: [u8; 6],
    /// The basic rates of the 2.4 GHz CCK kind (bit 0: 1 Mbit/s).
    pub cck: u8,
    /// The basic rates of the OFDM kind (bit 0: 6 Mbit/s).
    pub ofdm: u8,
    /// `use_cts_prot`.
    pub cts_protection: bool,
    /// The HT operation element says others need protection from us.
    pub ht_protection: bool,
    /// `use_short_preamble`.
    pub short_preamble: bool,
    /// `use_short_slot`.
    pub short_slot: bool,
    /// The network has WMM.
    pub qos: bool,
    /// The network is not a plain legacy one.
    pub ht: bool,
    /// The categories, background first, then best effort, video, voice.
    pub access: [Access; 4],
    /// Associated, with the DTIM period known.
    pub time: Option<BeaconTime>,
    /// The beacon interval in TU.
    pub interval: u16,
    /// `dtim_period`.
    pub dtim: u8,
    /// The listen interval in beacons.
    pub listen: u16,
    /// The association id.
    pub aid: u16,
}

impl MacContext {
    /// `sizeof(struct iwl_mac_ctx_cmd)`.
    pub const SIZE: usize = 148;

    /// The rates answers may use (`iwl_mvm_ack_rates()`): the basic rates,
    /// and every mandatory rate below all of them.
    #[must_use]
    pub const fn ack_rates(cck: u8, ofdm: u8) -> (u8, u8) {
        // IWL_RATE_24M_INDEX, _12M_, _6M_ from the first OFDM rate.
        let mut o = ofdm;
        let low = ofdm.trailing_zeros();
        if 4 < low {
            o |= 1 << 4;
        }
        if 2 < low {
            o |= 1 << 2;
        }
        o |= 1;
        let mut c = cck;
        let low = cck.trailing_zeros();
        let mut i = 3;
        while i > 0 {
            if i < low {
                c |= 1 << i;
            }
            i -= 1;
        }
        (c | 1, o)
    }

    /// The command.
    #[must_use]
    pub fn encode(&self, action: u32) -> [u8; Self::SIZE] {
        const FW_MAC_TYPE_BSS_STA: u32 = 5;
        const TGG_PROTECT: u32 = 1 << 3;
        const HT_PROT: u32 = 1 << 23;
        const FAT_PROT: u32 = 1 << 24;
        const SHORT_SLOT: u32 = 1 << 4;
        const SHORT_PREAMBLE: u32 = 1 << 5;
        const FILTER_ACCEPT_GRP: u32 = 1 << 2;
        const FILTER_IN_BEACON: u32 = 1 << 6;
        const UPDATE_EDCA: u32 = 1 << 0;
        const TGN: u32 = 1 << 1;
        let flag = |on: bool, f: u32| if on { f } else { 0 };
        let (cck, ofdm) = Self::ack_rates(self.cck, self.ofdm);
        let mut c = Writer::<{ Self::SIZE }>::default()
            .u32(0)
            .u32(action)
            .u32(FW_MAC_TYPE_BSS_STA)
            .u32(0)
            .bytes(&self.mac)
            .u16(0)
            .bytes(&self.bssid)
            .u16(0)
            .u32(u32::from(cck))
            .u32(u32::from(ofdm))
            .u32(
                flag(self.cts_protection, TGG_PROTECT)
                    | flag(self.ht_protection, HT_PROT | FAT_PROT),
            )
            .u32(flag(self.short_preamble, SHORT_PREAMBLE))
            .u32(flag(self.short_slot, SHORT_SLOT))
            .u32(FILTER_ACCEPT_GRP | flag(self.time.is_none(), FILTER_IN_BEACON))
            .u32(flag(self.qos, UPDATE_EDCA) | flag(self.ht, TGN));
        for (i, a) in self.access.iter().enumerate() {
            c = c
                .u16(a.cw_min)
                .u16(a.cw_max)
                .u8(a.aifsn)
                .u8(1 << i)
                .u16(a.txop.wrapping_mul(32));
        }
        c = c.zeros(8);
        let t = self.time.unwrap_or_default();
        // iwl_mvm_set_fw_dtim_tbtt()
        let to_dtim = u32::from(t.dtim_count) * u32::from(self.interval) * 1024;
        let when = self.time.is_some();
        c.u32(u32::from(when))
            .u32(flag(when, t.device.wrapping_add(to_dtim)))
            .u64(if when {
                t.tsf.wrapping_add(u64::from(to_dtim))
            } else {
                0
            })
            .u32(u32::from(self.interval))
            .u32(0)
            .u32(u32::from(self.interval) * u32::from(self.dtim))
            .u32(0)
            .u32(u32::from(self.listen))
            .u32(u32::from(self.aid))
            .u32(flag(when, t.device))
            .zeros(MAC_UNION - MAC_STA)
            .done()
    }
}

/// `sizeof(struct iwl_mac_data_sta)` and of the largest member of the union
/// it is in (`struct iwl_mac_data_p2p_sta`).
const MAC_STA: usize = 44;
const MAC_UNION: usize = 48;

// ---------------------------------------------------------------------
// Time events
// ---------------------------------------------------------------------

/// `TE_BSS_STA_AGGRESSIVE_ASSOC`.
const TE_BSS_STA_AGGRESSIVE_ASSOC: u32 = 0;

/// `struct iwl_time_event_cmd` that asks for `duration` TU of the channel
/// from now on, within `max_delay` TU (`iwl_mvm_protect_session()`).
#[must_use]
pub fn time_event_add(duration: u32, max_delay: u32) -> [u8; 36] {
    const HOST_EVENT_START: u16 = 1 << 0;
    const HOST_EVENT_END: u16 = 1 << 1;
    const START_IMMEDIATELY: u16 = 1 << 11;
    Writer::default()
        .u32(0)
        .u32(ACTION_ADD)
        .u32(TE_BSS_STA_AGGRESSIVE_ASSOC)
        .u32(0)
        .u32(max_delay)
        .u32(0)
        .u32(1)
        .u32(duration)
        .u8(1)
        .u8(0)
        .u16(HOST_EVENT_START | HOST_EVENT_END | START_IMMEDIATELY)
        .done()
}

/// The same command removing event `uid` (`iwl_mvm_remove_time_event()`).
#[must_use]
pub fn time_event_remove(uid: u32) -> [u8; 36] {
    Writer::default()
        .u32(0)
        .u32(ACTION_REMOVE)
        .u32(uid)
        .zeros(24)
        .done()
}

/// `struct iwl_time_event_notif`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeEvent {
    /// The event.
    pub unique_id: u32,
    /// `TE_V2_NOTIF_HOST_EVENT_START` (1) or `_END` (2).
    pub action: u32,
    /// Nonzero when it was scheduled.
    pub status: u32,
}

impl TimeEvent {
    /// Decode.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        Some(Self {
            unique_id: word(b, 8)?,
            action: word(b, 16)?,
            status: word(b, 20)?,
        })
    }
}

// ---------------------------------------------------------------------
// Stations and keys
// ---------------------------------------------------------------------

/// `IWL_STA_LINK`, `IWL_STA_AUX_ACTIVITY` (`enum iwl_sta_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StaKind {
    /// The access point.
    Link,
    /// The device's own station for scans.
    Aux,
}

/// `MAC_INDEX_AUX`: the MAC the auxiliary station belongs to.
pub const MAC_INDEX_AUX: u32 = 4;
/// `STA_MODIFY_TID_DISABLE_TX`.
pub const STA_MODIFY_TID_DISABLE_TX: u8 = 1 << 1;
/// `STA_MODIFY_UAPSD_ACS`.
pub const STA_MODIFY_UAPSD_ACS: u8 = 1 << 2;
/// `STA_MODIFY_ADD_BA_TID`.
pub const STA_MODIFY_ADD_BA_TID: u8 = 1 << 3;
/// `STA_MODIFY_REMOVE_BA_TID`.
pub const STA_MODIFY_REMOVE_BA_TID: u8 = 1 << 4;
/// `STA_MODIFY_QUEUES`.
pub const STA_MODIFY_QUEUES: u8 = 1 << 7;
/// `STA_FLG_DRAIN_FLOW`.
pub const STA_FLG_DRAIN_FLOW: u32 = 1 << 12;
/// `STA_FLG_RTS_MIMO_PROT`.
pub const STA_FLG_RTS_MIMO_PROT: u32 = 1 << 17;
/// `STA_FLG_MAX_AGG_SIZE_SHIFT` and mask.
pub const STA_FLG_MAX_AGG_SIZE: (u32, u32) = (19, 0xf << 19);
/// `STA_FLG_AGG_MPDU_DENS_SHIFT` and mask.
pub const STA_FLG_AGG_MPDU_DENS: (u32, u32) = (23, 7 << 23);
/// `STA_FLG_FAT_EN_MSK`.
pub const STA_FLG_FAT_EN_MSK: u32 = 3 << 26;
/// `STA_FLG_MIMO_EN_MIMO2` and the field's mask.
pub const STA_FLG_MIMO_EN: (u32, u32) = (1 << 28, 3 << 28);

/// `struct iwl_mvm_add_sta_cmd` (48 bytes). The answer's low byte is
/// [`ADD_STA_SUCCESS`](Self::SUCCESS) or what went wrong.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AddSta {
    /// Change the station instead of adding it.
    pub modify: bool,
    /// `mac_id_n_color`.
    pub mac_id: u32,
    /// Its address.
    pub addr: [u8; 6],
    /// `sta_id`.
    pub sta: u8,
    /// `modify_mask`: `STA_MODIFY_*`.
    pub mask: u8,
    /// `station_flags`.
    pub flags: u32,
    /// `station_flags_msk`.
    pub flags_mask: u32,
    /// The TID whose block ack session starts or ends, with its start.
    pub ba: Ba,
    /// What it is; with [`typed`](Self::typed), `IWL_UCODE_TLV_API_STA_TYPE`.
    pub kind: StaKind,
    /// The firmware has `station_type`.
    pub typed: bool,
    /// The association id, once associated.
    pub aid: u16,
    /// The queues that send to it.
    pub queues: u32,
}

/// The block ack part of [`AddSta`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ba {
    /// No change.
    Keep,
    /// A session starts.
    Start {
        /// The TID.
        tid: u8,
        /// The first sequence number.
        ssn: u16,
        /// Frames the window holds.
        window: u16,
    },
    /// The session of this TID ends.
    Stop(u8),
}

impl AddSta {
    /// `sizeof(struct iwl_mvm_add_sta_cmd)`.
    pub const SIZE: usize = 48;
    /// `ADD_STA_SUCCESS`.
    pub const SUCCESS: u32 = 1;
    /// `ADD_STA_IMMEDIATE_BA_FAILURE`.
    pub const BA_FAILURE: u32 = 4;
    /// `IWL_ADD_STA_STATUS_MASK`.
    pub const STATUS: u32 = 0xff;

    /// The command.
    #[must_use]
    pub fn encode(&self) -> [u8; Self::SIZE] {
        let (add, remove, ssn, window) = match self.ba {
            Ba::Keep => (0, 0, 0, 0),
            Ba::Start { tid, ssn, window } => (tid, 0, ssn, window),
            Ba::Stop(tid) => (0, tid, 0, 0),
        };
        let kind = match self.kind {
            StaKind::Link => 0,
            StaKind::Aux => 4,
        };
        Writer::default()
            .u8(u8::from(self.modify))
            .u8(0)
            // No aggregation from us on any TID (tid_disable_agg).
            .u16(0xffff)
            .u32(self.mac_id)
            .bytes(&self.addr)
            .u16(0)
            .u8(self.sta)
            .u8(self.mask)
            .u16(0)
            .u32(self.flags)
            .u32(self.flags_mask)
            .u8(add)
            .u8(remove)
            .u16(ssn)
            .u16(0)
            .u8(0)
            .u8(if self.typed { kind } else { 0 })
            .u16(self.aid)
            .u16(0)
            .u32(self.queues)
            .u16(window)
            // sp_length (128: no service period limit), uapsd_acs.
            .u8(if self.mask & STA_MODIFY_UAPSD_ACS != 0 {
                128
            } else {
                0
            })
            .u8(0)
            .done()
    }
}

/// `struct iwl_mvm_rm_sta_cmd`.
#[must_use]
pub fn remove_sta(sta: u8) -> [u8; 4] {
    [sta, 0, 0, 0]
}

/// `struct iwl_tx_path_flush_cmd_v1` (`iwl_mvm_flush_tx_path()`): drop
/// what these queues hold.
#[must_use]
pub fn flush_queues(queues: u32) -> [u8; 8] {
    const DUMP_TX_FIFO_FLUSH: u16 = 1 << 1;
    Writer::default()
        .u32(queues)
        .u16(DUMP_TX_FIFO_FLUSH)
        .u16(0)
        .done()
}

/// A CCMP key for the device (`iwl_mvm_send_sta_key()`).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct StaKey {
    /// The station it is for.
    pub sta: u8,
    /// `key_offset`: the slot in the device's table.
    pub slot: u8,
    /// The key id in the frames.
    pub id: u8,
    /// A group key.
    pub group: bool,
    /// The station protects management frames.
    pub mfp: bool,
    /// The key itself.
    pub key: [u8; 16],
    /// The number of the last frame received with it.
    pub pn: u64,
}

impl core::fmt::Debug for StaKey {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("StaKey")
            .field("sta", &self.sta)
            .field("slot", &self.slot)
            .field("id", &self.id)
            .field("group", &self.group)
            .finish_non_exhaustive()
    }
}

/// `STA_KEY_FLG_CCM`.
const STA_KEY_FLG_CCM: u16 = 2;
/// `STA_KEY_FLG_WEP_KEY_MAP`.
const STA_KEY_FLG_WEP_KEY_MAP: u16 = 1 << 3;
/// `STA_KEY_FLG_KEYID_POS`.
const STA_KEY_FLG_KEYID_POS: u16 = 8;
/// `STA_KEY_NOT_VALID`.
const STA_KEY_NOT_VALID: u16 = 1 << 11;
/// `STA_KEY_MULTICAST`.
const STA_KEY_MULTICAST: u16 = 1 << 14;
/// `STA_KEY_MFP`.
const STA_KEY_MFP: u16 = 1 << 15;

impl StaKey {
    /// The command: `struct iwl_mvm_add_sta_key_cmd_v1` (64 bytes), or
    /// `struct iwl_mvm_add_sta_key_cmd` (76) with
    /// `IWL_UCODE_TLV_API_TKIP_MIC_KEYS` (`mic_keys`).
    #[must_use]
    pub fn encode(&self, mic_keys: bool) -> ([u8; 76], usize) {
        let mut flags = STA_KEY_FLG_CCM
            | STA_KEY_FLG_WEP_KEY_MAP
            | (u16::from(self.id & 3) << STA_KEY_FLG_KEYID_POS);
        if self.group {
            flags |= STA_KEY_MULTICAST;
        }
        if self.mfp {
            flags |= STA_KEY_MFP;
        }
        let b = Writer::<76>::default()
            .u8(self.sta)
            .u8(self.slot)
            .u16(flags)
            .bytes(&self.key)
            .zeros(16)
            .bytes(&rx_pn(self.pn))
            // The TKIP parts of either layout, and in the longer one our
            // own number, which this op mode writes into every frame.
            .zeros(24)
            .done();
        (b, if mic_keys { 76 } else { 64 })
    }

    /// The same command taking slot `slot` away
    /// (`__iwl_mvm_remove_sta_key()`).
    #[must_use]
    pub fn remove(sta: u8, slot: u8, id: u8, group: bool, mic_keys: bool) -> ([u8; 76], usize) {
        // STA_KEY_FLG_NO_ENC (0) with the key id.
        let flags = (u16::from(id & 3) << STA_KEY_FLG_KEYID_POS)
            | STA_KEY_FLG_WEP_KEY_MAP
            | STA_KEY_NOT_VALID
            | if group { STA_KEY_MULTICAST } else { 0 };
        let b = Writer::<76>::default()
            .u8(sta)
            .u8(slot)
            .u16(flags)
            .zeros(72)
            .done();
        (b, if mic_keys { 76 } else { 64 })
    }
}

/// `rx_secur_seq_cnt` of a CCMP key as `iwl_mvm_send_sta_key()` lays it
/// out: `seq.ccmp.pn` (the number's highest byte first) with "a hole at
/// 2/3".
fn rx_pn(pn: u64) -> [u8; 16] {
    let p = pn.to_be_bytes();
    let mut b = [0u8; 16];
    b[..2].copy_from_slice(&p[2..4]);
    b[4..8].copy_from_slice(&p[4..8]);
    b
}

/// `struct iwl_mvm_mgmt_mcast_key_cmd_v1`: the key that protects group
/// management frames (`iwl_mvm_send_sta_igtk()`); `None` takes key `id`
/// away.
#[must_use]
pub fn group_management_key(sta: u8, id: u8, key: Option<(&[u8; 16], u64)>) -> [u8; 68] {
    let (ctrl, key, pn) = match key {
        Some((k, pn)) => (u32::from(STA_KEY_FLG_CCM), *k, pn),
        None => (u32::from(STA_KEY_NOT_VALID), [0; 16], 0),
    };
    Writer::default()
        .u32(ctrl)
        .bytes(&key)
        // K1 and K2: unused.
        .zeros(32)
        .u32(u32::from(id))
        .u32(u32::from(sta))
        .u64(pn)
        .done()
}

// ---------------------------------------------------------------------
// Power
// ---------------------------------------------------------------------

/// `struct iwl_mac_power_cmd` of MAC 0 (`iwl_mvm_power_build_cmd()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacPower {
    /// The device may sleep at all (`!ps_disabled`).
    pub device: bool,
    /// The station sleeps between beacons (`cfg.ps` and `pm_enabled`).
    pub sleep: bool,
    /// The beacon interval in TU.
    pub interval: u16,
    /// The DTIM period.
    pub dtim: u8,
    /// The beacons come at 1 or 6 Mbit/s, low enough for the low-power
    /// receiver.
    pub slow_beacons: bool,
}

impl MacPower {
    /// The command.
    #[must_use]
    pub fn encode(&self) -> [u8; 40] {
        const POWER_SAVE_ENA: u16 = 1 << 0;
        const POWER_MANAGEMENT_ENA: u16 = 1 << 1;
        const LPRX_ENA: u16 = 1 << 11;
        const UAPSD_MISBEHAVING_ENA: u16 = 1 << 12;
        const POWER_KEEP_ALIVE_PERIOD_SEC: u32 = 25;
        const POWER_LPRX_RSSI_THRESHOLD: u8 = 75;
        const PS_TIMEOUT: u32 = 100_000;
        const UAPSD_TIMEOUT: u32 = 50_000;
        let us = 3 * u32::from(self.dtim) * u32::from(self.interval) * 1024;
        let keep = us.div_ceil(1_000_000).max(POWER_KEEP_ALIVE_PERIOD_SEC);
        let sleep = self.device && self.sleep;
        let lprx = sleep && self.slow_beacons;
        let mut flags = 0;
        if self.device {
            flags |= POWER_SAVE_ENA;
        }
        if sleep {
            flags |= POWER_MANAGEMENT_ENA | UAPSD_MISBEHAVING_ENA;
        }
        if lprx {
            flags |= LPRX_ENA;
        }
        let on = |v: u32| if sleep { v } else { 0 };
        let small = |v: u8| if sleep { v } else { 0 };
        Writer::default()
            .u32(0)
            .u16(flags)
            .u16(keep as u16)
            .u32(on(PS_TIMEOUT))
            .u32(on(PS_TIMEOUT))
            .u32(on(UAPSD_TIMEOUT))
            .u32(on(UAPSD_TIMEOUT))
            .u8(if lprx { POWER_LPRX_RSSI_THRESHOLD } else { 0 })
            .u8(0)
            .u16(0)
            .u16(0)
            .u8(0)
            .u8(0)
            .u8(0)
            .u8(0)
            // IWL_MVM_PS_HEAVY_*: when unscheduled delivery stops.
            .u8(small(20))
            .u8(small(8))
            .u8(small(50))
            .u8(small(50))
            .u8(0)
            .u8(0)
            .done()
    }
}

/// `struct iwl_beacon_filter_cmd`: which beacons the device keeps to
/// itself (`iwl_mvm_enable_beacon_filter()`,
/// `iwl_mvm_disable_beacon_filter()`); `abort` lets it stop listening to a
/// beacon that says nothing new (`ba_enabled`, while the station sleeps).
/// The last four words exist with `IWL_UCODE_TLV_API_BEACON_FILTER_V4`.
#[must_use]
pub fn beacon_filter(on: bool, abort: bool, v4: bool) -> ([u8; 60], usize) {
    let size = if v4 { 60 } else { 44 };
    if !on {
        return ([0; 60], size);
    }
    let b = Writer::default()
        .u32(5)
        .u32(1)
        .u32(72)
        .u32(112)
        .u32(1)
        .u32(5)
        .u32(1)
        .u32(0)
        .u32(0)
        .u32(6)
        .u32(u32::from(abort))
        // bf_threshold_absolute_low and _high stay off.
        .zeros(16)
        .done();
    (b, size)
}

/// `struct iwl_statistics_cmd` (`iwl_mvm_request_statistics()`).
#[must_use]
pub fn statistics(clear: bool) -> [u8; 4] {
    u32::from(clear).to_le_bytes()
}

/// `struct iwl_missed_beacons_notif`: what the device says while the
/// access point is silent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MissedBeacons {
    /// Beacons missed in a row since anything was received.
    pub since_rx: u32,
    /// Beacons missed in a row.
    pub consecutive: u32,
}

impl MissedBeacons {
    /// Decode.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        Some(Self {
            since_rx: word(b, 4)?,
            consecutive: word(b, 8)?,
        })
    }

    /// The access point is gone (`iwl_mvm_rx_missed_beacons_notif()`:
    /// `iwl_mvm_connection_loss()`).
    #[must_use]
    pub const fn lost(&self) -> bool {
        self.consecutive >= 19 && self.since_rx >= 6
    }
    /// Time to ask it whether it is there (`ieee80211_beacon_loss()`).
    #[must_use]
    pub const fn doubtful(&self) -> bool {
        self.consecutive < 19 && self.since_rx > 8
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_command_fills_its_structure() {
        // `done` asserts the size of each.
        let calib = crate::wire::tlv::Calib::default();
        assert_eq!(phy_configuration(1, calib)[0], 1);
        assert_eq!(bt_config(true), [1, 0, 0, 0, 0x15, 0, 0, 0]);
        assert_eq!(ltr_config()[0], 1);
        assert_eq!(ctdp_start(0x1234)[4..6], [0x34, 0x12]);
        assert_eq!(mcc_update(*b"ZZ", MCC_SOURCE_GET_CURRENT)[..3], *b"ZZ\x10");
        let _ = smart_fifo(Fifo::Off);
        let _ = smart_fifo(Fifo::FullOn { streams: 2 });
        let _ = binding(ACTION_ADD);
        let _ = time_event_remove(7);
        let _ = group_management_key(0, 4, None);
        let _ = beacon_filter(true, true, true);
        let p = phy_context(ACTION_ADD, 36, 3, 3);
        assert_eq!(p[16..20], [0, 36, 0, 0]);
        assert_eq!(word(&p, 24), Some(6 | 2 << 10 | 2 << 12));
        assert_eq!(phy_context(ACTION_ADD, 11, 3, 3)[16], 1);
    }

    #[test]
    fn a_silent_access_point_is_asked_before_it_is_given_up() {
        let m = |since_rx, consecutive| MissedBeacons {
            since_rx,
            consecutive,
        };
        assert!(!m(8, 8).doubtful());
        assert!(m(9, 9).doubtful());
        assert!(m(19, 19).lost());
        // It still sends: the beacons alone are not heard.
        assert!(!m(2, 30).lost());
    }

    #[test]
    fn ack_rates_add_the_mandatory_ones_below() {
        // 5.5 and 11 basic: 1 and 2 are needed as well.
        assert_eq!(MacContext::ack_rates(0b1100, 0), (0b1111, 0b0001_0101));
        // 6, 12, 24 basic.
        assert_eq!(MacContext::ack_rates(0, 0b0001_0101).1, 0b0001_0101);
        assert_eq!(MacContext::ack_rates(1, 0b0001_0000).1, 0b0001_0101);
    }

    #[test]
    fn a_mac_context_has_its_time_only_once_associated() {
        let mut m = MacContext {
            mac: [2; 6],
            bssid: [3; 6],
            cck: 0xf,
            ofdm: 0x15,
            cts_protection: false,
            ht_protection: true,
            short_preamble: true,
            short_slot: true,
            qos: true,
            ht: true,
            access: [Access {
                cw_min: 15,
                cw_max: 1023,
                aifsn: 3,
                txop: 2,
            }; 4],
            time: None,
            interval: 100,
            dtim: 2,
            listen: 10,
            aid: 1,
        };
        let b = m.encode(ACTION_MODIFY);
        assert_eq!(word(&b, 52), Some(0x44));
        assert_eq!(b[65], 1 << 0);
        assert_eq!(half(&b, 66), Some(64));
        assert_eq!(word(&b, 100), Some(0));
        m.time = Some(BeaconTime {
            tsf: 1000,
            device: 50,
            dtim_count: 1,
        });
        let b = m.encode(ACTION_MODIFY);
        assert_eq!(word(&b, 52), Some(0x4));
        assert_eq!(word(&b, 100), Some(1));
        assert_eq!(word(&b, 104), Some(50 + 102_400));
        assert_eq!(word(&b, 108), Some(1000 + 102_400));
        assert_eq!(word(&b, 124), Some(200));
        assert_eq!(word(&b, 140), Some(50));
    }

    #[test]
    fn keys() {
        let k = StaKey {
            sta: 0,
            slot: 1,
            id: 2,
            group: true,
            mfp: true,
            key: [7; 16],
            pn: 0x0605_0403_0201,
        };
        let (b, n) = k.encode(false);
        assert_eq!(n, 64);
        assert_eq!(half(&b, 2), Some(0xC000 | 0x200 | 0x8 | 2));
        assert_eq!(b[4..20], [7; 16]);
        assert_eq!(b[36..44], [6, 5, 0, 0, 4, 3, 2, 1]);
        let (b, n) = StaKey::remove(0, 1, 2, true, true);
        assert_eq!((n, half(&b, 2)), (76, Some(0x4000 | 0x800 | 0x200 | 8)));
    }
}
