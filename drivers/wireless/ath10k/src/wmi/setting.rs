//! Typed parameter namespaces for PDEV, VDEV, STA power save and peers.
//! linux: ath10k/wmi-tlv.h, ath10k/wmi.h and ath10k/wmi-tlv.c.

use super::{
    PARAM, checked_vdev,
    ids::{cmd, tag},
    peer::Peer,
    single,
};
use crate::Result;

/// PDEV_SET_PARAM selectors for the integrated radio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Radio {
    /// WMI_TLV_PDEV_PARAM_TX_CHAIN_MASK.
    TxChains = 1,
    /// WMI_TLV_PDEV_PARAM_RX_CHAIN_MASK.
    RxChains = 2,
    /// WMI_TLV_PDEV_PARAM_TXPOWER_LIMIT2G.
    Limit2 = 3,
    /// WMI_TLV_PDEV_PARAM_TXPOWER_LIMIT5G.
    Limit5 = 4,
    /// WMI_TLV_PDEV_PARAM_DYNAMIC_BW.
    DynamicWidth = 10,
    /// WMI_TLV_PDEV_PARAM_DSLEEP_ENABLE.
    DeepSleep = 25,
    /// WMI_TLV_PDEV_PARAM_PDEV_STATS_UPDATE_PERIOD.
    RadioStats = 30,
    /// WMI_TLV_PDEV_PARAM_VDEV_STATS_UPDATE_PERIOD.
    VdevStats = 31,
    /// WMI_TLV_PDEV_PARAM_PEER_STATS_UPDATE_PERIOD.
    PeerStats = 32,
    /// WMI_TLV_PDEV_PARAM_PMF_QOS: one has the hardware mark protected unicast management
    /// frames in their CCMP nonce, as 802.11 demands. Without it neither side can open those of
    /// the other. Linux sets it at each start. This driver does not set it by itself.
    ProtectAction = 34,
    /// WMI_TLV_PDEV_PARAM_ARP_AC_OVERRIDE.
    ArpAccess = 35,
    /// WMI_TLV_PDEV_PARAM_ANI_ENABLE.
    Ani = 37,
    /// WMI_TLV_PDEV_PARAM_DYNTXCHAIN.
    DynamicChains = 42,
    /// WMI_TLV_PDEV_PARAM_IDLE_PS_CONFIG.
    IdlePowerSave = 44,
    /// WMI_TLV_PDEV_PARAM_POWER_GATING_SLEEP.
    PowerGate = 45,
    /// WMI_TLV_PDEV_PARAM_RFKILL_ENABLE.
    RadioDisabled = 46,
    /// WMI_TLV_PDEV_PARAM_BURST_DUR.
    BurstTime = 47,
    /// WMI_TLV_PDEV_PARAM_BURST_ENABLE.
    Burst = 48,
    /// WMI_TLV_PDEV_PARAM_LOW_POWER_RF_ENABLE.
    LowPower = 50,
    /// WMI_TLV_PDEV_PARAM_POWER_COLLAPSE_ENABLE.
    Collapse = 53,
}
/// VDEV_SET_PARAM selectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Vdev {
    /// WMI_TLV_VDEV_PARAM_RTS_THRESHOLD.
    Rts = 1,
    /// WMI_TLV_VDEV_PARAM_FRAGMENTATION_THRESHOLD.
    Fragment = 2,
    /// WMI_TLV_VDEV_PARAM_BEACON_INTERVAL.
    Beacon = 3,
    /// WMI_TLV_VDEV_PARAM_LISTEN_INTERVAL.
    Listen = 4,
    /// WMI_TLV_VDEV_PARAM_MULTICAST_RATE.
    Multicast = 5,
    /// WMI_TLV_VDEV_PARAM_MGMT_TX_RATE.
    ManagementTx = 6,
    /// WMI_TLV_VDEV_PARAM_SLOT_TIME.
    Slot = 7,
    /// WMI_TLV_VDEV_PARAM_PREAMBLE.
    Preamble = 8,
    /// WMI_TLV_VDEV_PARAM_DTIM_PERIOD.
    Dtim = 13,
    /// WMI_TLV_VDEV_PARAM_BMISS_COUNT_MAX.
    Miss = 17,
    /// WMI_TLV_VDEV_PARAM_BMISS_FIRST_BCNT.
    MissFirst = 18,
    /// WMI_TLV_VDEV_PARAM_BMISS_FINAL_BCNT.
    MissFinal = 19,
    /// WMI_TLV_VDEV_PARAM_FEATURE_WMM.
    Wmm = 20,
    /// WMI_TLV_VDEV_PARAM_DISABLE_HTPROTECTION.
    DisableHtProtection = 23,
    /// WMI_TLV_VDEV_PARAM_MGMT_RATE.
    Management = 25,
    /// WMI_TLV_VDEV_PARAM_PROTECTION_MODE.
    Protection = 26,
    /// WMI_TLV_VDEV_PARAM_FIXED_RATE.
    FixedRate = 27,
    /// WMI_TLV_VDEV_PARAM_SGI.
    ShortGuard = 28,
    /// WMI_TLV_VDEV_PARAM_LDPC.
    Ldpc = 29,
    /// WMI_TLV_VDEV_PARAM_TX_STBC.
    TxStbc = 30,
    /// WMI_TLV_VDEV_PARAM_RX_STBC.
    RxStbc = 31,
    /// WMI_TLV_VDEV_PARAM_INTRA_BSS_FWD.
    Forward = 32,
    /// WMI_TLV_VDEV_PARAM_NSS.
    Streams = 34,
    /// WMI_TLV_VDEV_PARAM_BCAST_DATA_RATE.
    Broadcast = 35,
    /// WMI_TLV_VDEV_PARAM_MCAST_DATA_RATE.
    MulticastData = 36,
    /// WMI_TLV_VDEV_PARAM_AP_KEEPALIVE_MIN_IDLE_INACTIVE_TIME_SECS.
    KeepaliveMin = 40,
    /// WMI_TLV_VDEV_PARAM_AP_KEEPALIVE_MAX_IDLE_INACTIVE_TIME_SECS.
    KeepaliveMax = 41,
    /// WMI_TLV_VDEV_PARAM_AP_KEEPALIVE_MAX_UNRESPONSIVE_TIME_SECS.
    KeepaliveAbsent = 42,
    /// WMI_TLV_VDEV_PARAM_ENABLE_RTSCTS.
    RtsCts = 44,
    /// WMI_TLV_VDEV_PARAM_TXBF.
    Beamform = 45,
    /// WMI_TLV_VDEV_PARAM_PACKET_POWERSAVE.
    PacketPowerSave = 46,
    /// WMI_TLV_VDEV_PARAM_TX_ENCAP_TYPE.
    Encapsulation = 48,
    /// WMI_TLV_VDEV_PARAM_DTIM_POLICY.
    DtimPolicy = 71,
}
/// PEER_SET_PARAM selectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Remote {
    /// WMI_TLV_PEER_SMPS_STATE.
    PowerSave = 1,
    /// WMI_TLV_PEER_AMPDU.
    Ampdu = 2,
    /// WMI_TLV_PEER_AUTHORIZE.
    Authorize = 3,
    /// WMI_TLV_PEER_CHAN_WIDTH.
    Width = 4,
    /// WMI_TLV_PEER_NSS.
    Streams = 5,
    /// WMI_TLV_PEER_USE_4ADDR.
    FourAddress = 6,
    /// WMI_TLV_PEER_MEMBERSHIP.
    Membership = 7,
    /// WMI_TLV_PEER_USERPOS.
    UserPosition = 8,
    /// WMI_TLV_PEER_TX_FAIL_CNT_THR.
    TxFailure = 10,
    /// WMI_TLV_PEER_PHYMODE.
    Phy = 13,
}

/// STA_POWERSAVE_PARAM selectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Station {
    /// Wake policy when data is buffered.
    Rx = 0,
    /// TX threshold before wake.
    Tx = 1,
    /// Maximum number of PS-POLLs.
    Poll = 2,
    /// Idle timer.
    Idle = 3,
    /// U-APSD access categories.
    Uapsd = 4,
}

/// AP_PS_PEER_PARAM selectors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Client {
    /// U-APSD delivery and trigger mask.
    Uapsd = 0,
    /// Maximum service period.
    Service = 1,
    /// Idle timeout.
    Age = 2,
}

/// One firmware parameter. Values are in the units of the selected
/// namespace. The host owns the negotiated settings and regulatory policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Setting {
    /// Physical interface.
    Radio(Radio, u32),
    /// Virtual interface.
    Interface(u8, Vdev, u32),
    /// Remote peer.
    Peer(Peer, Remote, u32),
    /// Station power save on or off.
    Sleep(u8, bool),
    /// Station power-save tuning.
    Station(u8, Station, u32),
    /// AP client power-save tuning.
    Client(Peer, Client, u32),
}
impl Setting {
    /// Encode the target-specific structure and selector.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        match self {
            Self::Radio(p, v) => {
                if matches!(p, Radio::TxChains | Radio::RxChains) && !(1..=7).contains(&v) {
                    return Err(PARAM);
                }
                single(
                    out,
                    cmd::PDEV_SET_PARAM,
                    tag::PDEV_SET_PARAM_CMD,
                    &[0, p as u32, v],
                )
            }
            Self::Interface(i, p, v) => {
                if p == Vdev::Streams && !(1..=4).contains(&v) {
                    return Err(PARAM);
                }
                single(
                    out,
                    cmd::VDEV_SET_PARAM,
                    tag::VDEV_SET_PARAM_CMD,
                    &[checked_vdev(i)?, p as u32, v],
                )
            }
            Self::Sleep(i, on) => single(
                out,
                cmd::STA_POWERSAVE_MODE,
                tag::STA_POWERSAVE_MODE_CMD,
                &[checked_vdev(i)?, on.into()],
            ),
            Self::Station(i, p, v) => single(
                out,
                cmd::STA_POWERSAVE_PARAM,
                tag::STA_POWERSAVE_PARAM_CMD,
                &[checked_vdev(i)?, p as u32, v],
            ),
            Self::Peer(peer, p, v) => {
                if p == Remote::Authorize && v > 1 || p == Remote::Streams && !(1..=4).contains(&v)
                {
                    return Err(PARAM);
                }
                let [i, lo, hi] = peer.words()?;
                single(
                    out,
                    cmd::PEER_SET_PARAM,
                    tag::PEER_SET_PARAM_CMD,
                    &[i, lo, hi, p as u32, v],
                )
            }
            Self::Client(peer, p, v) => {
                let [i, lo, hi] = peer.words()?;
                single(
                    out,
                    cmd::AP_PS_PEER_PARAM,
                    tag::AP_PS_PEER_CMD,
                    &[i, lo, hi, p as u32, v],
                )
            }
        }
    }
}
