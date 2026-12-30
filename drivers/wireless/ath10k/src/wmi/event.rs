//! Typed WMI events, including optional asynchronous notifications.
//!
//! linux: ath10k/wmi-tlv.c `ath10k_wmi_tlv_op_rx` and its pull helpers.
//! Qualcomm fw-api/fw/wmi_unified.h, VDEV_INSTALL_KEY_COMPLETE and
//! PEER_ASSOC_CONF.
use super::{
    Message,
    ids::{id, tag},
    init::INTERFACES,
    mac, mgmt,
    peer::Peer,
    scan,
};
use crate::{Result, error::PROTOCOL};
use eth::MacAddr;
use hw::ByteSource;

pub(super) fn vdev(v: &[u8]) -> Result<u8> {
    let n = v.u32_at(0);
    if n >= INTERFACES {
        return Err(PROTOCOL);
    }
    Ok(n as u8)
}
fn peer(v: &[u8]) -> Result<Peer> {
    Ok(Peer {
        vdev: vdev(v)?,
        mac: mac(&v[4..]),
    })
}

/// A target scan event with original prefixed identifiers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scan {
    /// Event bit.
    pub event: u32,
    /// Completion reason, zero for normal completion.
    pub reason: u32,
    /// Current channel in MHz.
    pub frequency: u32,
    /// Requestor ID.
    pub owner: u32,
    /// Scan ID.
    pub scan: u32,
    /// Host interface.
    pub vdev: u32,
}
impl Scan {
    /// STARTED, including a restarted scan.
    #[must_use]
    pub const fn started(self) -> bool {
        self.event & (1 | 1 << 7) != 0
    }
    /// COMPLETED, DEQUEUED or START_FAILED.
    #[must_use]
    pub const fn ended(self) -> bool {
        self.event & (1 << 1 | 1 << 4 | 1 << 6) != 0
    }
    /// Match the complete scan identity.
    #[must_use]
    pub fn matches(self, id: scan::Id) -> bool {
        id.words()
            .is_ok_and(|v| [self.scan, self.owner, self.vdev] == v)
    }
}

/// Channel survey counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Survey {
    /// Target status.
    pub error: u32,
    /// Frequency in MHz.
    pub frequency: u32,
    /// Measurement phase.
    pub flags: u32,
    /// Measured noise.
    pub noise: i32,
    /// RX_CLEAR cycles.
    pub busy: u32,
    /// Total cycles.
    pub cycles: u32,
    /// MAC clock, if supplied by the extended event.
    pub mhz: Option<u32>,
}

/// A queue flow-control request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pause {
    /// WMI_TLV_TX_PAUSE_ID.
    pub reason: u32,
    /// Stop when true, wake when false.
    pub stop: bool,
    /// Affected virtual devices.
    pub interfaces: u32,
    /// Peer ID.
    pub peer: u32,
    /// Affected traffic IDs.
    pub tids: u32,
}

/// Wake-on-wireless notification. Use [`super::wake::Report`] on the
/// original WMI message to read optional packet or event data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Wake {
    /// Target vdev, possibly global.
    pub vdev: u32,
    /// Event flags.
    pub flags: u32,
    /// Firmware reason.
    pub reason: u32,
    /// Number of additional bytes reported by firmware.
    pub length: u32,
}

impl Wake {
    pub(super) fn decode(v: &[u8]) -> Result<Self> {
        if v.len() < 16 {
            return Err(PROTOCOL);
        }
        Ok(Self {
            vdev: v.u32_at(0),
            flags: v.u32_at(4),
            reason: v.u32_at(8),
            length: v.u32_at(12),
        })
    }
}

pub(super) fn refresh(v: &[u8]) -> Result<super::offload::Refresh> {
    if v.len() < 20 {
        return Err(PROTOCOL);
    }
    Ok(super::offload::Refresh {
        vdev: vdev(v)?,
        flags: v.u32_at(4),
        count: v.u32_at(8),
        replay: v.u64_at(12),
    })
}

/// One event after removing the HTC header and any credit trailer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<'a> {
    /// Wi-Fi Aware service discovery.
    Nan(super::nan::Event<'a>),
    /// Wi-Fi Aware data path negotiation.
    Path(super::ndp::Event<'a>),
    /// Regulatory database or country change report.
    Country(super::regulatory::Country<'a>),
    /// Advisory IEEE 802.11d discovery.
    Discovered([u8; 3]),
    /// Channel exclusions due to cellular coexistence.
    Avoidance(super::regulatory::Avoidance<'a>),
    /// Current SAR limits.
    Limits(super::regulatory::Limits<'a>),
    /// SAR v2 application result. Zero means success.
    Sar2(u32),
    /// PHY reports including on-channel spectral measurements.
    Phy(super::spectral::Batch<'a>),
    /// DFS notification for the host channel manager.
    Dfs(super::spectral::Dfs),
    /// A page of radio or MAC counters.
    Statistics(super::stats::Statistics<'a>),
    /// Which of the last beacons a station received.
    Reception(super::stats::Reception),
    /// One page of detailed peer activity.
    PeerActivity(super::stats::Peers<'a>),
    /// Advertised diagnostic topics.
    Topics(super::diag::Topics<'a>),
    /// Validated diagnostic data container.
    Diagnostics(super::diag::Container<'a>),
    /// Target-specific diagnostic frame.
    Diagnostic(&'a [u8]),
    /// Firmware debug message bytes.
    Debug(&'a [u8]),
    /// Firmware text bytes, including optional padding.
    Print(&'a [u8]),
    /// ECHO response.
    Echo(u32),
    /// Scan progress or termination.
    Scan(Scan),
    /// Channel dwell measurements.
    Survey(Survey),
    /// VDEV_START_RESP, with vdev, request ID, response type and status.
    Start(u8, u32, u32, u32),
    /// VDEV_STOPPED.
    Stopped(u8),
    /// VDEV_DELETE_RESP.
    Deleted(u8),
    /// Association response with target status.
    Association(Peer, u32),
    /// PEER_DELETE_RESP.
    PeerDeleted(Peer),
    /// Peer removed by firmware.
    Kickout(MacAddr),
    /// Key response with peer, slot, flags and status.
    Key(Peer, u32, u32, u32),
    /// Received management frame.
    Receive(mgmt::Received<'a>),
    /// Single management TX completion.
    Sent(mgmt::Completion),
    /// Batched management TX completions.
    Batch(mgmt::Batch<'a>),
    /// Beacon offload status.
    Beacon(u8, u32),
    /// Extended roam notification.
    Notification(super::roam::Notification<'a>),
    /// Current or disconnected station's channel cache.
    RoamChannels(super::roam::Report<'a>),
    /// Recent roam scan results.
    RoamHistory(super::roam::History<'a>),
    /// Signal monitor threshold crossing.
    Breach(super::roam::Breach),
    /// Vdev, roam reason and RSSI.
    Roam(u8, u32, i32),
    /// Stop or restart TX.
    Pause(Pause),
    /// Radio state, true when enabled.
    Radio(bool),
    /// Device temperature.
    Temperature(i32),
    /// The associated AP announced a channel switch, see
    /// [`super::offload::Operation::ChannelSwitch`].
    Switch(super::wake::ChannelSwitch),
    /// Group key refresh report.
    Gtk(super::offload::Refresh),
    /// Group rekey failure for a virtual interface.
    GtkFailed(u8),
    /// D0 wake configuration has been disabled.
    D0Resumed,
    /// Initial wake notification, possibly global.
    InitialWake(u32),
    /// Firmware signalled host wake.
    Wake(Wake),
    /// Other validated message for the host, including startup TLVs.
    Other(Message<'a>),
}
impl<'a> Event<'a> {
    /// Verify the TLVs and extract event-specific fields. Optional
    /// extensions remain compatible when the required prefix is present.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        Self::decode(Message::parse(bytes)?)
    }
    // For embedded events the WoW parser validates the complete TLV
    // body and supplies the ID specified by the firmware wake reason.
    pub(super) fn decode(m: Message<'a>) -> Result<Self> {
        Ok(match m.id {
            id::NAN => Self::Nan(super::nan::Event::parse(m)?),
            id::NDP_INITIATOR_RSP
            | id::NDP_END_RSP
            | id::NDP_INDICATION
            | id::NDP_CONFIRM
            | id::NDP_END_INDICATION => Self::Path(super::ndp::Event::parse(m)?),
            id::REG_CHAN_LIST_CC => Self::Country(super::regulatory::Country::parse(m)?),
            id::DOT11D_NEW_COUNTRY => {
                let v = m.value(tag::DOT11D_NEW_COUNTRY_EVENT, 4)?;
                Self::Discovered([v[0], v[1], v[2]])
            }
            id::WLAN_FREQ_AVOID => Self::Avoidance(super::regulatory::Avoidance::parse(m)?),
            id::SAR_GET_LIMITS => Self::Limits(super::regulatory::Limits::parse(m)?),
            id::SAR2_RESULT => Self::Sar2(m.value(tag::SAR2_RESULT_EVENT, 4)?.u32_at(0)),
            id::PHYERR => Self::Phy(super::spectral::Batch::parse(m)?),
            id::DFS_RADAR => Self::Dfs(super::spectral::Dfs::parse(m)?),
            id::UPDATE_STATS => Self::Statistics(super::stats::Statistics::parse(m)?),
            id::PEER_STATS_INFO => Self::PeerActivity(super::stats::Peers::parse(m)?),
            id::VDEV_BCN_RECEPTION_STATS => Self::Reception(super::stats::Reception::parse(m)?),
            id::DIAG_EVENT_LOG_SUPPORTED => Self::Topics(super::diag::Topics::parse(m)?),
            id::DIAG_DATA_CONTAINER => Self::Diagnostics(super::diag::Container::parse(m)?),
            id::DIAG => Self::Diagnostic(m.value(qca_fw::wmi::tag::ARRAY_BYTE, 0)?),
            id::DEBUG_MESG => Self::Debug(m.value(qca_fw::wmi::tag::ARRAY_BYTE, 0)?),
            id::DEBUG_PRINT => Self::Print(m.value(qca_fw::wmi::tag::ARRAY_BYTE, 0)?),
            id::ECHO => Self::Echo(m.value(tag::ECHO_EVENT, 4)?.u32_at(0)),
            id::GTK_OFFLOAD_STATUS => {
                Self::Gtk(refresh(m.value(tag::GTK_OFFLOAD_STATUS_EVENT, 20)?)?)
            }
            id::GTK_REKEY_FAIL => {
                Self::GtkFailed(vdev(&m.value(tag::GTK_REKEY_FAIL_EVENT, 8)?[4..])?)
            }
            // linux: qcacld wma_csa_offload_handler.
            id::CSA_HANDLING => Self::Switch(super::wake::ChannelSwitch::parse(
                m.value(tag::CSA_EVENT, 52)?,
            )?),
            id::SCAN => {
                let v = m.value(tag::SCAN_EVENT, 24)?;
                Self::Scan(Scan {
                    event: v.u32_at(0),
                    reason: v.u32_at(4),
                    frequency: v.u32_at(8),
                    owner: v.u32_at(12),
                    scan: v.u32_at(16),
                    vdev: v.u32_at(20),
                })
            }
            id::CHAN_INFO => {
                let v = m.value(tag::CHAN_INFO_EVENT, 24)?;
                Self::Survey(Survey {
                    error: v.u32_at(0),
                    frequency: v.u32_at(4),
                    flags: v.u32_at(8),
                    noise: v.u32_at(12).cast_signed(),
                    busy: v.u32_at(16),
                    cycles: v.u32_at(20),
                    mhz: (v.len() >= 52).then(|| v.u32_at(48)),
                })
            }
            id::VDEV_START_RESP => {
                let v = m.value(tag::VDEV_START_RESPONSE_EVENT, 16)?;
                Self::Start(vdev(v)?, v.u32_at(4), v.u32_at(8), v.u32_at(12))
            }
            id::VDEV_STOPPED => Self::Stopped(vdev(m.value(tag::VDEV_STOPPED_EVENT, 4)?)?),
            id::VDEV_DELETE_RESP => Self::Deleted(vdev(m.value(tag::VDEV_DELETE_RESP_EVENT, 4)?)?),
            id::VDEV_INSTALL_KEY_COMPLETE => {
                let v = m.value(tag::VDEV_INSTALL_KEY_COMPLETE_EVENT, 24)?;
                Self::Key(peer(v)?, v.u32_at(12), v.u32_at(16), v.u32_at(20))
            }
            id::PEER_ASSOC_CONF => {
                let v = m.value(tag::PEER_ASSOC_CONF_EVENT, 12)?;
                Self::Association(peer(v)?, if v.len() >= 16 { v.u32_at(12) } else { 0 })
            }
            id::PEER_DELETE_RESP => {
                Self::PeerDeleted(peer(m.value(tag::PEER_DELETE_RESP_EVENT, 12)?)?)
            }
            id::PEER_STA_KICKOUT => Self::Kickout(mac(m.value(tag::PEER_STA_KICKOUT_EVENT, 8)?)),
            id::MGMT_RX => Self::Receive(mgmt::Received::parse(m)?),
            id::MGMT_TX_COMPLETION => Self::Sent(mgmt::Completion::parse(m)?),
            id::MGMT_TX_BUNDLE_COMPLETION => Self::Batch(mgmt::Batch::parse(m)?),
            id::OFFLOAD_BCN_TX_STATUS => {
                let v = m.value(tag::OFFLOAD_BCN_TX_STATUS_EVENT, 8)?;
                Self::Beacon(vdev(v)?, v.u32_at(4))
            }
            id::ROAM_SCAN_CHANNEL_LIST => Self::RoamChannels(super::roam::Report::parse(m)?),
            id::ROAM_SCAN_STATS => Self::RoamHistory(super::roam::History::parse(m)?),
            id::RSSI_BREACH => Self::Breach(super::roam::Breach::parse(m)?),
            id::ROAM => {
                let v = m.value(tag::ROAM_EVENT, 12)?;
                if v.len() >= 16 {
                    Self::Notification(super::roam::Notification::parse(m, v)?)
                } else {
                    Self::Roam(vdev(v)?, v.u32_at(4), v.u32_at(8).cast_signed())
                }
            }
            id::TX_PAUSE => {
                let v = m.value(tag::TX_PAUSE_EVENT, 20)?;
                if v.u32_at(4) > 1 {
                    return Err(PROTOCOL);
                }
                Self::Pause(Pause {
                    reason: v.u32_at(0),
                    stop: v.u32_at(4) == 0,
                    interfaces: v.u32_at(8),
                    peer: v.u32_at(12),
                    tids: v.u32_at(16),
                })
            }
            id::RFKILL_STATE_CHANGE => Self::Radio(m.value(tag::RFKILL_EVENT, 12)?.u32_at(8) == 2),
            id::PDEV_TEMPERATURE => Self::Temperature(
                m.value(tag::PDEV_TEMPERATURE_EVENT, 4)?
                    .u32_at(0)
                    .cast_signed(),
            ),
            id::D0_WOW_DISABLE_ACK => {
                m.value(tag::D0_WOW_DISABLE_ACK_EVENT, 4)?;
                Self::D0Resumed
            }
            id::WOW_INITIAL_WAKEUP => {
                Self::InitialWake(m.value(tag::WOW_EVENT_INITIAL_WAKEUP, 4)?.u32_at(0))
            }
            id::WOW_WAKEUP_HOST => Self::Wake(Wake::decode(m.value(tag::WOW_EVENT_INFO, 16)?)?),
            _ => Self::Other(m),
        })
    }
}
