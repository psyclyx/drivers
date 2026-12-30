//! WoW wake payloads. The fixed record acknowledges host wake even
//! when optional details are absent or unsuitable for delivery.
//!
//! linux: fw-api/fw/wmi_tlv_defs.h WMITLV_TABLE_WMI_WOW_WAKEUP_HOST_EVENTID,
//! wmi_unified.h WOW_EVENT_INFO_fixed_param, qcacld-3.0 wma_features.c
//! wow_get_wmi_eventid, wma_wake_event_packet and wma_wake_event_piggybacked.

use crate::{
    Result,
    error::PROTOCOL,
    wmi::{
        Event, Message,
        event::{Wake, refresh, vdev},
        ids::{id, tag},
        mac, malformed,
        offload::Refresh,
    },
};
use eth::MacAddr;
use hw::ByteSource;
use qca_fw::wmi::{
    self, Tlv, Tlvs,
    tag::{ARRAY_BYTE, ARRAY_STRUCT},
};

/// Optional bitmap-pattern match.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bitmap {
    /// Firmware flags.
    pub flags: u32,
    /// Match value, normally the pattern ID.
    pub value: u32,
    /// Original frame length, which can exceed the captured prefix.
    pub original: u32,
}

/// Channel change announced by the AP. Check the BSSID against the
/// association before interpreting the channel and operating class.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChannelSwitch {
    /// Transmitter address of the beacon.
    pub bssid: MacAddr,
    /// Switch mode.
    pub mode: u8,
    /// New operating class if reported by an extended CSA.
    pub class: Option<u8>,
    /// New channel.
    pub channel: u8,
    /// Beacon intervals before the switch.
    pub count: u8,
}
impl ChannelSwitch {
    // linux: wma_csa_offload_handler. The two inline switch IEs
    // have eight-byte slots. Prefer CSA when both are present.
    pub(in crate::wmi) fn parse(v: &[u8]) -> Result<Self> {
        if v.len() < 52 {
            return Err(PROTOCOL);
        }
        let flags = v.u32_at(48);
        let (mode, class, channel, count) = if flags & 1 != 0 && v[20..22] == [37, 3] {
            (v[22], None, v[23], v[24])
        } else if flags & 3 == 2 && v[28..30] == [60, 4] {
            (v[30], Some(v[31]), v[32], v[33])
        } else {
            return Err(PROTOCOL);
        };
        Ok(Self {
            bssid: mac(&v[12..]),
            mode,
            class,
            channel,
            count,
        })
    }
}

/// A captured packet prefix or an event embedded without a WMI header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Payload<'a> {
    /// Data packet prefix.
    Data(&'a [u8]),
    /// Management frame prefix.
    Management(&'a [u8]),
    /// Roaming, signal threshold, peer kickout or Wi-Fi Aware event decoded
    /// by the same parser as a standalone event.
    Event(Event<'a>),
    /// A preferred network scan finished on this vdev.
    ScanComplete(u8),
    /// Disconnect notification and reason.
    Disconnect(u8, u32),
    /// Channel switch announcement.
    Switch(ChannelSwitch),
}

/// Details borrowed from one WOW_WAKEUP_HOST message. Use the bytes
/// of [`crate::Rx::Wmi`] in the handoff callback. Only the fixed
/// [`Wake`] summary survives reuse of the receive workspace.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Report<'a> {
    /// Fixed wake metadata.
    pub wake: Wake,
    /// Packets delayed by firmware, if supplied.
    pub delayed: Option<u32>,
    /// Optional bitmap match.
    pub bitmap: Option<Bitmap>,
    /// Supported packet or embedded event. Firmware may report just a
    /// reason, even for a wake that usually includes an event.
    pub payload: Option<Payload<'a>>,
    /// Optional GTK status. No key-bearing fields are copied.
    pub refresh: Option<Refresh>,
}

fn fields(bytes: &[u8]) -> impl Iterator<Item = Result<Tlv<'_>>> {
    Tlvs::new(bytes).map(|entry| {
        let field = entry.map_err(malformed)?;
        if !field.value.len().is_multiple_of(4) {
            return Err(PROTOCOL);
        }
        Ok(field)
    })
}

// The packet buffer has its own little-endian length. Neither the
// reported data_len nor a bitmap's original length bounds this slice.
fn captured(buffer: &[u8]) -> Result<&[u8]> {
    if buffer.is_empty() {
        return Ok(&[]);
    }
    let (len, bytes) = buffer.split_first_chunk::<4>().ok_or(PROTOCOL)?;
    bytes
        .get(..u32::from_le_bytes(*len) as usize)
        .ok_or(PROTOCOL)
}

fn matching_vdev(wake: Wake, value: &[u8]) -> Result<u8> {
    if value.len() < 4 || value.u32_at(0) != wake.vdev {
        return Err(PROTOCOL);
    }
    vdev(value)
}

impl<'a> Report<'a> {
    /// Parse one WMI message without HTC framing. Unknown wake reasons
    /// retain their summary. Extended reports require a local vdev.
    /// A malformed optional record fails this call
    /// independently of the firmware wake acknowledgement.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (event, body) = wmi::split(bytes).map_err(malformed)?;
        if event != id::WOW_WAKEUP_HOST {
            return Err(PROTOCOL);
        }
        let mut fields = fields(body);
        let fixed = fields.next().ok_or(PROTOCOL)??;
        if fixed.tag != tag::WOW_EVENT_INFO {
            return Err(PROTOCOL);
        }
        let wake = Wake::decode(fixed.value)?;
        if fixed.value.len() >= 20 {
            // The extended WCN3990 event names a local vdev. Older
            // four-word summaries can instead describe a global wake.
            vdev(fixed.value)?;
        }
        let mut report = Self {
            wake,
            delayed: (fixed.value.len() >= 20).then(|| fixed.value.u32_at(16)),
            bitmap: None,
            payload: None,
            refresh: None,
        };
        let mut packet_seen = false;
        for field in fields {
            let field = field?;
            match field.tag {
                tag::WOW_EVENT_INFO => return Err(PROTOCOL),
                ARRAY_BYTE => {
                    if packet_seen {
                        return Err(PROTOCOL);
                    }
                    packet_seen = true;
                    report.payload = Payload::decode(report.wake, captured(field.value)?)?;
                }
                ARRAY_STRUCT => report.sections(field.value, packet_seen)?,
                _ => {}
            }
        }
        Ok(report)
    }

    fn sections(&mut self, array: &[u8], packet_seen: bool) -> Result<()> {
        for item in fields(array) {
            let Tlv { tag, value } = item?;
            // The bitmap slot holds zero or one entry. A GTK record
            // must occupy a separate array from the bitmap.
            if matches!(
                tag,
                tag::WOW_EVENT_INFO_SECTION_BITMAP | tag::GTK_OFFLOAD_STATUS_EVENT
            ) && value.len() + wmi::TLV_HDR_LEN != array.len()
            {
                return Err(PROTOCOL);
            }
            match tag {
                tag::WOW_EVENT_INFO_SECTION_BITMAP => {
                    if packet_seen || self.bitmap.is_some() || value.len() < 12 {
                        return Err(PROTOCOL);
                    }
                    self.bitmap = Some(Bitmap {
                        flags: value.u32_at(0),
                        value: value.u32_at(4),
                        original: value.u32_at(8),
                    });
                }
                tag::GTK_OFFLOAD_STATUS_EVENT => {
                    if self.refresh.is_some() {
                        return Err(PROTOCOL);
                    }
                    let status = refresh(value)?;
                    if u32::from(status.vdev) != self.wake.vdev {
                        return Err(PROTOCOL);
                    }
                    self.refresh = Some(status);
                }
                _ => {}
            }
        }
        Ok(())
    }
}

impl<'a> Payload<'a> {
    // linux: wmi_unified.h WOW_REASON_*. The reason identifies the
    // embedded schema. Never dispatch arbitrary command IDs from data.
    fn decode(wake: Wake, bytes: &'a [u8]) -> Result<Option<Self>> {
        if bytes.is_empty() {
            return Ok(None);
        }
        let expected = match wake.reason {
            3 | 4 | 15 | 16 | 26 | 35..=38 => return Ok(Some(Self::Management(bytes))),
            9 | 10 | 18 | 34 | 39 => return Ok(Some(Self::Data(bytes))),
            1 | 2 | 24 => tag::ROAM_EVENT,
            13 => tag::CSA_EVENT,
            27 => tag::PEER_STA_KICKOUT_EVENT,
            28 => tag::NAN_EVENT,
            30 => tag::RSSI_BREACH_EVENT,
            33 => tag::NLO_EVENT,
            63 => tag::VDEV_DISCONNECT_EVENT,
            _ => return Ok(None),
        };
        let mut entries = fields(bytes);
        let first = entries.next().ok_or(PROTOCOL)??;
        if first.tag != expected {
            return Err(PROTOCOL);
        }
        for next in entries {
            if next?.tag == expected {
                return Err(PROTOCOL);
            }
        }
        let v = first.value;
        let id = match expected {
            tag::CSA_EVENT => return Ok(Some(Self::Switch(ChannelSwitch::parse(v)?))),
            tag::NLO_EVENT => return Ok(Some(Self::ScanComplete(matching_vdev(wake, v)?))),
            tag::VDEV_DISCONNECT_EVENT if v.len() >= 8 => {
                return Ok(Some(Self::Disconnect(matching_vdev(wake, v)?, v.u32_at(4))));
            }
            tag::PEER_STA_KICKOUT_EVENT => id::PEER_STA_KICKOUT,
            tag::NAN_EVENT => id::NAN,
            tag::ROAM_EVENT | tag::RSSI_BREACH_EVENT => {
                matching_vdev(wake, v)?;
                if expected == tag::ROAM_EVENT {
                    id::ROAM
                } else {
                    id::RSSI_BREACH
                }
            }
            _ => return Err(PROTOCOL),
        };
        Ok(Some(Self::Event(Event::decode(Message {
            id,
            body: bytes,
        })?)))
    }
}

#[cfg(kani)]
#[kani::proof]
fn capture_extent() {
    // All truncations through a complete default WoW packet buffer.
    let mut buffer = [0u8; 4 + super::PATTERN_BYTES];
    let claimed: u32 = kani::any();
    buffer[..4].copy_from_slice(&claimed.to_le_bytes());
    let n: usize = kani::any();
    kani::assume(n <= buffer.len());
    let result = captured(&buffer[..n]);
    assert_eq!(
        result.is_ok(),
        n == 0 || n >= 4 && claimed as usize <= n - 4
    );
    if let Ok(bytes) = result {
        assert_eq!(bytes.len(), if n == 0 { 0 } else { claimed as usize });
    }
}
