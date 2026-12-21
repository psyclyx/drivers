//! NAN_MSG_ID_* replies and unsolicited discovery notifications.
use super::{HEADER, INFORMATION, Kind, Session, VERSION, take};
use crate::{
    Result,
    error::PROTOCOL,
    wmi::{Message, ids::tag, mac, malformed},
};
use eth::MacAddr;
use hw::ByteSource;
use qca_fw::wmi::{
    Tlvs,
    tag::{ARRAY_BYTE, ARRAY_STRUCT},
};

/// Limits of the legacy discovery engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Concurrent publications.
    pub publications: u32,
    /// Concurrent subscriptions.
    pub subscriptions: u32,
    /// Bytes per service name.
    pub name: u32,
    /// Bytes per service-specific information field.
    pub information: u32,
}

/// A solicited response type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// A failure independent of command kind.
    Error,
    /// Capabilities. A failed query may omit the limits.
    Capabilities(Option<Limits>),
    /// Enable with optional firmware-selected (MAC index, vdev ID).
    Enabled(Option<(u32, u32)>),
    /// Disable.
    Disabled,
    /// The handle in [`Response`] identifies the new service.
    Registered(Kind),
    /// Cancellation of the supplied handle.
    Cancelled(Kind),
}

/// A solicited response, including any firmware error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    /// Transaction echoed by firmware.
    pub transaction: u16,
    /// Service ID for registration or cancellation.
    pub handle: u16,
    /// Zero on success.
    pub status: u32,
    /// Extra firmware status value, such as a rejected attribute.
    pub value: u32,
    /// Expected command class.
    pub reply: Reply,
}

/// Discovery identity and cluster updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Changes {
    /// Local discovery address.
    pub local: Option<MacAddr>,
    /// Formed cluster.
    pub started: Option<MacAddr>,
    /// Joined cluster.
    pub joined: Option<MacAddr>,
}

/// A matching service or a reply to a soliciting peer.
/// The slices borrow the incoming frame, excluding WMI padding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Match<'a> {
    /// Local service handle.
    pub handle: u8,
    /// Firmware match identifier.
    pub instance: u32,
    /// Peer discovery address.
    pub peer: MacAddr,
    /// Matched service information.
    pub information: &'a [u8],
    /// Matched filter from the service discovery attributes.
    pub filter: &'a [u8],
    /// Discovery engine flags. Bit zero identifies a beacon match
    /// and bit one reports an exhausted match cache.
    pub flags: u32,
}

/// One verified discovery message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<'a> {
    /// Command acknowledgement or rejection.
    Response(Response),
    /// Cluster membership or address change.
    Cluster(Changes),
    /// Service match.
    Match(Match<'a>),
    /// Firmware answered a solicited publish request.
    Replied(Match<'a>),
    /// Local handle and expired match identifier.
    Expired(u8, u32),
    /// Service stopped, with firmware reason.
    Terminated(Session, u16),
    /// Engine stopped, with firmware reason.
    Disabled(u16),
    /// Another notification, identified by its inner message number.
    Other(u16),
}

fn handle(raw: u16) -> Result<u8> {
    u8::try_from(raw).ok().filter(|h| *h != 0).ok_or(PROTOCOL)
}

fn once<T>(slot: &mut Option<T>, value: T) -> Result<()> {
    if slot.replace(value).is_some() {
        return Err(PROTOCOL);
    }
    Ok(())
}

fn address(value: &[u8]) -> Result<MacAddr> {
    if value.len() != 6 {
        return Err(PROTOCOL);
    }
    Ok(mac(value))
}

fn changes(mut fields: &[u8]) -> Result<Changes> {
    let mut updates = Changes::default();
    if fields.is_empty() {
        return Err(PROTOCOL);
    }
    while !fields.is_empty() {
        let (ty, v) = take(&mut fields)?;
        match ty {
            12288 => once(&mut updates.local, address(v)?)?,
            12289 => once(&mut updates.started, address(v)?)?,
            12290 => once(&mut updates.joined, address(v)?)?,
            _ => {}
        }
    }
    Ok(updates)
}

fn matched(id: u8, body: &[u8], reply: bool) -> Result<Match<'_>> {
    let (fixed, mut fields) = body
        .split_at_checked(if reply { 4 } else { 8 })
        .ok_or(PROTOCOL)?;
    let mut peer = None;
    let mut information = None;
    let mut filter = None;
    while !fields.is_empty() {
        let (ty, v) = take(&mut fields)?;
        match ty {
            8194 => once(&mut peer, address(v)?)?,
            INFORMATION => once(&mut information, v)?,
            1 => once(&mut filter, v)?,
            _ => {}
        }
    }
    Ok(Match {
        handle: id,
        instance: fixed.u32_at(0),
        peer: peer.filter(|mac| mac.is_valid()).ok_or(PROTOCOL)?,
        information: information.unwrap_or_default(),
        filter: filter.unwrap_or_default(),
        flags: if reply { 0 } else { fixed.u32_at(4) },
    })
}

// An optional, single wmi_nan_event_info element accompanies ENABLE_RSP
// on newer targets. The status bit can also report a failed enable.
fn enable_info(bytes: &[u8]) -> Result<(u32, bool, u32)> {
    let mut items = Tlvs::new(bytes);
    let info = items.next().ok_or(PROTOCOL)?.map_err(malformed)?;
    let v = info.value;
    if info.tag != tag::NAN_EVENT_INFO
        || items.next().is_some()
        || v.len() < 12
        || !v.len().is_multiple_of(4)
    {
        return Err(PROTOCOL);
    }
    Ok((v.u32_at(0), v.u32_at(4) & 1 != 0, v.u32_at(8)))
}

impl<'a> Event<'a> {
    pub(in crate::wmi) fn parse(m: Message<'a>) -> Result<Self> {
        let mut fields = Tlvs::new(m.body);
        let head = fields.next().ok_or(PROTOCOL)?.map_err(malformed)?;
        let data = fields.next().ok_or(PROTOCOL)?.map_err(malformed)?;
        if head.tag != tag::NAN_EVENT || head.value.len() != 4 || data.tag != ARRAY_BYTE {
            return Err(PROTOCOL);
        }
        let n = head.value.u32_at(0) as usize;
        let bytes = data.value.get(..n).ok_or(PROTOCOL)?;
        let (header, body) = bytes.split_first_chunk::<HEADER>().ok_or(PROTOCOL)?;
        let code = header.u16_at(0) >> 4;
        let raw = header.u16_at(4);
        let transaction = header.u16_at(6);
        if header.u16_at(0) & 15 != VERSION
            || n != usize::from(header.u16_at(2))
            || data.value.len() != n.next_multiple_of(4)
        {
            return Err(PROTOCOL);
        }
        let mut info = None;
        if let Some(field) = fields.next() {
            let array = field.map_err(malformed)?;
            if array.tag != ARRAY_STRUCT || fields.next().is_some() {
                return Err(PROTOCOL);
            }
            if !array.value.is_empty() {
                if code != 23 {
                    return Err(PROTOCOL);
                }
                info = Some(enable_info(array.value)?);
            }
        }
        if code == 34 {
            return Self::capabilities(raw, transaction, body);
        }
        if code == 16 {
            return Ok(Self::Cluster(changes(body)?));
        }
        if code == 13 {
            return Ok(Self::Match(matched(handle(raw)?, body, false)?));
        }
        if code == 7 {
            return Ok(Self::Replied(matched(handle(raw)?, body, true)?));
        }
        if !matches!(code, 0 | 4 | 6 | 8 | 10 | 12 | 14 | 15 | 23 | 25 | 26) {
            return Ok(Self::Other(code));
        }
        if body.len() != 4 {
            return Err(PROTOCOL);
        }
        let reason = body.u16_at(0);
        let mut status = u32::from(reason);
        let reply = match code {
            0 if status != 0 => Reply::Error,
            4 | 6 | 10 | 12 => {
                if status == 0 {
                    handle(raw)?;
                }
                let kind = if code < 10 {
                    Kind::Publish
                } else {
                    Kind::Subscribe
                };
                if matches!(code, 4 | 10) {
                    Reply::Registered(kind)
                } else {
                    Reply::Cancelled(kind)
                }
            }
            8 | 15 => {
                let kind = if code == 8 {
                    Kind::Publish
                } else {
                    Kind::Subscribe
                };
                return Ok(Self::Terminated(
                    Session {
                        kind,
                        id: handle(raw)?,
                    },
                    reason,
                ));
            }
            14 => return Ok(Self::Expired(handle(raw)?, body.u32_at(0))),
            23 => Reply::Enabled(info.map(|(mac_id, failed, vdev)| {
                status = status.max(u32::from(failed));
                (mac_id, vdev)
            })),
            25 => Reply::Disabled,
            26 => return Ok(Self::Disabled(reason)),
            _ => return Err(PROTOCOL),
        };
        Ok(Self::Response(Response {
            transaction,
            handle: raw,
            status,
            value: u32::from(body.u16_at(2)),
            reply,
        }))
    }

    fn capabilities(handle: u16, transaction: u16, body: &[u8]) -> Result<Self> {
        if body.len() < 8 || !body.len().is_multiple_of(4) {
            return Err(PROTOCOL);
        }
        let status = body.u32_at(0);
        let limits = if status == 0 {
            if body.len() < 36 {
                return Err(PROTOCOL);
            }
            Some(Limits {
                publications: body.u32_at(12),
                subscriptions: body.u32_at(16),
                name: body.u32_at(20),
                information: body.u32_at(32),
            })
        } else {
            None
        };
        Ok(Self::Response(Response {
            transaction,
            handle,
            status,
            value: body.u32_at(4),
            reply: Reply::Capabilities(limits),
        }))
    }
}
