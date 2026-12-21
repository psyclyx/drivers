//! P2P concatenates attributes across vendor elements before decoding.
//! Each P2P attribute has a little-endian length. WPS fields, including
//! the nested device name, use network byte order.
use super::{
    CAPABILITY, CHANNELS, DEVICE, GROUP, INTENDED, INTENT, Kind, LISTEN, Name, OPERATING, PREFIX,
    STATUS, TIMEOUT, WPS, slot, valid,
};
use crate::{Elements, Error, Id, Result};
use hw::ByteSource;

fn collect<'a>(bytes: &[u8], oui: &[u8], out: &'a mut [u8]) -> Result<&'a [u8]> {
    let mut n = 0;
    for e in Elements::new(bytes) {
        let e = e?;
        if e.id() != Id::VENDOR {
            continue;
        }
        let mut parts = e.parts();
        let Some(head) = parts.next().and_then(|v| v.strip_prefix(oui)) else {
            continue;
        };
        for part in core::iter::once(head).chain(parts) {
            let tail = out[n..].get_mut(..part.len()).ok_or(Error::Unsupported)?;
            tail.copy_from_slice(part);
            n += part.len();
        }
    }
    Ok(&out[..n])
}

fn field<'a>(bytes: &mut &'a [u8], wps: bool) -> Result<(u16, &'a [u8])> {
    let (kind, len, rest) = if wps {
        let (head, rest) = bytes.split_first_chunk::<4>().ok_or(Error::Short)?;
        (
            head.u16_at(0).swap_bytes(),
            head.u16_at(2).swap_bytes(),
            rest,
        )
    } else {
        let (head, rest) = bytes.split_first_chunk::<3>().ok_or(Error::Short)?;
        (u16::from(head[0]), head.u16_at(1), rest)
    };
    let (value, tail) = rest
        .split_at_checked(usize::from(len))
        .ok_or(Error::Short)?;
    *bytes = tail;
    Ok((kind, value))
}
fn push_button(mut wps: &[u8]) -> Result<()> {
    let mut version = false;
    let mut method = false;
    while !wps.is_empty() {
        match field(&mut wps, true)? {
            (0x104a, [0x10]) if !version => version = true,
            (0x1012, [0, 4]) if !method => method = true,
            (0x104a | 0x1012, _) => return Err(Error::Unsupported),
            _ => {}
        }
    }
    if version && method {
        Ok(())
    } else {
        Err(Error::Unsupported)
    }
}

fn device(value: &[u8]) -> Result<[u8; 6]> {
    let (header, tail) = value.split_first_chunk::<17>().ok_or(Error::Short)?;
    let mac = header.array_at(0);
    if !valid(mac) {
        return Err(Error::Malformed);
    }
    if header.u16_at(6).swap_bytes() & 0x80 == 0 {
        return Err(Error::Unsupported);
    }
    let mut rest = tail
        .get(usize::from(header[16]) * 8..)
        .ok_or(Error::Short)?;
    let (ty, name) = field(&mut rest, true)?;
    if ty != 0x1011 || name.len() > 32 || core::str::from_utf8(name).is_err() || !rest.is_empty() {
        return Err(Error::Malformed);
    }
    Ok(mac)
}

fn channels(value: &[u8]) -> Result<u64> {
    let (country, mut list) = value.split_first_chunk::<3>().ok_or(Error::Short)?;
    if country[2] != 4 {
        return Err(Error::Unsupported);
    }
    if list.is_empty() {
        return Err(Error::Malformed);
    }
    let mut bits = 0;
    while !list.is_empty() {
        let (&[class, n], tail) = list.split_first_chunk().ok_or(Error::Short)?;
        if n == 0 {
            return Err(Error::Malformed);
        }
        let (group, rest) = tail.split_at_checked(usize::from(n)).ok_or(Error::Short)?;
        for &channel in group {
            if let Some(i) = slot(class, channel) {
                bits |= 1u64 << i;
            }
        }
        list = rest;
    }
    Ok(bits)
}

#[derive(Default)]
struct Attributes<'a>([Option<&'a [u8]>; 18]);
impl<'a> Attributes<'a> {
    fn parse(mut bytes: &'a [u8]) -> Result<Self> {
        let mut result = Self::default();
        while !bytes.is_empty() {
            let (id, value) = field(&mut bytes, false)?;
            if let Some(entry) = result.0.get_mut(usize::from(id))
                && entry.replace(value).is_some()
            {
                return Err(Error::Malformed);
            }
        }
        Ok(result)
    }
    fn get(&self, id: u8) -> Option<&'a [u8]> {
        self.0[usize::from(id)]
    }
    fn require(&self, id: u8) -> Result<&'a [u8]> {
        self.get(id).ok_or(Error::Malformed)
    }
    fn fixed<const N: usize>(&self, id: u8) -> Result<[u8; N]> {
        self.require(id)?.try_into().map_err(|_| Error::Malformed)
    }
    fn channel(&self, id: u8) -> Result<[u8; 2]> {
        let [_, _, region, class, number] = self.fixed(id)?;
        if region != 4 || number == 0 {
            return Err(Error::Unsupported);
        }
        Ok([class, number])
    }
}

/// Check a probe response from a previously approved P2P device.
/// Returns the P2P device address for a push-button-capable peer.
/// A device already acting as a group owner is not a new candidate.
pub fn discovery(ies: &[u8]) -> Result<Option<[u8; 6]>> {
    let mut scratch = [0; 512];
    let data = collect(ies, &PREFIX[2..], &mut scratch)?;
    if data.is_empty() {
        return Ok(None);
    }
    let a = Attributes::parse(data)?;
    let [_, group] = a.fixed(CAPABILITY)?;
    if group & 1 != 0 {
        return Ok(None);
    }
    device(a.require(DEVICE)?).map(Some)
}

/// Checked, owned fields from a received negotiation body. Rejecting
/// responses need only carry a status. A successful message must carry
/// all fields used by the negotiation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message {
    pub(super) kind: Kind,
    pub(super) token: u8,
    pub(super) status: u8,
    pub(super) intent: u8,
    pub(super) device: [u8; 6],
    pub(super) interface: [u8; 6],
    pub(super) channels: u64,
    pub(super) operating: Option<[u8; 2]>,
    pub(super) group: Option<([u8; 6], Name)>,
}
impl Message {
    /// Parse a Public Action body, returning `None` for other actions.
    /// Reassemble up to 512 bytes each of P2P and WPS attributes.
    pub fn parse(body: &[u8]) -> Result<Option<Self>> {
        let Some(tail) = body.strip_prefix(&PREFIX) else {
            return Ok(None);
        };
        let (&[subtype, token], ies) = tail.split_first_chunk().ok_or(Error::Short)?;
        let kind = match subtype {
            0 => Kind::Request,
            1 => Kind::Response,
            2 => Kind::Confirmation,
            _ => return Ok(None),
        };
        if token == 0 {
            return Err(Error::Malformed);
        }
        let mut scratch = [0; 512];
        let a = Attributes::parse(collect(ies, &PREFIX[2..], &mut scratch)?)?;
        let status = if kind == Kind::Request {
            if a.get(STATUS).is_some() {
                return Err(Error::Malformed);
            }
            0
        } else {
            a.fixed::<1>(STATUS)?[0]
        };
        let mut msg = Self {
            kind,
            token,
            status,
            intent: 0,
            device: [0; 6],
            interface: [0; 6],
            channels: 0,
            operating: None,
            group: None,
        };
        if status != 0 {
            return Ok(Some(msg));
        }
        a.fixed::<2>(CAPABILITY)?;
        msg.channels = channels(a.require(CHANNELS)?)?;
        if a.get(OPERATING).is_some() || kind != Kind::Response {
            msg.operating = Some(a.channel(OPERATING)?);
        }
        if let Some(group) = a.get(GROUP) {
            let (&owner, name) = group.split_first_chunk().ok_or(Error::Short)?;
            if !valid(owner) || kind == Kind::Request {
                return Err(Error::Malformed);
            }
            msg.group = Some((owner, Name::group(name)?));
        }
        if kind != Kind::Confirmation {
            msg.device = device(a.require(DEVICE)?)?;
            msg.interface = a.fixed(INTENDED)?;
            msg.intent = a.fixed::<1>(INTENT)?[0];
            if msg.intent > 31 || !valid(msg.interface) {
                return Err(Error::Malformed);
            }
            a.fixed::<2>(TIMEOUT)?;
            if kind == Kind::Request {
                a.channel(LISTEN)?;
            }
            push_button(collect(ies, &WPS, &mut scratch)?)?;
        }
        Ok(Some(msg))
    }
    /// Request, response or confirmation.
    pub const fn kind(&self) -> Kind {
        self.kind
    }
    /// Matching token.
    pub const fn token(&self) -> u8 {
        self.token
    }
    /// Zero on success. A nonzero value ends the attempted negotiation.
    pub const fn status(&self) -> u8 {
        self.status
    }
    /// Device address included in successful requests and responses.
    pub fn device(&self) -> Option<[u8; 6]> {
        valid(self.device).then_some(self.device)
    }
}
