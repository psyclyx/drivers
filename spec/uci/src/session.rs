//! Versioned sessions and FiRa phase configuration.
//!
//! AOSP `uci_packets.pdl`, `uwb_uci_packets/src/lib.rs`,
//! `uwb_core/src/uci/uci_manager.rs`. Session tokens are either the v1
//! ID or the handle returned by SESSION_INIT on a v2 device. A command
//! response alone never implies that a session has become active.

use crate::{
    Cursor, Error, Id, Kind, Message, Notice, Peer, Result,
    ranging::Address,
    response::{DeviceInfo, Tlvs},
};

/// Version-dependent formats in the same GID and OID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// Session IDs, multicast replies without per-peer status.
    V1,
    /// Session handles and short multicast status entries.
    V2,
}
impl DeviceInfo<'_> {
    /// UCI major version is in the low byte. Select the wire layout
    /// used by the corresponding capability and notification parsers.
    pub const fn version(self) -> Version {
        if self.uci & 255 >= 2 {
            Version::V2
        } else {
            Version::V1
        }
    }
}
impl Version {
    /// Maximum DATA packet payload, including the application header
    /// in the first packet. Absent capabilities select the HAL default
    /// of 255. Reject ambiguous, zero and malformed limits.
    pub fn data_limit(self, caps: Tlvs<'_>) -> Result<u16> {
        let tag = match self {
            Self::V1 => 0x13,
            Self::V2 => 1,
        };
        let mut value = None;
        for field in caps.filter(|v| v.id == tag) {
            let bytes = field.value.try_into().map_err(|_| Error::Length)?;
            let limit = u16::from_le_bytes(bytes);
            if limit == 0 || value.replace(limit).is_some() {
                return Err(Error::Field);
            }
        }
        Ok(value.unwrap_or(255))
    }
}

/// Session state from SESSION_STATUS_NTF.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    /// Allocated.
    Init = 0,
    /// No longer bound. The token can subsequently be reused.
    Deinit = 1,
    /// Ranging or data transfer is active.
    Active = 2,
    /// Ranging stopped or configuration complete.
    Idle = 3,
}
impl State {
    /// Decode a standardized state byte.
    pub const fn parse(raw: u8) -> Result<Self> {
        match raw {
            0 => Ok(Self::Init),
            1 => Ok(Self::Deinit),
            2 => Ok(Self::Active),
            3 => Ok(Self::Idle),
            _ => Err(Error::Field),
        }
    }
}

/// One session's data flow control. The controller grants permission
/// for a single packet at a time, including continuation fragments.
/// Feed notifications in order. Discard this value after hardware reset.
pub struct Flow {
    token: u32,
    state: State,
    credit: bool,
}
impl Flow {
    /// A newly allocated, inactive session.
    pub const fn new(token: u32) -> Self {
        Self {
            token,
            state: State::Init,
            credit: false,
        }
    }
    /// Device token.
    pub const fn token(&self) -> u32 {
        self.token
    }
    /// Last reported session state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// True when one data packet may be submitted.
    pub const fn available(&self) -> bool {
        self.credit
    }
    /// Apply matching session events. Returns false for unrelated
    /// notifications. A stale active notification cannot reopen a
    /// deinitialized token or recreate a consumed credit.
    pub fn update(&mut self, notice: &Notice<'_>) -> Result<bool> {
        match *notice {
            Notice::Session { token, state, .. } if token == self.token => {
                let new = State::parse(state)?;
                if self.state == State::Deinit && new != State::Deinit {
                    return Err(Error::Mismatch);
                }
                if new != self.state {
                    self.credit = new == State::Active;
                    self.state = new;
                }
            }
            Notice::Credit { token, available } if token == self.token => {
                self.credit = self.state == State::Active && available;
            }
            _ => return Ok(false),
        }
        Ok(true)
    }
    /// Reserve the credit immediately before submitting one UCI
    /// DATA fragment. Never reclaim one on an ambiguous bus failure.
    pub fn take(&mut self) -> bool {
        core::mem::take(&mut self.credit)
    }
}

/// An application session sharing the slots of a hybrid controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Phase {
    /// Session token.
    pub token: u32,
    /// First slot index.
    pub start: u16,
    /// Last slot index.
    pub end: u16,
    /// Hybrid controller phase control.
    pub control: u8,
    /// Peer MAC.
    pub address: Address,
}
/// Data transfer phase list entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Allocation<'a> {
    /// Peer MAC.
    pub address: Address,
    /// Bitmap in wire order, with width selected by the common control.
    pub slots: &'a [u8],
    /// Withdraw this peer's transfer allocation.
    pub stop: bool,
}
/// Session configuration commands with a counted list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Schedule<'a> {
    /// Active ranging round indices of a downlink TDoA tag.
    Rounds(&'a [u8]),
    /// Hybrid UWB controller phases.
    Controller(&'a [Phase]),
    /// Session tokens for a hybrid UWB controlee.
    Controlee(&'a [u32]),
    /// Data transfer phase configuration.
    Data {
        /// DTPCM repetition count.
        repetition: u8,
        /// Bit 0 selects extended MAC. Bits 3..1 select log₂(bitmap bytes).
        control: u8,
        /// One allocation per peer.
        peers: &'a [Allocation<'a>],
    },
}
fn width(address: Address) -> usize {
    match address {
        Address::Short(_) => 2,
        Address::Extended(_) => 8,
    }
}
fn mac(address: Address, out: &mut [u8]) {
    match address {
        Address::Short(v) => out.copy_from_slice(&v.to_le_bytes()),
        Address::Extended(v) => out.copy_from_slice(&v.to_le_bytes()),
    }
}
fn count(n: usize) -> Result<usize> {
    u8::try_from(n).map(usize::from).map_err(|_| Error::Length)
}
impl Schedule<'_> {
    pub(crate) const fn opcode(self) -> u8 {
        match self {
            Self::Rounds(_) => 9,
            Self::Controller(_) => 12,
            Self::Controlee(_) => 13,
            Self::Data { .. } => 14,
        }
    }
    pub(crate) fn size(self) -> Result<usize> {
        Ok(match self {
            Self::Rounds(v) => 1 + count(v.len())?,
            Self::Controller(v) => {
                count(v.len())?;
                let mut n = 1;
                for phase in v {
                    if phase.start > phase.end {
                        return Err(Error::Field);
                    }
                    n += 9 + width(phase.address);
                }
                n
            }
            Self::Controlee(v) => 1 + 4 * count(v.len())?,
            Self::Data { control, peers, .. } => {
                let n = count(peers.len())?;
                let addr = if control & 1 == 0 { 2 } else { 8 };
                let bitmap = 1 << ((control >> 1) & 7);
                if peers
                    .iter()
                    .any(|p| width(p.address) != addr || p.slots.len() != bitmap)
                {
                    return Err(Error::Length);
                }
                3 + n * (addr + bitmap + 1)
            }
        })
    }
    // The caller preflights size before obtaining the exact output slice.
    pub(crate) fn write(self, out: &mut [u8]) {
        match self {
            Self::Rounds(v) => {
                out[0] = v.len() as u8;
                out[1..].copy_from_slice(v);
            }
            Self::Controller(v) => {
                out[0] = v.len() as u8;
                let mut i = 1;
                for p in v {
                    let end = i + 9 + width(p.address);
                    out[i..i + 4].copy_from_slice(&p.token.to_le_bytes());
                    out[i + 4..i + 6].copy_from_slice(&p.start.to_le_bytes());
                    out[i + 6..i + 8].copy_from_slice(&p.end.to_le_bytes());
                    out[i + 8] = p.control;
                    mac(p.address, &mut out[i + 9..end]);
                    i = end;
                }
            }
            Self::Controlee(v) => {
                out[0] = v.len() as u8;
                for (token, dst) in v.iter().zip(out[1..].as_chunks_mut::<4>().0.iter_mut()) {
                    dst.copy_from_slice(&token.to_le_bytes());
                }
            }
            Self::Data {
                repetition,
                control,
                peers,
            } => {
                out[..3].copy_from_slice(&[repetition, control, peers.len() as u8]);
                let mut i = 3;
                for p in peers {
                    let at = i + width(p.address);
                    let end = at + p.slots.len();
                    mac(p.address, &mut out[i..at]);
                    out[at..end].copy_from_slice(p.slots);
                    out[end] = u8::from(p.stop);
                    i = end + 1;
                }
            }
        }
    }
}

/// Caller-provisioned multicast entry with a 16- or 32-byte sub-session
/// key. Keep this input and encoded buffers private. Clear buffers after
/// transfer and on cancellation.
pub struct Member<'a, const N: usize> {
    /// Peer and sub-session ID.
    pub peer: Peer,
    /// Issuer-provided material for this entry.
    pub material: &'a [u8; N],
}
/// Form the UCI v2 multicast add request. This copies each entry
/// to caller-owned private scratch space. Supply a single common size.
pub fn members<'a, const N: usize>(
    token: u32,
    entries: &[Member<'_, N>],
    dst: &'a mut [u8],
) -> Result<Message<'a>> {
    let action = match N {
        16 => 2,
        32 => 3,
        _ => return Err(Error::Field),
    };
    let n = count(entries.len())?;
    let out = dst.get_mut(..6 + n * (6 + N)).ok_or(Error::Short)?;
    out[..4].copy_from_slice(&token.to_le_bytes());
    out[4] = action;
    out[5] = n as u8;
    for (entry, d) in entries.iter().zip(out[6..].chunks_exact_mut(6 + N)) {
        d[..2].copy_from_slice(&entry.peer.address.to_le_bytes());
        d[2..6].copy_from_slice(&entry.peer.subsession.to_le_bytes());
        d[6..].copy_from_slice(entry.material);
    }
    Ok(Message {
        id: Id::command(1, 7),
        payload: out,
    })
}

/// One multicast status from an update notification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Short MAC.
    pub address: u16,
    /// Sub-session ID on v1.
    pub subsession: Option<u32>,
    /// Controller status for this member.
    pub status: u8,
}
/// Validated, version-specific multicast status list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Multicast<'a> {
    token: u32,
    remaining: Option<u8>,
    values: &'a [u8],
}
impl<'a> Multicast<'a> {
    /// Parse SESSION_UPDATE_CONTROLLER_MULTICAST_LIST_NTF. The version
    /// is external because length alone cannot disambiguate all lists.
    pub fn parse(version: Version, msg: Message<'a>) -> Result<Self> {
        if msg.id
            != (Id {
                kind: Kind::Notification,
                group: 1,
                opcode: 7,
            })
        {
            return Err(Error::Mismatch);
        }
        let mut cursor = Cursor(msg.payload);
        let token = cursor.u32()?;
        let remaining = if version == Version::V1 {
            Some(cursor.u8()?)
        } else {
            None
        };
        let n = usize::from(cursor.u8()?);
        if cursor.0.len() != n * if remaining.is_some() { 7 } else { 3 } {
            return Err(Error::Length);
        }
        Ok(Self {
            token,
            remaining,
            values: cursor.0,
        })
    }
    /// Session token.
    pub const fn token(&self) -> u32 {
        self.token
    }
    /// Remaining list capacity on v1.
    pub const fn remaining(&self) -> Option<u8> {
        self.remaining
    }
}
impl Iterator for Multicast<'_> {
    type Item = Status;
    fn next(&mut self) -> Option<Status> {
        let mut c = Cursor(self.values);
        let address = c.u16().ok()?;
        let subsession = if self.remaining.is_some() {
            Some(c.u32().ok()?)
        } else {
            None
        };
        let status = c.u8().ok()?;
        self.values = c.0;
        Some(Status {
            address,
            subsession,
            status,
        })
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.values.len() / if self.remaining.is_some() { 7 } else { 3 };
        (n, Some(n))
    }
}
impl ExactSizeIterator for Multicast<'_> {}
impl core::iter::FusedIterator for Multicast<'_> {}
