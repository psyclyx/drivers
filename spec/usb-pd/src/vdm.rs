//! Structured vendor-defined messages for identity, alternate-mode
//! negotiation and attention. linux: `include/linux/usb/pd_vdo.h`.
use crate::{Error, Frame, Header, Message, Result, Revision, Sop, data};

/// USB PD SVID for Identity and SVID Discovery.
pub const USB_PD: u16 = 0xff00;
/// Discover Identity.
pub const IDENTITY: u8 = 1;
/// Discover SVIDs.
pub const SVIDS: u8 = 2;
/// Discover Modes.
pub const MODES: u8 = 3;
/// Enter Mode.
pub const ENTER: u8 = 4;
/// Exit Mode.
pub const EXIT: u8 = 5;
/// Attention.
pub const ATTENTION: u8 = 6;

/// Structured VDM version.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Version {
    /// PD 2.0.
    V1 = 0,
    /// PD 3.0.
    V2 = 4,
    /// PD 3.1.
    V2_1 = 5,
}
/// Command type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Initiator.
    Init,
    /// Acknowledged.
    Ack,
    /// Refused.
    Nak,
    /// Try again later.
    Busy,
}
/// Structured VDM header. The object position is one-based for modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vdm {
    /// Standard or vendor ID.
    pub svid: u16,
    /// Structured message version.
    pub version: Version,
    /// Mode position, zero for discovery, seven for Exit All.
    pub position: u8,
    /// Initiator or response.
    pub kind: Kind,
    /// Discovery, mode or SVID-specific command.
    pub command: u8,
}
impl Vdm {
    /// Check reserved combinations before constructing the first VDO.
    pub const fn encode(self) -> Result<u32> {
        let valid = match self.command {
            IDENTITY | SVIDS => self.position == 0 && self.svid == USB_PD,
            MODES => self.position == 0,
            ENTER | ATTENTION => self.position > 0 && self.position < 7,
            EXIT => self.position > 0 && self.position <= 7,
            16..=31 => self.position <= 7,
            _ => false,
        };
        if !valid
            || self.svid == 0
            || (self.command == ATTENTION && !matches!(self.kind, Kind::Init))
        {
            return Err(Error::Vdm);
        }
        Ok(((self.svid as u32) << 16)
            | 0x8000
            | ((self.version as u32) << 11)
            | ((self.position as u32) << 8)
            | ((self.kind as u32) << 6)
            | self.command as u32)
    }
    /// Decode a first VDO and verify the structured flag and reserved bits.
    pub fn decode(word: u32) -> Result<Self> {
        let version = match (word >> 11) & 15 {
            0 => Version::V1,
            4 => Version::V2,
            5 => Version::V2_1,
            _ => return Err(Error::Vdm),
        };
        let kind = match (word >> 6) & 3 {
            0 => Kind::Init,
            1 => Kind::Ack,
            2 => Kind::Nak,
            _ => Kind::Busy,
        };
        let h = Self {
            svid: (word >> 16) as u16,
            version,
            position: ((word >> 8) & 7) as u8,
            kind,
            command: (word & 31) as u8,
        };
        if h.encode()? != word {
            return Err(Error::Vdm);
        }
        Ok(h)
    }
    /// Check this VDM against its outer PD header and object count.
    fn check(self, header: Header, count: u8) -> Result<()> {
        if header.kind != data::VDM
            || header.roles.revision == Revision::R1
            || (header.roles.revision == Revision::R2 && self.version != Version::V1)
        {
            return Err(Error::Header);
        }
        let valid = match (self.kind, self.command) {
            (Kind::Busy | Kind::Nak, _)
            | (_, ENTER | EXIT)
            | (Kind::Init, IDENTITY | SVIDS | MODES) => count == 1,
            (Kind::Ack, IDENTITY) => count >= 4,
            (Kind::Ack, SVIDS | MODES) => count >= 2,
            _ => true,
        };
        if !valid {
            return Err(Error::Length);
        }
        Ok(())
    }
    /// Check a complete message. Additional VDOs are available through
    /// [`Message::object`] starting at index 1.
    pub fn parse(m: &Message) -> Result<Self> {
        let h = Self::decode(m.object(0).ok_or(Error::Vdm)?)?;
        h.check(m.header(), m.count())?;
        Ok(h)
    }
    /// Construct a VDM, including the structured header.
    pub fn message(self, header: Header, objects: &[u32]) -> Result<Message> {
        if objects.len() > 6 {
            return Err(Error::Length);
        }
        self.check(header, objects.len() as u8 + 1)?;
        let mut all = [0; 7];
        all[0] = self.encode()?;
        all[1..][..objects.len()].copy_from_slice(objects);
        Message::data(header, &all[..=objects.len()])
    }
    /// Match a response, including a negotiated version downgrade.
    pub fn answers(self, request: Self) -> bool {
        request.kind == Kind::Init
            && self.kind != Kind::Init
            && request.svid == self.svid
            && request.position == self.position
            && request.command == self.command
            && self.version <= request.version
    }
}
/// Acknowledged Discover Identity response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Identity header.
    pub id: u32,
    /// Certification status.
    pub xid: u32,
    /// Product VDO, if present.
    pub product: Option<u32>,
    /// Cable VDO 1 for a marked cable, if available.
    pub cable: Option<u32>,
}
impl Identity {
    /// Parse a product or marked cable according to the SOP tag.
    pub fn parse(frame: &Frame) -> Result<Self> {
        let m = &frame.message;
        let h = Vdm::parse(m)?;
        if h.command != IDENTITY || h.kind != Kind::Ack {
            return Err(Error::Vdm);
        }
        let id = m.object(1).ok_or(Error::Length)?;
        let xid = m.object(2).ok_or(Error::Length)?;
        let mut product = m.object(3);
        let mut cable = None;
        if matches!(frame.target, Sop::Prime | Sop::DoublePrime) && matches!((id >> 27) & 7, 3 | 4)
        {
            cable = if m.header().roles.revision == Revision::R2 {
                product.take()
            } else {
                m.object(4)
            };
            if cable.is_none() {
                return Err(Error::Length);
            }
        }
        Ok(Self {
            id,
            xid,
            product,
            cable,
        })
    }
    /// Alternate modes supported.
    pub const fn modal(self) -> bool {
        self.id & (1 << 26) != 0
    }
    /// VBUS current rating in mA, if explicitly marked.
    pub const fn cable_ma(self) -> Option<u32> {
        if let Some(word) = self.cable {
            match (word >> 5) & 3 {
                1 => Some(3000),
                2 => Some(5000),
                _ => None,
            }
        } else {
            None
        }
    }
}
/// Iterate an SVID discovery reply in wire order until its first zero.
/// A full twelve entries require another Discover SVIDs request.
pub fn svids(m: &Message) -> Result<impl Iterator<Item = u16> + '_> {
    let h = Vdm::parse(m)?;
    if h.command != SVIDS || h.kind != Kind::Ack {
        return Err(Error::Vdm);
    }
    Ok((1..usize::from(m.count()))
        .filter_map(|i| m.object(i))
        .flat_map(|word| [(word >> 16) as u16, word as u16])
        .take_while(|v| *v != 0))
}
