//! NCI RF discovery and activated links.
//!
//! Linux: nci_rf_disc_map_cmd, nci_rf_disc_cmd, nci_rf_discover_ntf,
//! nci_rf_intf_activated_ntf, nci_rf_deactivate_ntf. AOSP:
//! nfc_ncif_decode_rf_params. Protocol, interface and mode identifiers
//! are open sets. Preserve vendor extensions on receive.
use crate::{
    Command, Error,
    connection::{Connection, RF},
    op,
    params::{self, List, Tlv},
};

/// NCI RF protocol numbers.
pub mod protocol {
    /// Type 1 Tag.
    pub const T1T: u8 = 1;
    /// Type 2 Tag.
    pub const T2T: u8 = 2;
    /// Type 3 Tag.
    pub const T3T: u8 = 3;
    /// ISO 14443-4.
    pub const ISO_DEP: u8 = 4;
    /// NFC peer-to-peer.
    pub const NFC_DEP: u8 = 5;
    /// Type 5 Tag.
    pub const T5T: u8 = 6;
}
/// NCI RF interface numbers.
pub mod interface {
    /// Direct path to the NFCEE.
    pub const DIRECT: u8 = 0;
    /// Frame interface.
    pub const FRAME: u8 = 1;
    /// ISO 14443-4 interface.
    pub const ISO_DEP: u8 = 2;
    /// Peer-to-peer interface.
    pub const NFC_DEP: u8 = 3;
}
/// RF technology and mode (bit 7 selects listen).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mode(pub u8);
impl Mode {
    /// Passive A polling.
    pub const POLL_A: Self = Self(0);
    /// Passive B polling.
    pub const POLL_B: Self = Self(1);
    /// Passive F polling.
    pub const POLL_F: Self = Self(2);
    /// Passive V polling.
    pub const POLL_V: Self = Self(6);
    /// Passive A listen.
    pub const LISTEN_A: Self = Self(0x80);
    /// Passive B listen.
    pub const LISTEN_B: Self = Self(0x81);
    /// Passive F listen.
    pub const LISTEN_F: Self = Self(0x82);
    /// Passive V listen.
    pub const LISTEN_V: Self = Self(0x86);
    /// An external reader drives the field.
    pub const fn listening(self) -> bool {
        self.0 & 0x80 != 0
    }
}
/// Discovery map direction mask.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Direction {
    /// Poll.
    Poll = 1,
    /// Listen.
    Listen = 2,
    /// Both poll and listen.
    Both = 3,
}
/// Host-supplied RF mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Map {
    /// RF protocol identifier.
    pub protocol: u8,
    /// Applicability of this entry.
    pub direction: Direction,
    /// Selected controller interface.
    pub interface: u8,
}
/// One discovery schedule entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scan {
    /// RF technology and mode.
    pub mode: Mode,
    /// Discovery frequency in cycles.
    pub frequency: u8,
}
fn entries<'a, T, const N: usize>(
    out: &'a mut [u8],
    items: &[T],
    encode: impl Fn(&T) -> [u8; N],
) -> Result<&'a [u8], Error> {
    let count = u8::try_from(items.len()).map_err(|_| Error::Length)?;
    let b = out.get_mut(..1 + items.len() * N).ok_or(Error::Space)?;
    b[0] = count;
    for (slot, item) in b[1..].as_chunks_mut::<N>().0.iter_mut().zip(items) {
        *slot = encode(item);
    }
    Ok(b)
}
/// Encode RF_DISCOVER_MAP_CMD.
pub fn map<'a>(out: &'a mut [u8], items: &[Map]) -> Result<Command<'a>, Error> {
    Command::new(
        op::DISCOVER_MAP,
        entries(out, items, |m| [m.protocol, m.direction as u8, m.interface])?,
    )
}
/// Encode RF_DISCOVER_CMD. The caller selects the modes and duty cycle.
pub fn discover<'a>(out: &'a mut [u8], items: &[Scan]) -> Result<Command<'a>, Error> {
    Command::new(
        op::DISCOVER,
        entries(out, items, |m| [m.mode.0, m.frequency])?,
    )
}
/// RF_PARAMETER_UPDATE_CMD.
pub fn update<'a>(out: &'a mut [u8], items: &[Tlv<'_>]) -> Result<Command<'a>, Error> {
    Command::new(op::PARAMETER_UPDATE, List::encode(out, items)?)
}
/// RF_T3T_POLLING_CMD payload. The system code uses big-endian byte order.
pub const fn poll_t3t(system: u16, request: u8, slots: u8) -> [u8; 4] {
    let [a, b] = system.to_be_bytes();
    [a, b, request, slots]
}
/// RF technology-specific parameters.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Technology<'a> {
    /// Technology and mode.
    pub mode: Mode,
    /// Raw bytes after their length.
    pub bytes: &'a [u8],
}
impl core::fmt::Debug for Technology<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Technology")
            .field("mode", &self.mode)
            .field("length", &self.bytes.len())
            .finish_non_exhaustive()
    }
}
/// Parsed passive-poll or listen parameters for common technologies.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Parameters<'a> {
    /// A polling.
    PollA {
        /// SENS_RES in wire order.
        sense: &'a [u8; 2],
        /// NFCID1.
        id: &'a [u8],
        /// SEL_RES when supplied.
        select: Option<u8>,
        /// Type 1 Tag HR0 and HR1, when present.
        hr: Option<&'a [u8; 2]>,
    },
    /// B polling, SENSB_RES bytes.
    PollB(&'a [u8]),
    /// F polling.
    PollF {
        /// Bit-rate code.
        rate: u8,
        /// SENSF_RES.
        sense: &'a [u8],
    },
    /// V polling.
    PollV {
        /// Response flags.
        flags: u8,
        /// Data storage format identifier.
        dsfid: u8,
        /// ISO 15693 UID, in transmitted order.
        uid: &'a [u8; 8],
    },
    /// F listening, local NFCID2 when supplied.
    ListenF(&'a [u8]),
    /// Other listen, active or vendor-specific parameters.
    Other(Technology<'a>),
}
impl<'a> Technology<'a> {
    /// Parse common passive modes. An unknown mode preserves the raw bytes.
    pub fn decode(self) -> Result<Parameters<'a>, Error> {
        match self.mode {
            Mode::POLL_A => {
                let (sense, tail) = self.bytes.split_first_chunk::<2>().ok_or(Error::Length)?;
                let (id, tail) = params::field(tail)?;
                let (sel, tail) = params::field(tail)?;
                if !matches!(id.len(), 0 | 4 | 7 | 10) || sel.len() > 1 {
                    return Err(Error::Length);
                }
                let hr = match tail {
                    [] | [0] => None,
                    [2, data @ ..] => Some(data.try_into().map_err(|_| Error::Length)?),
                    _ => return Err(Error::Length),
                };
                Ok(Parameters::PollA {
                    sense,
                    id,
                    select: sel.first().copied(),
                    hr,
                })
            }
            Mode::POLL_B => Ok(Parameters::PollB(sized(self.bytes, &[11, 12])?)),
            Mode::POLL_F => {
                let (&rate, rest) = self.bytes.split_first().ok_or(Error::Length)?;
                Ok(Parameters::PollF {
                    rate,
                    sense: sized(rest, &[16, 18])?,
                })
            }
            Mode::POLL_V => {
                let (&[flags, dsfid], rest) =
                    self.bytes.split_first_chunk::<2>().ok_or(Error::Length)?;
                Ok(Parameters::PollV {
                    flags,
                    dsfid,
                    uid: rest.try_into().map_err(|_| Error::Length)?,
                })
            }
            Mode::LISTEN_F => Ok(Parameters::ListenF(sized(self.bytes, &[0, 8])?)),
            _ => Ok(Parameters::Other(self)),
        }
    }
}
fn sized<'a>(bytes: &'a [u8], sizes: &[usize]) -> Result<&'a [u8], Error> {
    let (value, tail) = params::field(bytes)?;
    if !tail.is_empty() || !sizes.contains(&value.len()) {
        return Err(Error::Length);
    }
    Ok(value)
}
/// Notification type at the end of RF_DISCOVER_NTF.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boundary {
    /// Last discovery.
    Last,
    /// Last discovery after early termination by the NFCC.
    Aborted,
    /// More discoveries follow.
    More,
}
/// RF_DISCOVER_NTF.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Discovery<'a> {
    /// Discovery identifier.
    pub id: u8,
    /// RF protocol.
    pub protocol: u8,
    /// Mode and raw parameters.
    pub technology: Technology<'a>,
    /// End marker.
    pub boundary: Boundary,
}
impl<'a> Discovery<'a> {
    /// Decode one notification including the trailing notification type.
    pub fn parse(data: &'a [u8]) -> Result<Self, Error> {
        let (&[id, protocol, mode], tail) = data.split_first_chunk::<3>().ok_or(Error::Length)?;
        let (bytes, last) = params::field(tail)?;
        let boundary = match last {
            [0] => Boundary::Last,
            [1] => Boundary::Aborted,
            [2] => Boundary::More,
            [_] => return Err(Error::Header),
            _ => return Err(Error::Length),
        };
        Ok(Self {
            id,
            protocol,
            technology: Technology {
                mode: Mode(mode),
                bytes,
            },
            boundary,
        })
    }
    /// RF_DISCOVER_SELECT_CMD payload for a host-selected interface.
    pub const fn select(self, interface: u8) -> [u8; 3] {
        [self.id, self.protocol, interface]
    }
}
/// RF_INTF_ACTIVATED_NTF. Technology and interface parameters are
/// delimited independently. The two RF modes may differ.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Activation<'a> {
    /// Discovery identifier.
    pub id: u8,
    /// RF interface.
    pub interface: u8,
    /// RF protocol.
    pub protocol: u8,
    /// Technology and activation mode.
    pub technology: Technology<'a>,
    /// RF data connection. None for an NFCEE direct link.
    pub connection: Option<Connection>,
    /// Mode during data exchange.
    pub data_mode: Mode,
    /// Transmit bit rate.
    pub tx_rate: u8,
    /// Receive bit rate.
    pub rx_rate: u8,
    /// Interface-specific activation parameters.
    pub parameters: &'a [u8],
}
impl<'a> Activation<'a> {
    /// Parse an assembled activation notification.
    pub fn parse(data: &'a [u8]) -> Result<Self, Error> {
        let (&[id, interface, protocol, mode, limit, credits], tail) =
            data.split_first_chunk::<6>().ok_or(Error::Length)?;
        let (bytes, tail) = params::field(tail)?;
        let (&[data_mode, tx_rate, rx_rate], tail) =
            tail.split_first_chunk::<3>().ok_or(Error::Length)?;
        let (parameters, rest) = params::field(tail)?;
        if !rest.is_empty() {
            return Err(Error::Length);
        }
        let connection = if interface == interface::DIRECT {
            None
        } else {
            Some(Connection::new(RF, limit, credits)?)
        };
        Ok(Self {
            id,
            interface,
            protocol,
            technology: Technology {
                mode: Mode(mode),
                bytes,
            },
            connection,
            data_mode: Mode(data_mode),
            tx_rate,
            rx_rate,
            parameters,
        })
    }
}
/// Command and notification deactivation type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Deactivate {
    /// Idle.
    Idle = 0,
    /// Sleep.
    Sleep = 1,
    /// Sleep after active communication.
    SleepAf = 2,
    /// Resume discovery.
    Discovery = 3,
}
impl Deactivate {
    /// Decode RF_DEACTIVATE_NTF into type and reason.
    pub const fn parse(data: &[u8]) -> Result<(Self, u8), Error> {
        let &[kind, reason] = data else {
            return Err(Error::Length);
        };
        let mode = match kind {
            0 => Self::Idle,
            1 => Self::Sleep,
            2 => Self::SleepAf,
            3 => Self::Discovery,
            _ => return Err(Error::Header),
        };
        Ok((mode, reason))
    }
}
