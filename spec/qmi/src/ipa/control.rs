//! Peripheral configuration, path clearance and endpoint announcements.
use super::{CLEAR, CONFIG, ENDPOINTS, RELEASE, put, word};
use crate::{
    Builder, Header, Kind, Message, ServiceError, ServiceResult,
    packed::{Array, Record},
    service,
};
/// Peripheral configuration request.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Config {
    /// Peripheral type.
    pub peripheral: Option<u32>,
    /// Hardware deaggregation available.
    pub deaggregation: Option<bool>,
    /// Maximum aggregate frame size.
    pub frame: Option<u32>,
    /// Ingress pipe mode.
    pub ingress: Option<u32>,
    /// Peripheral speed.
    pub speed: Option<u32>,
    /// Downlink accumulation time.
    pub downlink_time: Option<u32>,
    /// Downlink accumulation packet count.
    pub downlink_packets: Option<u32>,
    /// Downlink accumulation bytes.
    pub downlink_bytes: Option<u32>,
    /// Uplink accumulation time.
    pub uplink_time: Option<u32>,
    /// Hardware control flags.
    pub flags: Option<u32>,
    /// Uplink MSI event threshold.
    pub uplink_threshold: Option<u32>,
    /// Downlink MSI event threshold.
    pub downlink_threshold: Option<u32>,
    /// Uplink FIFO size.
    pub uplink_fifo: Option<u32>,
    /// Downlink FIFO size.
    pub downlink_fifo: Option<u32>,
    /// Downlink buffer size.
    pub downlink_buffer: Option<u32>,
}
impl Config {
    /// Write the peripheral configuration request.
    pub fn write(&self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, CONFIG))?;
        if let Some(v) = self.peripheral {
            w.u32(0x10, v)?;
        }
        if let Some(v) = self.deaggregation {
            w.u8(0x11, u8::from(v))?;
        }
        if let Some(v) = self.frame {
            w.u32(0x12, v)?;
        }
        if let Some(v) = self.ingress {
            w.u32(0x13, v)?;
        }
        if let Some(v) = self.speed {
            w.u32(0x14, v)?;
        }
        if let Some(v) = self.downlink_time {
            w.u32(0x15, v)?;
        }
        if let Some(v) = self.downlink_packets {
            w.u32(0x16, v)?;
        }
        if let Some(v) = self.downlink_bytes {
            w.u32(0x17, v)?;
        }
        if let Some(v) = self.uplink_time {
            w.u32(0x18, v)?;
        }
        if let Some(v) = self.flags {
            w.u32(0x19, v)?;
        }
        if let Some(v) = self.uplink_threshold {
            w.u32(0x1a, v)?;
        }
        if let Some(v) = self.downlink_threshold {
            w.u32(0x1b, v)?;
        }
        if let Some(v) = self.uplink_fifo {
            w.u32(0x1c, v)?;
        }
        if let Some(v) = self.downlink_fifo {
            w.u32(0x1d, v)?;
        }
        if let Some(v) = self.downlink_buffer {
            w.u32(0x1e, v)?;
        }
        Ok(w.finish()?)
    }
    /// Read the peripheral configuration request.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, CONFIG)?;
        msg.validate(
            &[],
            &[
                0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d,
                0x1e,
            ],
        )?;
        Ok(Self {
            peripheral: msg.optional_u32(0x10)?,
            deaggregation: super::flag(msg, 0x11)?,
            frame: msg.optional_u32(0x12)?,
            ingress: msg.optional_u32(0x13)?,
            speed: msg.optional_u32(0x14)?,
            downlink_time: msg.optional_u32(0x15)?,
            downlink_packets: msg.optional_u32(0x16)?,
            downlink_bytes: msg.optional_u32(0x17)?,
            uplink_time: msg.optional_u32(0x18)?,
            flags: msg.optional_u32(0x19)?,
            uplink_threshold: msg.optional_u32(0x1a)?,
            downlink_threshold: msg.optional_u32(0x1b)?,
            uplink_fifo: msg.optional_u32(0x1c)?,
            downlink_fifo: msg.optional_u32(0x1d)?,
            downlink_buffer: msg.optional_u32(0x1e)?,
        })
    }
}

/// Start or withdraw a request to flush modem data paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Clear {
    /// Enable forced clear for selected consumer bits.
    Enable {
        /// Request identifier.
        id: u32,
        /// Source pipe bitmap.
        sources: u32,
        /// Optional source throttling until released.
        throttle: Option<bool>,
    },
    /// Withdraw the request with this identifier.
    Release(u32),
}
impl Clear {
    /// Service message identifier.
    pub const fn id(self) -> u16 {
        match self {
            Self::Enable { .. } => CLEAR,
            Self::Release(_) => RELEASE,
        }
    }
    /// Encode the request.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        match self {
            Self::Enable {
                id,
                sources,
                throttle,
            } => {
                w.u32(1, sources)?;
                w.u32(2, id)?;
                if let Some(v) = throttle {
                    w.u8(0x10, u8::from(v))?;
                }
            }
            Self::Release(id) => w.u32(1, id)?,
        }
        Ok(w.finish()?)
    }
    /// Decode either request.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        match msg.header.id {
            CLEAR => {
                msg.validate(&[1, 2], &[0x10])?;
                Ok(Self::Enable {
                    id: msg.u32(2)?,
                    sources: msg.u32(1)?,
                    throttle: super::flag(msg, 0x10)?,
                })
            }
            RELEASE => {
                msg.validate(&[1], &[])?;
                Ok(Self::Release(msg.u32(1)?))
            }
            _ => Err(ServiceError::Unexpected(msg.header)),
        }
    }
}
/// Hardware endpoint announcement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    /// Interconnect type.
    pub interconnect: u32,
    /// Producer or consumer type.
    pub kind: u32,
    /// Physical endpoint ID.
    pub id: u32,
    /// State, 1 static, 2 connected, 3 disconnected.
    pub state: u32,
}

impl Record<16> for Endpoint {
    fn read(bytes: &[u8; 16], _: u8) -> ServiceResult<Self> {
        Ok(Self {
            interconnect: word(bytes, 0),
            kind: word(bytes, 4),
            id: word(bytes, 8),
            state: word(bytes, 12),
        })
    }
    fn write(&self, b: &mut [u8; 16], _: u8) -> ServiceResult<()> {
        put(b, 0, self.interconnect);
        put(b, 4, self.kind);
        put(b, 8, self.id);
        put(b, 12, self.state);
        Ok(())
    }
}
/// Endpoint list sent to the modem.
pub type Endpoints<'a> = Array<'a, Endpoint, 16>;
/// Advertise endpoint assignments.
pub fn announce(dst: &mut [u8], transaction: u16, entries: Endpoints<'_>) -> ServiceResult<usize> {
    let mut w = Builder::new(
        dst,
        Header {
            kind: Kind::Indication,
            transaction,
            id: ENDPOINTS,
        },
    )?;
    entries.write(&mut w, 0x10, 31)?;
    w.u32(0x11, entries.len() as u32)?;
    Ok(w.finish()?)
}
/// Require any explicit size to agree with the counted array.
pub fn endpoints(msg: Message<'_>) -> ServiceResult<Endpoints<'_>> {
    service::expect(msg, Kind::Indication, ENDPOINTS)?;
    msg.validate(&[], &[0x10, 0x11])?;
    let entries = Endpoints::optional(msg, 0x10, 31)?.unwrap_or(Endpoints::new(&[]));
    if msg
        .optional_u32(0x11)?
        .is_some_and(|n| n != entries.len() as u32)
    {
        return Err(ServiceError::Value(0x11));
    }
    Ok(entries)
}
