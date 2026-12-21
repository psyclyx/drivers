//! Standard power range offers and requests from Linux usb/pd.h.
//! Units are mV, mA and mW. Callers own cable ratings, thermal limits,
//! physical source and sink capabilities, negotiation and timers.
use crate::{Error, Header, Message, Result, Revision, data};
/// Offer from a source capability message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Offer {
    /// Fixed supply.
    Fixed {
        /// Output voltage.
        mv: u32,
        /// Maximum current.
        ma: u32,
        /// Flags and peak current bits in their original positions.
        flags: u32,
    },
    /// Variable supply.
    Variable {
        /// Minimum voltage.
        min: u32,
        /// Maximum voltage.
        max: u32,
        /// Maximum current.
        ma: u32,
    },
    /// Battery supply.
    Battery {
        /// Minimum voltage.
        min: u32,
        /// Maximum voltage.
        max: u32,
        /// Maximum power.
        mw: u32,
    },
    /// Programmable power supply APDO.
    Pps {
        /// Minimum voltage.
        min: u32,
        /// Maximum voltage.
        max: u32,
        /// Maximum current.
        ma: u32,
        /// Source is power limited.
        limited: bool,
    },
}
fn units(value: u32, step: u32, max: u32) -> Option<u32> {
    if value == 0 || !value.is_multiple_of(step) || value / step > max {
        None
    } else {
        Some(value / step)
    }
}
fn range(min: u32, max: u32, step: u32, bits: u32) -> Result<(u32, u32)> {
    if min > max {
        return Err(Error::Offer);
    }
    let scale = |value| units(value, step, bits).ok_or(Error::Offer);
    Ok((scale(min)?, scale(max)?))
}
impl Offer {
    /// Convert an ordinary PDO or PPS APDO to physical units.
    pub fn decode(word: u32) -> Result<Self> {
        let min = ((word >> 10) & 0x3ff) * 50;
        let max = ((word >> 20) & 0x3ff) * 50;
        let ma = (word & 0x3ff) * 10;
        let offer = match word >> 30 {
            0 => Self::Fixed {
                mv: min,
                ma,
                flags: word & 0x3ff0_0000,
            },
            1 => Self::Battery {
                min,
                max,
                mw: (word & 0x3ff) * 250,
            },
            2 => Self::Variable { min, max, ma },
            _ if word & 0x3601_0080 == 0 => Self::Pps {
                min: ((word >> 8) & 255) * 100,
                max: ((word >> 17) & 255) * 100,
                ma: (word & 127) * 50,
                limited: word & 0x0800_0000 != 0,
            },
            _ => return Err(Error::Offer),
        };
        offer.encode()?;
        Ok(offer)
    }
    /// Reject truncation, zero limits, reversed ranges and bad flags.
    pub fn encode(self) -> Result<u32> {
        let amps = |v| units(v, 10, 1023).ok_or(Error::Offer);
        Ok(match self {
            Self::Fixed { mv, ma, flags } => {
                if flags & !0x3ff0_0000 != 0 {
                    return Err(Error::Offer);
                }
                flags | (units(mv, 50, 1023).ok_or(Error::Offer)? << 10) | amps(ma)?
            }
            Self::Battery { min, max, mw } => {
                let (lo, hi) = range(min, max, 50, 1023)?;
                (1 << 30) | (hi << 20) | (lo << 10) | units(mw, 250, 1023).ok_or(Error::Offer)?
            }
            Self::Variable { min, max, ma } => {
                let (lo, hi) = range(min, max, 50, 1023)?;
                (2 << 30) | (hi << 20) | (lo << 10) | amps(ma)?
            }
            Self::Pps {
                min,
                max,
                ma,
                limited,
            } => {
                let (lo, hi) = range(min, max, 100, 255)?;
                (3 << 30)
                    | (u32::from(limited) << 27)
                    | (hi << 17)
                    | (lo << 8)
                    | units(ma, 50, 127).ok_or(Error::Offer)?
            }
        })
    }
}
/// Requested draw. This codec supports conventional non-giveback requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Draw {
    /// Operating and maximum current from a fixed or variable source.
    Current(u32, u32),
    /// Operating and maximum power from a battery source.
    Power(u32, u32),
    /// Programmable voltage and current.
    Pps(u32, u32),
}
/// Standard request data object.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// One-based object position.
    pub position: u8,
    /// Requested operating point.
    pub draw: Draw,
    /// USB communications capable.
    pub usb: bool,
    /// Sink does not require suspend.
    pub no_suspend: bool,
    /// Operating point does not satisfy all sink requirements.
    pub mismatch: bool,
}
fn pair(operating: u32, max: u32, step: u32, limit: u32, mismatch: bool) -> Result<u32> {
    // linux: tcpm_pd_check_request. Capability mismatch may declare
    // a higher *need*. The operating value must still fit the offer.
    if operating > limit || operating > max || (!mismatch && max > limit) {
        return Err(Error::Request);
    }
    let op = units(operating, step, 1023).ok_or(Error::Request)?;
    Ok((op << 10) | units(max, step, 1023).ok_or(Error::Request)?)
}
impl Request {
    /// Require the operating point to fit the offer. For mismatch
    /// requests the declared maximum may exceed the offered limit.
    /// A limited APDO may have an additional power cap in extended
    /// capabilities. Check that cap separately before transmission.
    pub fn encode(self, offer: Offer) -> Result<u32> {
        offer.encode()?;
        if !(1..=7).contains(&self.position) {
            return Err(Error::Request);
        }
        let fields = match (offer, self.draw) {
            (Offer::Fixed { ma, .. } | Offer::Variable { ma, .. }, Draw::Current(op, max)) => {
                pair(op, max, 10, ma, self.mismatch)?
            }
            (Offer::Battery { mw, .. }, Draw::Power(op, max)) => {
                pair(op, max, 250, mw, self.mismatch)?
            }
            (Offer::Pps { min, max, ma, .. }, Draw::Pps(mv, i))
                if (min..=max).contains(&mv) && i <= ma =>
            {
                (units(mv, 20, 0x7ff).ok_or(Error::Request)? << 9)
                    | units(i, 50, 127).ok_or(Error::Request)?
            }
            _ => return Err(Error::Request),
        };
        Ok((u32::from(self.position) << 28)
            | (u32::from(self.mismatch) << 26)
            | (u32::from(self.usb) << 25)
            | (u32::from(self.no_suspend) << 24)
            | fields)
    }
    /// Validate received requests, including object position, reserved bits
    /// and units, against the particular capabilities message.
    pub fn parse(word: u32, caps: &Message) -> Result<Self> {
        let position = ((word >> 28) & 7) as u8;
        let offer = caps.offer(position)?;
        let op = (word >> 10) & 1023;
        let max = word & 1023;
        let draw = match offer {
            Offer::Fixed { .. } | Offer::Variable { .. } => Draw::Current(op * 10, max * 10),
            Offer::Battery { .. } => Draw::Power(op * 250, max * 250),
            Offer::Pps { .. } => Draw::Pps(((word >> 9) & 0x7ff) * 20, (word & 127) * 50),
        };
        let req = Self {
            position,
            draw,
            usb: word & (1 << 25) != 0,
            no_suspend: word & (1 << 24) != 0,
            mismatch: word & (1 << 26) != 0,
        };
        if req.encode(offer)? != word {
            return Err(Error::Request);
        }
        Ok(req)
    }
}
impl Message {
    /// Extract a source PDO by one-based position.
    pub fn offer(&self, position: u8) -> Result<Offer> {
        if self.header().kind != data::SOURCE_CAP || !self.header().roles.source || position == 0 {
            return Err(Error::Offer);
        }
        let word = self.object(usize::from(position - 1)).ok_or(Error::Offer)?;
        let offer = Offer::decode(word)?;
        if matches!(offer, Offer::Pps { .. }) && self.header().roles.revision != Revision::R3 {
            return Err(Error::Offer);
        }
        Ok(offer)
    }
    /// Build the sink request for this capabilities message.
    pub fn request(&self, header: Header, req: Request) -> Result<Self> {
        if header.kind != data::REQUEST
            || header.roles.source
            || header.roles.revision > self.header().roles.revision
            || matches!(req.draw, Draw::Pps(..)) && header.roles.revision != Revision::R3
        {
            return Err(Error::Request);
        }
        Self::data(header, &[req.encode(self.offer(req.position)?)?])
    }
}
