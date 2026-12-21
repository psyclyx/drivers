//! Power Data Object tables. Validate local policy once and keep partner
//! position numbers stable even if a newer APDO format appears.
//! linux: `tcpm.c`, tcpm_validate_caps and tcpm_pd_check_request.
use crate::{
    Error, Header, Message, Result, Revision, data,
    power::{Offer, Request},
};

/// Fixed PDO flags. Sink and source meanings differ in the high bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fixed(pub u32);
impl Fixed {
    /// Power role swaps supported.
    pub const fn dual_power(self) -> bool {
        self.0 & (1 << 29) != 0
    }
    /// USB data supported.
    pub const fn usb(self) -> bool {
        self.0 & (1 << 26) != 0
    }
    /// Data role swaps supported.
    pub const fn dual_data(self) -> bool {
        self.0 & (1 << 25) != 0
    }
    /// Externally powered.
    pub const fn external(self) -> bool {
        self.0 & (1 << 27) != 0
    }
    /// Source supports USB suspend.
    pub const fn suspend(self) -> bool {
        self.0 & (1 << 28) != 0
    }
    /// Sink's required current after a fast role swap. The default
    /// current depends on the controller's USB configuration.
    pub const fn fast_swap(self, default_ma: u32) -> Option<u32> {
        match (self.0 >> 23) & 3 {
            1 => Some(default_ma),
            2 => Some(1500),
            3 => Some(3000),
            _ => None,
        }
    }
}

/// Validated local sink or source PDOs in transmission order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Caps {
    words: [u32; 7],
    ordinary: u8,
    count: u8,
}
impl Caps {
    /// Check encoding and order for the local SPR list. Start with
    /// vSafe5V and omit unsupported APDOs.
    pub fn new(pdos: &[u32]) -> Result<Self> {
        if !(1..=7).contains(&pdos.len()) {
            return Err(Error::Length);
        }
        let mut words = [0; 7];
        let mut ordinary = 0;
        let mut prev = None;
        for (i, &word) in pdos.iter().enumerate() {
            let offer = Offer::decode(word)?;
            if let Some(p) = prev {
                if !ordered(p, offer) {
                    return Err(Error::Offer);
                }
            } else if !matches!(offer, Offer::Fixed { mv: 5000, .. }) {
                return Err(Error::Offer);
            }
            if !matches!(offer, Offer::Pps { .. }) {
                ordinary += 1;
            }
            prev = Some(offer);
            words[i] = word;
        }
        Ok(Self {
            words,
            ordinary,
            count: pdos.len() as u8,
        })
    }
    /// First fixed PDO.
    pub const fn fixed(self) -> Fixed {
        Fixed(self.words[0])
    }
    /// Exclude all APDOs for an older partner.
    pub fn words(&self, rev: Revision) -> &[u32] {
        let count = if rev == Revision::R3 {
            self.count
        } else {
            self.ordinary
        };
        &self.words[..usize::from(count)]
    }
    /// Serialize a source or sink capability message. A dual-role port
    /// may send the opposite role's capabilities when explicitly queried.
    pub fn message(&self, h: Header) -> Result<Message> {
        if !matches!(h.kind, data::SOURCE_CAP | data::SINK_CAP) {
            return Err(Error::Header);
        }
        Message::data(h, self.words(h.roles.revision))
    }
}
fn ordered(a: Offer, b: Offer) -> bool {
    match (a, b) {
        (Offer::Fixed { mv: low1, .. }, Offer::Fixed { mv: low2, .. }) => low1 < low2,
        (
            Offer::Battery {
                min: low1,
                max: high1,
                ..
            },
            Offer::Battery {
                min: low2,
                max: high2,
                ..
            },
        )
        | (
            Offer::Variable {
                min: low1,
                max: high1,
                ..
            },
            Offer::Variable {
                min: low2,
                max: high2,
                ..
            },
        ) => low1 < low2 || low1 == low2 && high1 != high2,
        (
            Offer::Pps {
                min: low1,
                max: high1,
                ma: ma1,
                ..
            },
            Offer::Pps {
                min: low2,
                max: high2,
                ma: ma2,
                ..
            },
        ) => high1 < high2 || high1 == high2 && (low1, ma1) != (low2, ma2),
        (Offer::Fixed { .. }, _)
        | (Offer::Battery { .. }, Offer::Variable { .. } | Offer::Pps { .. })
        | (Offer::Variable { .. }, Offer::Pps { .. }) => true,
        _ => false,
    }
}
/// A partner's first capability. Requiring only the first fixed PDO here
/// allows a host to skip unknown later objects without renumbering them.
pub fn first(caps: &Message) -> Result<Fixed> {
    if !matches!(caps.header().kind, data::SOURCE_CAP | data::SINK_CAP) {
        return Err(Error::Header);
    }
    let word = caps.object(0).ok_or(Error::Length)?;
    if matches!(Offer::decode(word)?, Offer::Fixed { mv: 5000, .. }) {
        Ok(Fixed(word))
    } else {
        Err(Error::Offer)
    }
}

/// A received non-giveback Request with optional capability flags.
/// The EPR capability bit alone never authorizes EPR.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rdo {
    /// Validated request against the advertised source PDOs.
    pub request: Request,
    /// Sink supports unchunked extended messages.
    pub unchunked: bool,
    /// Sink is EPR capable.
    pub epr: bool,
}
impl Rdo {
    /// Check role, revision, length, reserved fields and operating value.
    pub fn parse(m: &Message, caps: &Message) -> Result<Self> {
        let h = m.header();
        if h.kind != data::REQUEST
            || h.roles.source
            || h.roles.revision > caps.header().roles.revision
            || m.count() != 1
        {
            return Err(Error::Request);
        }
        let word = m.object(0).ok_or(Error::Request)?;
        let flags = if h.roles.revision == Revision::R3 {
            (1 << 23) | (1 << 22)
        } else {
            0
        };
        let request = Request::parse(word & !flags, caps)?;
        if h.roles.revision != Revision::R3 && matches!(request.draw, crate::power::Draw::Pps(..)) {
            return Err(Error::Request);
        }
        Ok(Self {
            request,
            unchunked: word & (1 << 23) != 0,
            epr: word & (1 << 22) != 0,
        })
    }
}
