//! PD 3.0 status queries and power-change notifications.
//! linux: `include/linux/usb/pd_{ado,ext_sdb}.h` and
//! `drivers/usb/pd/policy_engine.c`, snk_ready, handle_ext_msg.
use crate::{Error, Message, Result, Revision, data};

/// Source Capabilities Extended response.
pub const SOURCE_CAP_EXT: u8 = 1;
/// Status response.
pub const STATUS: u8 = 2;
/// PPS Status response.
pub const PPS_STATUS: u8 = 12;

/// Alert Data Object. The fixed and removable battery fields are bitmaps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Alert(pub u32);
impl Alert {
    /// Verify the header and extract the ADO.
    pub fn parse(m: &Message) -> Result<Self> {
        if m.header().roles.revision != Revision::R3
            || m.header().kind != data::ALERT
            || m.count() != 1
        {
            return Err(Error::Header);
        }
        m.object(0).map(Self).ok_or(Error::Length)
    }
    /// Battery status changed.
    pub const fn battery(self) -> bool {
        self.0 & (1 << 25) != 0
    }
    /// Overcurrent, overtemperature or overvoltage event.
    pub const fn fault(self) -> bool {
        self.0 & 0x4c00_0000 != 0
    }
    /// Source input or operating condition changed.
    pub const fn changed(self) -> bool {
        self.0 & 0x3000_0000 != 0
    }
    /// Batteries built into the partner.
    pub const fn fixed(self) -> u8 {
        ((self.0 >> 20) & 15) as u8
    }
    /// Batteries which can be changed while attached.
    pub const fn removable(self) -> u8 {
        ((self.0 >> 16) & 15) as u8
    }
}

fn body(m: &Message, kind: u8) -> Result<&[u8]> {
    if m.header().kind != kind || !m.is_extended() {
        return Err(Error::Header);
    }
    let c = m.chunk()?;
    if c.request || c.index != 0 || c.total != c.data.len() {
        return Err(Error::Chunk);
    }
    Ok(c.data)
}
/// Extended source ID and the Source PDP field. Source PDP bounds
/// power-limited PPS requests even when the current field permits more.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Source {
    /// USB vendor ID.
    pub vendor: u16,
    /// Product ID.
    pub product: u16,
    /// USB-IF XID.
    pub xid: u32,
    /// Standard power range PDP in watts. Zero is unusable.
    pub watts: u8,
}
impl Source {
    /// Accept the original 24-byte block and the later extended block
    /// with a separate EPR PDP byte. Ignore EPR on this SPR interface.
    pub fn parse(m: &Message) -> Result<Self> {
        if !m.header().roles.source {
            return Err(Error::Header);
        }
        let d = body(m, SOURCE_CAP_EXT)?;
        if !(24..=25).contains(&d.len()) {
            return Err(Error::Length);
        }
        Ok(Self {
            vendor: u16::from_le_bytes([d[0], d[1]]),
            product: u16::from_le_bytes([d[2], d[3]]),
            xid: u32::from_le_bytes([d[4], d[5], d[6], d[7]]),
            watts: d[23],
        })
    }
}
/// Extended Status Data Block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Raw internal temperature field.
    pub temperature: u8,
    /// Present input sources.
    pub inputs: u8,
    /// Battery inputs.
    pub battery: u8,
    /// Event flags.
    pub events: u8,
    /// Temperature status.
    pub thermal: u8,
    /// Power status, if present in this revision.
    pub power: Option<u8>,
    /// Operating state, if present in this revision.
    pub state: Option<u8>,
}
impl Status {
    /// Interpret the shared prefix of the five to seven byte block.
    pub fn parse(m: &Message) -> Result<Self> {
        let d = body(m, STATUS)?;
        if !(5..=7).contains(&d.len()) {
            return Err(Error::Length);
        }
        Ok(Self {
            temperature: d[0],
            inputs: d[1],
            battery: d[2],
            events: d[3],
            thermal: d[4],
            power: d.get(5).copied(),
            state: d.get(6).copied(),
        })
    }
    /// Overcurrent, overtemperature or overvoltage.
    pub const fn fault(self) -> bool {
        self.events & 0x0e != 0
    }
}
/// Four-byte PPS Status Data Block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pps(pub u32);
impl Pps {
    /// Interpret one complete source response.
    pub fn parse(m: &Message) -> Result<Self> {
        if !m.header().roles.source {
            return Err(Error::Header);
        }
        let bytes = body(m, PPS_STATUS)?.try_into().map_err(|_| Error::Length)?;
        Ok(Self(u32::from_le_bytes(bytes)))
    }
    /// Output in mV or unavailable.
    pub const fn mv(self) -> Option<u32> {
        match self.0 & 0xffff {
            0xffff => None,
            v => Some(v * 20),
        }
    }
    /// Output in mA or unavailable.
    pub const fn ma(self) -> Option<u32> {
        match (self.0 >> 16) & 0xff {
            0xff => None,
            i => Some(i * 50),
        }
    }
    /// Present temperature flag.
    pub const fn thermal(self) -> u8 {
        ((self.0 >> 25) & 3) as u8
    }
    /// Operating mode flag, asserted in current limit.
    pub const fn limited(self) -> bool {
        self.0 & (1 << 27) != 0
    }
}
