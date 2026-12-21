//! Broadcom 16-bit channel specification.
//! linux: `include/bcmwifi_channels.h` and `bcmwifi_channels.c`,
//! wf_create_8080MHz_chspec, wf_create_320MHz_chspec and
//! wf_chspec_primary20_chan.
use crate::{Invalid, Result};
use wlan::{Band, Channel, Definition, Width};

const FIVE_80: [u8; 7] = [42, 58, 106, 122, 138, 155, 171];
const SIX_320: [u8; 7] = [31, 95, 159, 0, 63, 127, 191];

fn identify(values: &[u8], value: u8) -> Result<u16> {
    values
        .iter()
        .position(|&n| n == value)
        .map(|i| i as u16)
        .ok_or_else(|| Invalid::Channel.into())
}
fn segment_id(center: Channel) -> Result<u16> {
    let n = center.number();
    match center.band() {
        Band::Ghz5 => identify(&FIVE_80, n),
        Band::Ghz6 if n % 16 == 7 && n <= 215 => Ok(u16::from(n / 16)),
        _ => Err(Invalid::Channel.into()),
    }
}
fn segment(band: Band, id: u16) -> Result<Channel> {
    let number = match band {
        Band::Ghz5 => *FIVE_80.get(usize::from(id)).ok_or(Invalid::Channel)?,
        Band::Ghz6 if id < 14 => 7 + 16 * id as u8,
        _ => return Err(Invalid::Channel.into()),
    };
    Channel::new(band, number).ok_or_else(|| Invalid::Channel.into())
}

/// Encode a channel. Puncturing is a separate field and must be zero
/// here. For 80+80 the first segment contains the primary channel.
pub fn encode(c: Definition) -> Result<u16> {
    if c.punctured() != 0 {
        return Err(Invalid::Channel.into());
    }
    let center = c.center();
    let band = match center.band() {
        Band::Ghz2 => 0,
        Band::Ghz5 => 0xc000,
        Band::Ghz6 => 0x4000,
    };
    let primary = u16::from(c.position());
    let width = match c.width() {
        Width::Mhz20 => 0x1000,
        Width::Mhz40 => 0x1800,
        Width::Mhz80 => 0x2000,
        Width::Mhz160 => 0x2800,
        Width::Mhz80P80 => {
            return Ok(band
                | 0x3000
                | primary << 8
                | segment_id(center)?
                | segment_id(c.second().ok_or(Invalid::Channel)?)? << 4);
        }
        Width::Mhz320 => return Ok(band | primary << 7 | identify(&SIX_320, center.number())?),
    };
    Ok(band | width | primary << 8 | u16::from(center.number()))
}

/// Decode, reconstruct the primary frequency and validate the resulting
/// geometry. Regulatory constraints are applied separately by the caller.
pub fn decode(raw: u16) -> Result<Definition> {
    let band = match raw & 0xc000 {
        0 => Band::Ghz2,
        0xc000 => Band::Ghz5,
        0x4000 => Band::Ghz6,
        _ => return Err(Invalid::Channel.into()),
    };
    let width = match raw & 0x3800 {
        0x1000 => Width::Mhz20,
        0x1800 => Width::Mhz40,
        0x2000 => Width::Mhz80,
        0x2800 => Width::Mhz160,
        0x3000 => Width::Mhz80P80,
        0 if band == Band::Ghz6 && raw & 0x78 == 0 => Width::Mhz320,
        _ => return Err(Invalid::Channel.into()),
    };
    let channel = |n| Channel::new(band, n).ok_or(Invalid::Channel);
    let sb = (raw >> 8) & 7;
    let (center, second, slot) = match width {
        Width::Mhz80P80 => (
            segment(band, raw & 15)?,
            Some(segment(band, (raw >> 4) & 15)?),
            sb,
        ),
        Width::Mhz320 => (
            channel(*SIX_320.get(usize::from(raw & 7)).ok_or(Invalid::Channel)?)?,
            None,
            (raw >> 7) & 15,
        ),
        _ => (channel(raw as u8)?, None, sb),
    };
    let primary = Channel::from_mhz(center.mhz() - width.segment() / 2 + 10 + slot * 20)
        .ok_or(Invalid::Channel)?;
    Definition::new(primary, center, second, width, 0).ok_or_else(|| Invalid::Channel.into())
}
