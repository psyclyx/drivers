//! WMI_REG_CHAN_LIST_CC_EVENTID dual-band regulatory update.
use super::{ByteSource, Message, PROTOCOL, Result, table, tag};
hw::flags! {
    /// Restrictions attached to a regulatory frequency range.
    pub struct Restriction(u16){
        /// Passive operation only.
        PASSIVE=0,"WMI_REG_FLAG_CHAN_NO_IR";
        /// Dynamic frequency selection required.
        RADAR=1,"WMI_REG_FLAG_CHAN_RADAR";
        /// OFDM prohibited.
        NO_OFDM=2,"WMI_REG_FLAG_CHAN_NO_OFDM";
        /// Restricted to indoor operation.
        INDOOR=3,"WMI_REG_FLAG_CHAN_INDOOR_ONLY";
    }
}
/// One channel range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rule {
    /// Lower frequency edge in MHz.
    pub start: u16,
    /// Upper frequency edge in MHz.
    pub end: u16,
    /// Maximum channel width in MHz.
    pub width: u16,
    /// Regulatory power in dBm.
    pub power: u8,
    /// Antenna gain in dB.
    pub antenna: u8,
    /// Firmware channel constraints.
    pub restrictions: Restriction,
}
fn rules(bytes: &[u8]) -> impl ExactSizeIterator<Item = Rule> + '_ {
    bytes.as_chunks::<16>().0.iter().map(|v| Rule {
        start: v.u16_at(4),
        end: v.u16_at(6),
        width: v.u16_at(8),
        power: v[10],
        antenna: v[11],
        restrictions: Restriction(v.u16_at(12)),
    })
}
/// Channel-specific FCC transmit limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fcc {
    /// Channel frequency in MHz.
    pub frequency: u16,
    /// Transmit power in dBm.
    pub power: u8,
}
/// Per-PHY report. Check the status before using its rules.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Country<'a> {
    /// Zero on success.
    pub status: u32,
    /// Physical radio index.
    pub phy: u32,
    /// Two-letter code and possible environment byte.
    pub alpha: [u8; 3],
    /// Total physical radio count.
    pub radios: u32,
    /// Firmware country ID.
    pub country: u32,
    /// Current domain pair.
    pub domain: u32,
    /// DFS region ID.
    pub dfs: u32,
    /// Bitset of disallowed PHY modes.
    pub disabled: u32,
    /// Minimum and maximum 2.4 GHz widths in MHz.
    pub low_width: [u32; 2],
    /// Minimum and maximum 5 GHz widths in MHz.
    pub high_width: [u32; 2],
    low: &'a [u8],
    high: &'a [u8],
    fcc: &'a [u8],
}
impl<'a> Country<'a> {
    pub(in crate::wmi) fn parse(m: Message<'a>) -> Result<Self> {
        let h = m.value(tag::REG_CHAN_LIST_CC_EVENT, 56)?;
        let n = h.u32_at(48);
        let total = n.checked_add(h.u32_at(52)).ok_or(PROTOCOL)?;
        let bytes = table(m, 0, Some(total), tag::REGULATORY_RULE_STRUCT, 16)?;
        let (low, high) = bytes.split_at(n as usize * 16);
        let fcc = table(m, 1, None, tag::REGULATORY_FCC_RULE_STRUCT, 8)?;
        if rules(bytes).any(|r| r.start >= r.end || r.width == 0) {
            return Err(PROTOCOL);
        }
        Ok(Self {
            status: h.u32_at(0),
            phy: h.u32_at(4),
            alpha: [h[8], h[9], h[10]],
            radios: h.u32_at(12),
            country: h.u32_at(16),
            domain: h.u32_at(20),
            dfs: h.u32_at(24),
            disabled: h.u32_at(28),
            low_width: [h.u32_at(32), h.u32_at(36)],
            high_width: [h.u32_at(40), h.u32_at(44)],
            low,
            high,
            fcc,
        })
    }
    /// Rules on the 2.4 GHz band.
    pub fn low(self) -> impl ExactSizeIterator<Item = Rule> + 'a {
        rules(self.low)
    }
    /// Rules on the 5 GHz band.
    pub fn high(self) -> impl ExactSizeIterator<Item = Rule> + 'a {
        rules(self.high)
    }
    /// Optional FCC per-channel limits.
    pub fn fcc(self) -> impl ExactSizeIterator<Item = Fcc> + 'a {
        self.fcc.as_chunks::<8>().0.iter().map(|v| Fcc {
            frequency: v.u16_at(4),
            power: v[6],
        })
    }
}
