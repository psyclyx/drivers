//! linux: wmi_unified_sta_tlv.c send_sar_limit_cmd_tlv,
//! extract_sar_limit_event_tlv, wmi_unified_sta_param.h MAX_SAR_LIMIT_ROWS_SUPPORTED.
use super::{ByteSource, Command, Message, PARAM, PROTOCOL, Result, cmd, table, tag};

/// Maximum complete table in a single transaction.
pub const MAX_LIMITS: usize = 64;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
/// Dual-band SAR selector.
pub enum Band {
    /// 2.4 GHz.
    Low = 0,
    /// 5 GHz.
    High = 1,
}
/// Target rate family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Modulation {
    /// Complementary code keying.
    Cck = 0,
    /// OFDM rates.
    Ofdm = 1,
}
/// A limit and its qualifiers. A missing qualifier matches all values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limit {
    /// Matching frequency band.
    pub band: Option<Band>,
    /// Antenna chain number.
    pub chain: Option<u8>,
    /// Matching rate family.
    pub modulation: Option<Modulation>,
    /// Half-dBm in [`Sar::Power`], firmware table index in [`Sar::Indices`].
    pub value: u8,
}
impl Limit {
    /// Convert one row to firmware order with an explicit validity bitmap.
    pub const fn words(self) -> [u32; 5] {
        let band = match self.band {
            Some(v) => v as u32,
            None => 0,
        };
        let chain = match self.chain {
            Some(v) => v as u32,
            None => 0,
        };
        let modulation = match self.modulation {
            Some(v) => v as u32,
            None => 0,
        };
        let mut valid = self.band.is_some() as u32;
        valid |= (self.chain.is_some() as u32) << 1;
        valid |= (self.modulation.is_some() as u32) << 2;
        [band, chain, modulation, self.value as u32, valid]
    }
}
/// Limits committed atomically. Supply only selections and limits from
/// the platform's approved profile for this firmware and antenna layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sar<'a> {
    /// Firmware board file set 0 through 4.
    Profile(u8),
    /// Explicit power limits.
    Power(&'a [Limit]),
    /// SAR 2.0 indexed limits. The manager waits for SAR2_RESULT.
    Indices(&'a [Limit]),
}
impl Sar<'_> {
    pub(crate) fn chains(self, mask: u8) -> Result<()> {
        if let Self::Power(rows) | Self::Indices(rows) = self
            && rows
                .iter()
                .any(|r| r.chain.is_some_and(|c| c >= 8 || mask & (1 << c) == 0))
        {
            return Err(PARAM);
        }
        Ok(())
    }
    pub(super) fn encode(self, out: &mut [u8]) -> Result<usize> {
        let (mode, rows) = match self {
            Self::Profile(set) if set < 5 => (u32::from(set) + 1, &[][..]),
            Self::Power(v) if !v.is_empty() => (7, v),
            Self::Indices(v) if !v.is_empty() => (8, v),
            _ => return Err(PARAM),
        };
        if rows.len() > MAX_LIMITS {
            return Err(PARAM);
        }
        let mut w = Command::new(out, cmd::SAR_LIMITS)?;
        w.words(tag::SAR_LIMITS_CMD, &[mode, rows.len() as u32, 1])?;
        let mut nested = w.array(rows.len() * 24)?;
        for &r in rows {
            nested.words(tag::SAR_LIMIT_CMD_ROW, &r.words())?;
        }
        Ok(w.finish())
    }
}
/// A firmware-reported effective limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Measurement {
    /// Band selector.
    pub band: Band,
    /// Chain selector.
    pub chain: u8,
    /// Rate selector.
    pub modulation: Modulation,
    /// Current limit in half-dBm.
    pub power: u32,
}
/// Effective limits returned by SAR_GET_LIMITS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits<'a> {
    /// Firmware SAR mode, including unknown future values.
    pub mode: u32,
    rows: &'a [u8],
}
impl<'a> Limits<'a> {
    pub(in crate::wmi) fn parse(m: Message<'a>) -> Result<Self> {
        let h = m.value(tag::SAR_GET_LIMITS_EVENT, 8)?;
        let n = h.u32_at(4);
        if n as usize > MAX_LIMITS {
            return Err(PROTOCOL);
        }
        let rows = table(m, 0, Some(n), tag::SAR_GET_LIMIT_EVENT_ROW, 20)?;
        if rows
            .as_chunks::<20>()
            .0
            .iter()
            .any(|v| v.u32_at(4) > 1 || v.u32_at(8) > 255 || v.u32_at(12) > 1)
        {
            return Err(PROTOCOL);
        }
        Ok(Self {
            mode: h.u32_at(0),
            rows,
        })
    }
    /// The board file modes may return zero explicit rows.
    pub fn rows(self) -> impl ExactSizeIterator<Item = Measurement> + 'a {
        self.rows.as_chunks::<20>().0.iter().map(|v| Measurement {
            band: if v[4] == 0 { Band::Low } else { Band::High },
            chain: v[8],
            modulation: if v[12] == 0 {
                Modulation::Cck
            } else {
                Modulation::Ofdm
            },
            power: v.u32_at(16),
        })
    }
}
