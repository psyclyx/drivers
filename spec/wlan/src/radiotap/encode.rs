//! Radiotap v0 fields in physical order.
//! linux: net/mac80211/rx.c ieee80211_add_rx_radiotap_header,
//! include/net/ieee80211_radiotap.h.
use super::{Ampdu, Encoding, Error, Rate, Result, Status, Width, shape};

/// Maximum encoded size for fields represented by [`Status`].
pub const MAX_HEADER: usize = 48;
struct Header {
    bytes: [u8; MAX_HEADER],
    present: u32,
    len: usize,
}
impl Header {
    fn push(&mut self, id: u32, src: &[u8]) -> Result<()> {
        let (align, n) = shape(id).ok_or(Error::Unsupported)?;
        if n != src.len() {
            return Err(Error::Malformed);
        }
        let offset = self.len.next_multiple_of(align);
        self.len = offset + n;
        self.bytes
            .get_mut(offset..self.len)
            .ok_or(Error::Space)?
            .copy_from_slice(src);
        self.present |= 1 << id;
        Ok(())
    }
    fn finish(mut self, dst: &mut [u8]) -> Result<usize> {
        self.bytes[2..4].copy_from_slice(&(self.len as u16).to_le_bytes());
        self.bytes[4..8].copy_from_slice(&self.present.to_le_bytes());
        dst.get_mut(..self.len)
            .ok_or(Error::Space)?
            .copy_from_slice(&self.bytes[..self.len]);
        Ok(self.len)
    }
    fn ampdu(&mut self, ampdu: Ampdu) -> Result<()> {
        if ampdu.flags & 32 != 0 && ampdu.crc.is_none() {
            return Err(Error::Malformed);
        }
        let mut b = [0; 8];
        b[..4].copy_from_slice(&ampdu.reference.to_le_bytes());
        let flags = ampdu.flags | if ampdu.crc.is_some() { 32 } else { 0 };
        b[4..6].copy_from_slice(&flags.to_le_bytes());
        b[6] = ampdu.crc.unwrap_or_default();
        self.push(20, &b)
    }
}
impl Rate {
    fn short_gi(self) -> Result<u8> {
        match self.guard_ns {
            None | Some(800) => Ok(0),
            Some(400) => Ok(4),
            _ => Err(Error::Unsupported),
        }
    }
    fn encode_ht(self) -> Result<[u8; 3]> {
        let mut known = u8::from(self.guard_ns.is_some()) << 2;
        let mut flags = self.short_gi()?;
        if let Some(width) = self.width {
            known |= 1;
            flags |= match width {
                Width::Mhz20 => 0,
                Width::Mhz40 => 1,
                _ => return Err(Error::Unsupported),
            };
        }
        if self.streams.is_some() && self.streams != self.mcs.filter(|&i| i < 32).map(|i| i / 8 + 1)
        {
            return Err(Error::Malformed);
        }
        if self.mcs.is_some() {
            known |= 2;
        }
        Ok([known, flags, self.mcs.unwrap_or(0)])
    }
    fn encode_vht(self) -> Result<[u8; 12]> {
        let mut out = [0; 12];
        out[0] = u8::from(self.guard_ns.is_some()) << 2;
        out[2] = self.short_gi()?;
        if let Some(width) = self.width {
            out[0] |= 64;
            out[3] = match width {
                Width::Mhz20 => 0,
                Width::Mhz40 => 1,
                Width::Mhz80 => 4,
                Width::Mhz160 => 11,
                _ => return Err(Error::Unsupported),
            };
        }
        out[4] = match (self.mcs, self.streams) {
            (Some(mcs @ 0..=9), Some(nss @ 1..=8)) => mcs << 4 | nss,
            (None, None) => 0,
            _ => return Err(Error::Malformed),
        };
        Ok(out)
    }
    fn encode_he(self) -> Result<[u8; 12]> {
        let mut out = [0; 12];
        if let Some(mcs) = self.mcs {
            if mcs > 11 {
                return Err(Error::Malformed);
            }
            out[0] |= 32;
            out[5] = mcs;
        }
        if let Some(nss) = self.streams {
            if !(1..=8).contains(&nss) {
                return Err(Error::Malformed);
            }
            out[10] = nss;
        }
        if let Some(width) = self.width {
            out[1] |= 64;
            out[8] = match width {
                Width::Mhz20 => 0,
                Width::Mhz40 => 1,
                Width::Mhz80 => 2,
                Width::Mhz160 => 3,
                _ => return Err(Error::Unsupported),
            };
        }
        if let Some(guard) = self.guard_ns {
            out[2] |= 2;
            out[8] |= match guard {
                800 => 0,
                1600 => 16,
                3200 => 32,
                _ => return Err(Error::Unsupported),
            };
        }
        Ok(out)
    }
}
impl Status {
    /// Encode the standard fields of a receive header, including
    /// alignment bytes, before the caller's MAC payload. No write
    /// occurs on failure. Vendor fields and TLVs cannot be reconstructed
    /// from this normalized representation.
    ///
    /// For HT the stream count follows the MCS index. For VHT supply
    /// both MCS and stream count or neither. A supplied A-MPDU delimiter
    /// CRC sets the CRC-known bit. Data padding and FCS flags describe
    /// bytes the caller must append.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let mut h = Header {
            bytes: [0; MAX_HEADER],
            present: 0,
            len: 8,
        };
        if let Some(v) = self.tsf {
            h.push(0, &v.to_le_bytes())?;
        }
        h.push(1, &[self.flags.0])?;
        if let Some(rate) = self.legacy {
            h.push(2, &[rate])?;
        }
        if let Some(freq) = self.frequency {
            let mut b = [0; 4];
            b[..2].copy_from_slice(&freq.to_le_bytes());
            b[2..].copy_from_slice(&self.channel_flags.to_le_bytes());
            h.push(3, &b)?;
        } else if self.channel_flags != 0 {
            return Err(Error::Malformed);
        }
        if let Some(dbm) = self.signal {
            h.push(5, &[dbm.cast_unsigned()])?;
        }
        if let Some(dbm) = self.noise {
            h.push(6, &[dbm.cast_unsigned()])?;
        }
        if let Some(id) = self.antenna {
            h.push(11, &[id])?;
        }
        if self.rx_flags != 0 {
            h.push(14, &self.rx_flags.to_le_bytes())?;
        }
        if let Some(rate) = self.rate
            && rate.encoding == Encoding::Ht
        {
            h.push(19, &rate.encode_ht()?)?;
        }
        if let Some(a) = self.ampdu {
            h.ampdu(a)?;
        }
        if let Some(rate) = self.rate {
            match rate.encoding {
                Encoding::Ht => {}
                Encoding::Vht => h.push(21, &rate.encode_vht()?)?,
                Encoding::He => h.push(23, &rate.encode_he()?)?,
            }
        }
        h.finish(dst)
    }
}
